// EQ Router control app: window with per-output-pair correction curves, on/off,
// dry/wet and profile browsing, plus a tray icon and global hotkeys.
//
//   Ctrl+Alt+1..4          toggle correction on pair 1..4 (outputs 1-2, 3-4, ...)
//   Ctrl+Alt+Shift+1..4    next profile for that pair
//   Ctrl+Alt+0             all off / all back on
//
// Profiles live in %APPDATA%\EQRouter\profiles: *.wav (FIR) or *.txt (parametric EQ).
// Parametric profiles are editable on the plot (drag a band, wheel for Q, right-click for
// more). Editing a profile the app didn't create saves a new preset ("<name> (edit).txt")
// and switches to it; the original file is never written.
// Settings persist to %APPDATA%\EQRouter\state.ini. Closing the window keeps the app in
// the tray; corrections keep running in the driver either way.
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef UNICODE
#define UNICODE
#endif
#include <algorithm>
#include <windows.h>
#include <windowsx.h>
#include <objidl.h>
namespace Gdiplus { using std::max; using std::min; }
#include <gdiplus.h>
#include <shellapi.h>
#include <uxtheme.h>

#include <cmath>
#include <complex>
#include <filesystem>
#include <limits>
#include <string>
#include <tuple>
#include <vector>

#include "../common/control.hpp"
#include "../dsp/biquad.hpp"
#include "../dsp/fft.hpp"
#include "../dsp/wav.hpp"

using namespace eqr;
using namespace Gdiplus;
using cd = std::complex<double>;

namespace {

// ------------------------------------------------------------------------------ constants
constexpr wchar_t kClass[] = L"EQRouterApp";
constexpr wchar_t kRunKey[] = L"Software\\Microsoft\\Windows\\CurrentVersion\\Run";
constexpr UINT WM_TRAY = WM_APP + 1;
constexpr UINT_PTR TIMER_METERS = 1, TIMER_STATUS = 2, TIMER_SAVE = 3;
constexpr int HK_TOGGLE = 10, HK_CYCLE = 20, HK_ALL = 30;
constexpr int ID_MENU_SHOW = 3000, ID_MENU_EXIT = 3001, ID_MENU_TOGGLE = 3100, ID_MENU_PROFILE = 4000;
constexpr int ID_PRESET_NEW = 5000, ID_PRESET_DUP = 5001, ID_PRESET_RENAME = 5002, ID_PRESET_DELETE = 5003;
constexpr int ID_BAND_EDIT = 5100, ID_BAND_DELETE = 5101, ID_BAND_TYPE = 5110, ID_BAND_ADD = 5120, ID_UNDO = 5130;
constexpr int ID_EXTRA_ADD = 5200, ID_EXTRA_BYPASS = 5210, ID_EXTRA_CLEAR = 5211;
constexpr int LAYER_PROFILE = 0, LAYER_EXTRA = 1;  // which set of bands an edit applies to
constexpr int kGridPoints = 480;
constexpr double kFMin = 20, kFMax = 20000;

// Palette
const Color cBg(255, 17, 19, 23), cCard(255, 27, 30, 36), cCardHi(255, 34, 38, 46), cLine(255, 48, 53, 63),
    cGrid(255, 40, 44, 52), cText(255, 228, 232, 238), cDim(255, 138, 146, 160), cAccent(255, 96, 196, 156),
    cAccent2(255, 120, 162, 255), cWarn(255, 236, 120, 96), cOff(255, 78, 84, 96), cExtra(255, 200, 150, 255);

// ------------------------------------------------------------------------------ state
struct Curve {
    std::wstring path;        // profile file this curve was computed from
    std::vector<cd> L, R;     // complex response at the grid frequencies (full wet)
    std::wstring error;
    double peakAbsDb = 0;
    // parametric EQ: the individual bands, each band's response (dB, no preamp) on the grid
    bool isPeq = false;
    double preampDb = 0;
    double dryGain = 1;  // loudness match the driver applies to the dry path (Processor::dryGain)
    double headroom = 1; // FIR attenuation so it never boosts
    std::vector<PeqBand> bands;
    std::vector<std::vector<double>> bandDb;
    std::vector<double> bandMarkDb;  // each band's own gain at its Fc
    // FIR
    size_t firTaps = 0;
    int firRate = 0;
    // optional companion measurement (<profile stem>.csv): dB on the grid, NaN outside its range
    std::vector<double> measDb, targetDb;
    std::vector<double> measDbR;  // right channel when it differs from measDb (inferred FIR case)
    bool hasMeas = false, hasTarget = false;
    bool measInferred = false;    // measDb is the inverse of the correction, not a measurement file
    std::wstring measFile;        // the .csv measDb came from (file name in the profiles folder)
    // parametric presets the app wrote (header comments, see writePreset)
    bool isPreset = false;
    std::wstring editedFrom;
    // what the pair applies: the profile with the extra filters (updateEffective)
    std::vector<cd> effL, effR;
    double effDryGain = 1, effPeakDb = 0;
};

// Extra filters on top of a pair's profile (eqr::extrasPath). Kept per pair, across profile changes.
struct Extras {
    std::vector<PeqBand> bands;
    bool bypassed = false;
    double gainDb = 0;   // auto gain so profile + extras never boosts (the driver works out the same)
    std::vector<std::vector<double>> bandDb;  // each band's response (dB) on the grid
    std::vector<double> bandMarkDb;           // each band's own gain at its Fc
    bool active() const { return !bypassed && !bands.empty(); }
};

struct UndoStep {
    int layer;
    PeqSpec spec;
};

struct Rects {  // hit-test areas, rebuilt on every paint
    RectF card, toggle, prev, next, name, slider, plot, extras;
    RectF fplot;                // the filter plot and its dB range, for band dragging
    double frange = 6;
    std::vector<PointF> marks;  // band markers in the filter plot: the profile's bands, then the extras
};

HWND g_wnd = nullptr;
ControlBlock* g_cb = nullptr;
HANDLE g_mapping = nullptr, g_changed = nullptr;
NOTIFYICONDATAW g_nid = {};
UINT g_taskbarCreated = 0;
ULONG_PTR g_gdiplusToken = 0;
float g_scale = 1.f;
int g_pairs = 2;
std::vector<std::wstring> g_profiles;
std::vector<double> g_freqs;
Curve g_curves[kMaxPairs];
Extras g_extras[kMaxPairs];
Rects g_rects[kMaxPairs];
RectF g_btnFolder, g_btnRescan, g_btnStartup;
float g_meter[2 * kMaxPairs] = {};
int g_dragPair = -1;
int g_hoverPair = -1, g_hoverBand = -1;
bool g_driverAlive = false;
bool g_staleDriver = false;  // an older driver build (v1 control block) is loaded by the host
LONG g_lastBeat = -1;
DWORD g_lastBeatTick = 0;
uint64_t g_statusSig = 0;    // what the last status poll saw; repaint only when it changes

// Rendering: the UI is drawn into g_ui only when something on it changes (g_dirty). Paints copy
// from it and draw the meter fills on top, so meter frames touch only the meter rectangles.
struct Surface { HDC dc = nullptr; HBITMAP bmp = nullptr, old = nullptr; int w = 0, h = 0; };
Surface g_ui, g_comp;
bool g_dirty = true;
RectF g_meterRect[2 * kMaxPairs];
int g_meterShown[2 * kMaxPairs];  // fill height in px (x2, +1 if clipping) as last invalidated

void redraw() {
    g_dirty = true;
    InvalidateRect(g_wnd, nullptr, FALSE);
}

// parametric editor
struct BandDrag {
    int pair = -1, layer = LAYER_PROFILE, band = -1;
    int x0 = 0, y0 = 0;
    PeqBand start{};
    double range = 6;   // the plot's dB scale is frozen while dragging
    bool moved = false;
};
BandDrag g_bandDrag;
std::vector<UndoStep> g_undo[kMaxPairs];
bool g_savePending[kMaxPairs] = {}, g_extrasPending[kMaxPairs] = {};
DWORD g_lastSave[kMaxPairs] = {};
int g_lastEditPair = -1;
DWORD g_lastWheelEdit = 0;
int g_lastWheelBand = -1;


float S(float v) { return v * g_scale; }

std::wstring fileName(const std::wstring& p) {
    const auto s = p.find_last_of(L"\\/");
    return s == std::wstring::npos ? p : p.substr(s + 1);
}
std::wstring stem(const std::wstring& p) {
    std::wstring f = fileName(p);
    const auto d = f.find_last_of(L'.');
    return d == std::wstring::npos ? f : f.substr(0, d);
}

// ------------------------------------------------------------------------------ settings I/O
void snapshot(PairSettings out[kMaxPairs]) { LONG seq; readSettings(g_cb, out, seq); }

void publish(const PairSettings ps[kMaxPairs], bool persist = true) {
    beginWrite(g_cb);
    std::memcpy((void*)g_cb->pairs, ps, sizeof(PairSettings) * kMaxPairs);
    endWrite(g_cb);
    SetEvent(g_changed);
    if (persist) saveState(ps);
}

template <typename F>
void editPair(int pair, F&& f, bool persist = true) {
    PairSettings ps[kMaxPairs];
    snapshot(ps);
    f(ps[pair]);
    publish(ps, persist);
    redraw();
}

void scanProfiles() {
    g_profiles.clear();
    const std::wstring dir = profilesDir();
    for (const wchar_t* pat : {L"\\*.wav", L"\\*.txt"}) {
        WIN32_FIND_DATAW fd;
        HANDLE h = FindFirstFileW((dir + pat).c_str(), &fd);
        if (h == INVALID_HANDLE_VALUE) continue;
        do {
            if (!(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) g_profiles.push_back(dir + L"\\" + fd.cFileName);
        } while (FindNextFileW(h, &fd));
        FindClose(h);
    }
    std::sort(g_profiles.begin(), g_profiles.end(), [](const std::wstring& a, const std::wstring& b) {
        return _wcsicmp(fileName(a).c_str(), fileName(b).c_str()) < 0;
    });
}

bool startupEnabled() {
    wchar_t buf[MAX_PATH] = {};
    DWORD sz = sizeof(buf);
    return RegGetValueW(HKEY_CURRENT_USER, kRunKey, L"EQRouter", RRF_RT_REG_SZ, nullptr, buf, &sz) == ERROR_SUCCESS;
}
void setStartup(bool on) {
    HKEY k;
    if (RegOpenKeyExW(HKEY_CURRENT_USER, kRunKey, 0, KEY_SET_VALUE, &k) != ERROR_SUCCESS) return;
    if (on) {
        wchar_t exe[MAX_PATH];
        GetModuleFileNameW(nullptr, exe, MAX_PATH);
        const std::wstring cmd = L"\"" + std::wstring(exe) + L"\" --tray";
        RegSetValueExW(k, L"EQRouter", 0, REG_SZ, reinterpret_cast<const BYTE*>(cmd.c_str()),
                       DWORD((cmd.size() + 1) * sizeof(wchar_t)));
    } else {
        RegDeleteValueW(k, L"EQRouter");
    }
    RegCloseKey(k);
}

// ------------------------------------------------------------------------------ curves
double deviceRate() { return (g_driverAlive && g_cb->sampleRate > 1000) ? g_cb->sampleRate : 44100.0; }

double toDb(const cd& h) { return 20 * std::log10(std::abs(h) + 1e-12); }

// Frequency-response text/CSV: AutoEQ ("frequency,raw,...,target,..."), REW export
// ("* comments", then "freq spl phase"), or plain "freq,dB" rows. Resampled onto the grid
// (linear in log frequency); NaN outside the measured range.
bool loadMeasurement(const std::filesystem::path& path, std::vector<double>& raw, std::vector<double>& tgt,
                     bool& hasTarget) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    int fCol = 0, rCol = 1, tCol = -1;
    std::vector<double> f, r, t;
    for (std::string line; std::getline(in, line);) {
        if (line.empty() || line[0] == '*' || line[0] == '#') continue;
        for (char& ch : line) if (ch == ',' || ch == ';' || ch == '\t' || ch == '\r') ch = ' ';
        std::istringstream ls(line);
        std::vector<std::string> tok;
        for (std::string s; ls >> s;) tok.push_back(s);
        if (tok.empty()) continue;
        char* end = nullptr;
        std::strtod(tok[0].c_str(), &end);
        if (*end) {  // header row: pick columns by name
            for (int i = 0; i < int(tok.size()); ++i) {
                const std::string h = upper(tok[size_t(i)]);
                if (h == "FREQUENCY" || h == "FREQ" || h == "FREQ(HZ)") fCol = i;
                else if (h == "RAW" || h == "SPL" || h == "SPL(DB)") rCol = i;
                else if (h == "TARGET") tCol = i;
            }
            continue;
        }
        const int need = std::max({fCol, rCol, tCol});
        if (int(tok.size()) <= need) continue;
        const double fv = std::strtod(tok[size_t(fCol)].c_str(), nullptr);
        if (fv <= 0) continue;
        f.push_back(fv);
        r.push_back(std::strtod(tok[size_t(rCol)].c_str(), nullptr));
        t.push_back(tCol >= 0 ? std::strtod(tok[size_t(tCol)].c_str(), nullptr) : 0.0);
    }
    if (f.size() < 2) return false;
    std::vector<size_t> ord(f.size());
    for (size_t i = 0; i < ord.size(); ++i) ord[i] = i;
    std::sort(ord.begin(), ord.end(), [&](size_t a, size_t b) { return f[a] < f[b]; });
    const double nan = std::numeric_limits<double>::quiet_NaN();
    raw.assign(g_freqs.size(), nan);
    tgt.assign(g_freqs.size(), nan);
    hasTarget = tCol >= 0;
    for (size_t g = 0; g < g_freqs.size(); ++g) {
        const double x = g_freqs[g];
        if (x < f[ord.front()] || x > f[ord.back()]) continue;
        size_t lo = 0, hi = ord.size() - 1;
        while (hi - lo > 1) { const size_t mid = (lo + hi) / 2; (f[ord[mid]] <= x ? lo : hi) = mid; }
        const double f0 = f[ord[lo]], f1 = f[ord[hi]];
        const double u = f1 > f0 ? std::log(x / f0) / std::log(f1 / f0) : 0.0;
        raw[g] = r[ord[lo]] + u * (r[ord[hi]] - r[ord[lo]]);
        if (hasTarget) tgt[g] = t[ord[lo]] + u * (t[ord[hi]] - t[ord[lo]]);
    }
    return true;
}

// Same dry-path gain the driver uses (Processor::dryGain): the correction's loudness change, never above 1.
// g_freqs is the same log grid the driver measures loudness on.
double loudnessMatch(const std::vector<cd>& L, const std::vector<cd>& R, double sr) {
    std::vector<double> pl(L.size()), pr(R.size());
    for (size_t i = 0; i < L.size(); ++i) { pl[i] = std::norm(L[i]); pr[i] = std::norm(R[i]); }
    return std::min(1.0, loudnessGain(g_freqs, pl, pr, sr));
}

// Mean over the 300 Hz - 3 kHz band, used to level-align response curves.
double midMean(const std::vector<double>& db) {
    double sum = 0;
    int n = 0;
    for (size_t g = 0; g < g_freqs.size(); ++g)
        if (g_freqs[g] >= 300 && g_freqs[g] <= 3000 && !std::isnan(db[g])) { sum += db[g]; ++n; }
    return n ? sum / n : 0.0;
}

void updatePeak(Curve& c) {
    c.peakAbsDb = 0;
    for (size_t g = 0; g < c.L.size(); ++g)
        c.peakAbsDb = std::max({c.peakAbsDb, std::abs(toDb(c.L[g])), std::abs(toDb(c.R[g]))});
}

// Parametric response on the grid, at the device rate (the driver designs the biquads the same way).
void computePeqCurve(Curve& c, const PeqSpec& spec) {
    const size_t G = g_freqs.size();
    const double sr = deviceRate();
    const double pre = std::pow(10.0, spec.preampDb / 20.0);
    c.isPeq = true;
    c.preampDb = spec.preampDb;
    c.bands = spec.bands;
    c.bandMarkDb.clear();
    std::vector<BiquadCoefs> bq;
    for (const auto& b : spec.bands) {
        bq.push_back(designBiquad(b, sr));
        c.bandMarkDb.push_back(b.fc < sr / 2 ? toDb(evalBiquad(bq.back(), b.fc, sr)) : 0.0);
    }
    c.bandDb.assign(bq.size(), std::vector<double>(G));
    c.L.assign(G, cd(1, 0));
    c.R.assign(G, cd(1, 0));
    for (size_t g = 0; g < G; ++g) {
        cd h(pre, 0);
        for (size_t k = 0; k < bq.size(); ++k) {
            const cd hk = evalBiquad(bq[k], g_freqs[g], sr);
            c.bandDb[k][g] = toDb(hk);
            h *= hk;
        }
        c.L[g] = c.R[g] = h;
    }
    c.dryGain = loudnessMatch(c.L, c.R, sr);
    updatePeak(c);
}

// Header comments of a preset the app wrote (writePreset): "# EQ Router preset",
// "# Edited from: <profile>", "# Measurement: <file>.csv".
constexpr char kPresetTag[] = "EQ Router preset";
void readPresetHeader(const std::filesystem::path& path, Curve& c) {
    std::ifstream in(path, std::ios::binary);
    for (std::string line; std::getline(in, line);) {
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
        if (line.rfind("# ", 0) != 0) continue;
        const std::string v = line.substr(2);
        if (v == kPresetTag) c.isPreset = true;
        else if (v.rfind("Edited from: ", 0) == 0) c.editedFrom = widen(v.substr(13));
        else if (v.rfind("Measurement: ", 0) == 0) c.measFile = widen(v.substr(13));
    }
}

void computeCurve(int pair, const std::wstring& path) {
    Curve& c = g_curves[pair];
    c = Curve{};
    c.path = path;
    const size_t G = g_freqs.size();
    c.L.assign(G, cd(1, 0));
    c.R.assign(G, cd(1, 0));
    if (path.empty()) return;
    std::string err;
    const std::filesystem::path fp(path);
    std::wstring ext = fp.extension().wstring();
    for (auto& ch : ext) ch = wchar_t(towlower(ch));
    std::filesystem::path mp = fp;
    mp.replace_extension(L".csv");
    if (ext != L".wav") readPresetHeader(fp, c);
    c.hasMeas = loadMeasurement(mp, c.measDb, c.targetDb, c.hasTarget);
    if (c.hasMeas) c.measFile = mp.filename().wstring();
    else if (!c.measFile.empty())  // a preset uses the measurement of the profile it came from
        c.hasMeas = loadMeasurement(fp.parent_path() / c.measFile, c.measDb, c.targetDb, c.hasTarget);
    if (!c.hasMeas) c.measFile.clear();
    if (ext == L".wav") {
        WavData w;
        if (!readWav(fp, w, err) || w.channels.empty() || w.channels[0].empty()) {
            c.error = widen(err.empty() ? "empty FIR" : err);
            return;
        }
        const double sr = w.sampleRate;
        c.firTaps = w.channels[0].size();
        c.firRate = int(w.sampleRate);
        // the driver attenuates the FIR by its peak boost (Processor::fromFile); show the same
        const auto& hl = w.channels[0];
        const auto& hr = w.channels.size() > 1 ? w.channels[1] : w.channels[0];
        c.headroom = firHeadroomGain(hl, hr);
        c.L = firResponse(hl, sr, g_freqs);
        c.R = firResponse(hr, sr, g_freqs);
        for (size_t g = 0; g < G; ++g) { c.L[g] *= c.headroom; c.R[g] *= c.headroom; }
        c.dryGain = loudnessMatch(c.L, c.R, sr);
    } else {
        PeqSpec spec;
        if (!loadPeqFile(fp, spec, err)) { c.error = widen(err); return; }
        computePeqCurve(c, spec);
    }
    updatePeak(c);
    // A measured FIR (SoundID capture) is the inverse of what was measured against a flat
    // target, so without a measurement file the room/speaker response is its inverse.
    if (!c.hasMeas && c.firTaps) {
        c.measDb.resize(G);
        c.measDbR.resize(G);
        for (size_t g = 0; g < G; ++g) { c.measDb[g] = -toDb(c.L[g]); c.measDbR[g] = -toDb(c.R[g]); }
        c.hasMeas = c.measInferred = true;
    }
}

// The pair's profile with its extra filters, as the driver applies them (Processor::extras).
void updateEffective(int pair) {
    Curve& c = g_curves[pair];
    Extras& x = g_extras[pair];
    const double sr = deviceRate();
    const size_t G = g_freqs.size();
    x.bandDb.assign(x.bands.size(), std::vector<double>(G));
    x.bandMarkDb.clear();
    for (size_t k = 0; k < x.bands.size(); ++k) {
        const BiquadCoefs q = designBiquad(x.bands[k], sr);
        for (size_t g = 0; g < G; ++g) x.bandDb[k][g] = toDb(evalBiquad(q, g_freqs[g], sr));
        x.bandMarkDb.push_back(x.bands[k].fc < sr / 2 ? toDb(evalBiquad(q, x.bands[k].fc, sr)) : 0.0);
    }
    c.effL = c.L;
    c.effR = c.R;
    c.effDryGain = c.dryGain;
    x.gainDb = 0;
    if (x.active()) {
        std::vector<cd> H;
        const double g = extrasGain(g_freqs, c.L, c.R, x.bands, sr, H);
        x.gainDb = 20 * std::log10(g);
        for (size_t i = 0; i < G; ++i) { c.effL[i] *= g * H[i]; c.effR[i] *= g * H[i]; }
        c.effDryGain = loudnessMatch(c.effL, c.effR, sr);
    }
    c.effPeakDb = 0;
    for (size_t g = 0; g < G; ++g)
        c.effPeakDb = std::max({c.effPeakDb, std::abs(toDb(c.effL[g])), std::abs(toDb(c.effR[g]))});
}

void refreshCurves(bool force = false) {
    PairSettings ps[kMaxPairs];
    snapshot(ps);
    for (int p = 0; p < g_pairs; ++p)
        if (force || g_curves[p].path != ps[p].profile || g_curves[p].L.empty()) {
            computeCurve(p, ps[p].profile);
            updateEffective(p);
        }
}

void loadAllExtras() {
    for (int p = 0; p < g_pairs; ++p) {
        PeqSpec spec;
        std::string err;
        Extras& x = g_extras[p];
        x = Extras{};
        if (loadExtras(extrasPath(p), spec, x.bypassed, err)) x.bands = spec.bands;
    }
}

// ------------------------------------------------------------------------------ actions
void setProfile(int pair, const std::wstring& path) {
    if (path != g_curves[pair].path)  // the extra filters stay, and so does their undo
        std::erase_if(g_undo[pair], [](const UndoStep& u) { return u.layer == LAYER_PROFILE; });
    editPair(pair, [&](PairSettings& s) {
        wcsncpy_s(s.profile, path.c_str(), _TRUNCATE);
        if (!path.empty()) s.enabled = 1;
    });
    refreshCurves();
}

void stepProfile(int pair, int dir) {
    scanProfiles();
    if (g_profiles.empty()) return;
    PairSettings ps[kMaxPairs];
    snapshot(ps);
    auto it = std::find_if(g_profiles.begin(), g_profiles.end(),
                           [&](const std::wstring& p) { return _wcsicmp(p.c_str(), ps[pair].profile) == 0; });
    const int n = int(g_profiles.size());
    const int cur = it == g_profiles.end() ? (dir > 0 ? -1 : 0) : int(it - g_profiles.begin());
    setProfile(pair, g_profiles[size_t(((cur + dir) % n + n) % n)]);
}

void toggleAll() {
    PairSettings ps[kMaxPairs];
    snapshot(ps);
    bool any = false;
    for (int i = 0; i < g_pairs; ++i) any |= ps[i].enabled != 0;
    for (int i = 0; i < g_pairs; ++i) ps[i].enabled = any ? 0 : (ps[i].profile[0] ? 1 : 0);
    publish(ps);
    redraw();
}

// ------------------------------------------------------------------------------ small dialogs
// Dark title bar (Windows 10 20H1+ / 11).
void darkTitle(HWND h) {
    BOOL dark = TRUE;
    using DwmSet = HRESULT(WINAPI*)(HWND, DWORD, LPCVOID, DWORD);
    if (HMODULE dwm = LoadLibraryW(L"dwmapi.dll"))
        if (auto f = reinterpret_cast<DwmSet>(GetProcAddress(dwm, "DwmSetWindowAttribute"))) f(h, 20, &dark, sizeof dark);
}

struct PromptState {
    bool done = false, ok = false;
    HBRUSH bg = nullptr, field = nullptr;
};

LRESULT CALLBACK promptProc(HWND h, UINT msg, WPARAM wp, LPARAM lp) {
    auto* st = reinterpret_cast<PromptState*>(GetWindowLongPtrW(h, GWLP_USERDATA));
    switch (msg) {
    case WM_COMMAND:
        if (st && (LOWORD(wp) == IDOK || LOWORD(wp) == IDCANCEL)) { st->ok = LOWORD(wp) == IDOK; st->done = true; return 0; }
        break;
    case WM_CLOSE:
        if (st) st->done = true;
        return 0;
    case WM_CTLCOLORSTATIC:
    case WM_CTLCOLOREDIT:
        if (st) {
            const bool edit = msg == WM_CTLCOLOREDIT;
            SetTextColor(HDC(wp), RGB(228, 232, 238));
            SetBkColor(HDC(wp), edit ? RGB(34, 38, 46) : RGB(27, 30, 36));
            return LRESULT(edit ? st->field : st->bg);
        }
        break;
    }
    return DefWindowProcW(h, msg, wp, lp);
}

// Modal form of labelled text fields. Returns false on cancel; fields hold the entered text on OK.
bool promptFields(const std::wstring& title, std::vector<std::pair<std::wstring, std::wstring>>& fields) {
    static bool registered = false;
    if (!registered) {
        WNDCLASSEXW wc = {sizeof(wc)};
        wc.lpfnWndProc = promptProc;
        wc.hInstance = GetModuleHandleW(nullptr);
        wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
        wc.hbrBackground = CreateSolidBrush(RGB(27, 30, 36));
        wc.lpszClassName = L"EQRouterPrompt";
        RegisterClassExW(&wc);
        registered = true;
    }
    const int pad = int(S(14)), lw = int(S(110)), ew = int(S(220)), rowH = int(S(32)), eh = int(S(24));
    const int bw = int(S(84)), bh = int(S(28));
    const int cw = pad * 3 + lw + ew, ch = pad * 2 + int(fields.size()) * rowH + bh + pad;
    RECT wr{0, 0, cw, ch};
    const DWORD style = WS_POPUP | WS_CAPTION | WS_SYSMENU, ex = WS_EX_DLGMODALFRAME;
    AdjustWindowRectEx(&wr, style, FALSE, ex);
    RECT owner;
    GetWindowRect(g_wnd, &owner);
    const int w = wr.right - wr.left, h = wr.bottom - wr.top;
    HWND dlg = CreateWindowExW(ex, L"EQRouterPrompt", title.c_str(), style, (owner.left + owner.right - w) / 2,
                               (owner.top + owner.bottom - h) / 2, w, h, g_wnd, nullptr, GetModuleHandleW(nullptr), nullptr);
    if (!dlg) return false;
    darkTitle(dlg);
    PromptState st;
    st.bg = CreateSolidBrush(RGB(27, 30, 36));
    st.field = CreateSolidBrush(RGB(34, 38, 46));
    SetWindowLongPtrW(dlg, GWLP_USERDATA, LONG_PTR(&st));
    HFONT font = CreateFontW(-int(S(14)), 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                             CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, DEFAULT_PITCH, L"Segoe UI");
    auto make = [&](const wchar_t* cls, const wchar_t* txt, DWORD st2, int x, int y, int cx, int cy, int id, DWORD ex2 = 0) {
        HWND c = CreateWindowExW(ex2, cls, txt, WS_CHILD | WS_VISIBLE | st2, x, y, cx, cy, dlg, HMENU(INT_PTR(id)),
                                 GetModuleHandleW(nullptr), nullptr);
        SendMessageW(c, WM_SETFONT, WPARAM(font), TRUE);
        return c;
    };
    std::vector<HWND> edits;
    for (size_t i = 0; i < fields.size(); ++i) {
        const int y = pad + int(i) * rowH;
        make(L"STATIC", fields[i].first.c_str(), SS_CENTERIMAGE, pad, y, lw, eh, -1);
        edits.push_back(make(L"EDIT", fields[i].second.c_str(), WS_TABSTOP | ES_AUTOHSCROLL, pad * 2 + lw, y, ew, eh,
                             100 + int(i), WS_EX_CLIENTEDGE));
    }
    const int by = ch - pad - bh;
    HWND ok = make(L"BUTTON", L"OK", WS_TABSTOP | BS_DEFPUSHBUTTON, cw - pad - 2 * bw - int(S(8)), by, bw, bh, IDOK);
    HWND cancel = make(L"BUTTON", L"Cancel", WS_TABSTOP, cw - pad - bw, by, bw, bh, IDCANCEL);
    SetWindowTheme(ok, L"DarkMode_Explorer", nullptr);
    SetWindowTheme(cancel, L"DarkMode_Explorer", nullptr);

    EnableWindow(g_wnd, FALSE);
    ShowWindow(dlg, SW_SHOW);
    if (!edits.empty()) { SetFocus(edits[0]); SendMessageW(edits[0], EM_SETSEL, 0, -1); }
    MSG m;
    bool quit = false;
    while (!st.done) {
        if (GetMessageW(&m, nullptr, 0, 0) <= 0) { quit = true; break; }
        if (!IsDialogMessageW(dlg, &m)) { TranslateMessage(&m); DispatchMessageW(&m); }
    }
    if (st.ok)
        for (size_t i = 0; i < fields.size(); ++i) {
            wchar_t buf[512] = {};
            GetWindowTextW(edits[i], buf, 512);
            fields[i].second = buf;
        }
    EnableWindow(g_wnd, TRUE);
    DestroyWindow(dlg);
    DeleteObject(font);
    DeleteObject(st.bg);
    DeleteObject(st.field);
    SetForegroundWindow(g_wnd);
    if (quit) PostQuitMessage(0);
    return st.ok;
}

// ------------------------------------------------------------------------------ parametric editor
const wchar_t* bandTypeName(FilterType t);

bool canGain(FilterType t) { return t == FilterType::Peak || t == FilterType::LowShelf || t == FilterType::HighShelf; }

// Preamp that keeps the summed bands from boosting anywhere (as AutoEQ's preamp does), rounded down to 0.1 dB.
double autoPreamp(const std::vector<PeqBand>& bands) {
    const double sr = deviceRate();
    std::vector<BiquadCoefs> bq;
    for (const auto& b : bands) bq.push_back(designBiquad(b, sr));
    double peak = 0;
    for (double f : g_freqs) {
        cd h(1, 0);
        for (const auto& q : bq) h *= evalBiquad(q, f, sr);
        peak = std::max(peak, toDb(h));
    }
    return peak > 0 ? -std::ceil(peak * 10 - 1e-9) / 10 : 0.0;
}

std::wstring uniquePresetPath(const std::wstring& name) {
    const std::wstring dir = profilesDir();
    for (int n = 1;; ++n) {
        const std::wstring p = dir + L"\\" + name + (n == 1 ? L"" : L" " + std::to_wstring(n)) + L".txt";
        if (GetFileAttributesW(p.c_str()) == INVALID_FILE_ATTRIBUTES) return p;
    }
}

// Writes atomically (temp file + rename) so the driver never reads a half-written file.
bool writeAtomic(const std::wstring& path, const std::string& text) {
    const std::wstring tmp = path + L".tmp";
    HANDLE f = CreateFileW(tmp.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (f == INVALID_HANDLE_VALUE) return false;
    DWORD wrote = 0;
    const bool ok = WriteFile(f, text.data(), DWORD(text.size()), &wrote, nullptr) && wrote == text.size();
    CloseHandle(f);
    if (!ok || !MoveFileExW(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING)) {
        DeleteFileW(tmp.c_str());
        return false;
    }
    return true;
}

bool writePreset(const std::wstring& path, const PeqSpec& spec, const std::wstring& editedFrom,
                 const std::wstring& measFile) {
    std::vector<std::string> header{kPresetTag};
    if (!editedFrom.empty()) header.push_back("Edited from: " + narrow(editedFrom));
    if (!measFile.empty()) header.push_back("Measurement: " + narrow(measFile));
    return writeAtomic(path, formatPeqText(spec, header));
}

bool writeExtras(int pair) {
    const Extras& x = g_extras[pair];
    std::vector<std::string> header{"EQ Router extra filters (on top of the profile, gain is automatic)"};
    if (x.bypassed) header.push_back(kExtrasBypassed + 2);  // formatPeqText adds the "# "
    return writeAtomic(extrasPath(pair), formatPeqText(PeqSpec{x.gainDb, x.bands}, header));
}

// Saves the pair's preset as a new file and switches the pair to it.
bool saveAsNewPreset(int pair, const std::wstring& name, const PeqSpec& spec, const std::wstring& editedFrom) {
    const std::wstring path = uniquePresetPath(name);
    if (!writePreset(path, spec, editedFrom, g_curves[pair].measFile)) {
        MessageBoxW(g_wnd, (L"Could not write " + path).c_str(), L"EQ Router", MB_ICONERROR);
        return false;
    }
    scanProfiles();
    setProfile(pair, path);
    return true;
}

// The pair's profile must be a preset the app wrote before it is changed: anything else
// (the bundled AutoEQ files, a hand-made .txt) is forked first, never overwritten.
bool ensureEditable(int pair) {
    const Curve& c = g_curves[pair];
    if (!c.isPeq || !c.error.empty()) return false;
    if (c.isPreset) return true;
    const std::wstring from = stem(c.path);
    return saveAsNewPreset(pair, from + L" (edit)", PeqSpec{c.preampDb, c.bands}, from);
}

void flushSave(int pair) {
    if (g_extrasPending[pair]) {
        g_extrasPending[pair] = false;
        g_lastSave[pair] = GetTickCount();
        if (writeExtras(pair)) SetEvent(g_changed);
    }
    if (!g_savePending[pair]) return;
    g_savePending[pair] = false;
    g_lastSave[pair] = GetTickCount();
    const Curve& c = g_curves[pair];
    if (!writePreset(c.path, PeqSpec{c.preampDb, c.bands}, c.editedFrom, c.measFile)) return;
    SetEvent(g_changed);  // the driver reloads files whose write time changed
    for (int q = 0; q < g_pairs; ++q)  // another pair showing the same preset
        if (q != pair && _wcsicmp(g_curves[q].path.c_str(), c.path.c_str()) == 0) {
            g_curves[q] = c;
            updateEffective(q);  // with its own extras
        }
}

std::vector<PeqBand>& bandsOf(int pair, int layer) {
    return layer == LAYER_EXTRA ? g_extras[pair].bands : g_curves[pair].bands;
}

// Marker index (Rects::marks) -> which band set and which band in it.
std::pair<int, int> markerBand(int pair, int marker) {
    const int n = int(g_curves[pair].bands.size());
    return marker < n ? std::pair{LAYER_PROFILE, marker} : std::pair{LAYER_EXTRA, marker - n};
}

// Profile bands can only be changed in a preset the app wrote (ensureEditable); extras always can.
bool editable(int pair, int layer) { return layer == LAYER_EXTRA || ensureEditable(pair); }

void pushUndo(int pair, int layer) {
    const Curve& c = g_curves[pair];
    g_undo[pair].push_back({layer, layer == LAYER_EXTRA ? PeqSpec{0, g_extras[pair].bands} : PeqSpec{c.preampDb, c.bands}});
    if (g_undo[pair].size() > 200) g_undo[pair].erase(g_undo[pair].begin());
    g_lastEditPair = pair;
}

// Replaces the pair's profile bands or extra filters (rounded to what the file stores),
// recomputes the preamp / auto gain and the curve, and saves: now, or throttled while
// dragging (TIMER_SAVE flushes the rest).
void applyBands(int pair, int layer, std::vector<PeqBand> bands, bool saveNow) {
    const double fMax = std::min(20000.0, deviceRate() * 0.49);
    for (auto& b : bands) {
        b.fc = std::clamp(std::round(b.fc), 10.0, std::round(fMax));
        b.gainDb = canGain(b.type) ? std::clamp(std::round(b.gainDb * 10) / 10, -24.0, 24.0) : 0.0;
        b.q = std::clamp(std::round(b.q * 100) / 100, 0.1, 20.0);
    }
    if (layer == LAYER_EXTRA) {
        g_extras[pair].bands = bands;
        g_extrasPending[pair] = true;
    } else {
        computePeqCurve(g_curves[pair], PeqSpec{autoPreamp(bands), bands});
        g_savePending[pair] = true;
    }
    updateEffective(pair);
    if (saveNow || GetTickCount() - g_lastSave[pair] >= 75) flushSave(pair);
    redraw();
}

void undo(int pair) {
    if (pair < 0 || g_undo[pair].empty()) return;
    const UndoStep u = g_undo[pair].back();
    if (u.layer == LAYER_PROFILE && !g_curves[pair].isPreset) return;
    g_undo[pair].pop_back();
    applyBands(pair, u.layer, u.spec.bands, true);
}

void setExtrasBypassed(int pair, bool bypassed) {
    g_extras[pair].bypassed = bypassed;
    g_extrasPending[pair] = true;
    updateEffective(pair);
    flushSave(pair);
    redraw();
}

int markerAt(int pair, int x, int y) {
    int best = -1;
    float bestD = S(9) * S(9);
    const auto& marks = g_rects[pair].marks;
    for (size_t k = 0; k < marks.size(); ++k) {
        const float dx = marks[k].X - float(x), dy = marks[k].Y - float(y);
        if (dx * dx + dy * dy < bestD) { bestD = dx * dx + dy * dy; best = int(k); }
    }
    return best;
}

double freqAtX(const RectF& plot, float x) {
    return kFMin * std::pow(kFMax / kFMin, std::clamp(double((x - plot.X) / plot.Width), 0.0, 1.0));
}
double dbAtY(const RectF& plot, float y, double range) { return (0.5 - double((y - plot.Y) / plot.Height)) * 2 * range; }

std::wstring fmtNum(double v, int decimals) {
    wchar_t b[32];
    swprintf(b, 32, L"%.*f", decimals, v);
    return b;
}

void editBandValues(int pair, int layer, int band) {
    PeqBand b = bandsOf(pair, layer)[size_t(band)];
    std::vector<std::pair<std::wstring, std::wstring>> f{{L"Frequency (Hz)", fmtNum(b.fc, 0)}};
    if (canGain(b.type)) f.push_back({L"Gain (dB)", fmtNum(b.gainDb, 1)});
    f.push_back({L"Q", fmtNum(b.q, 2)});
    if (!promptFields((layer == LAYER_EXTRA ? L"Extra filter " : L"Band ") + std::to_wstring(band + 1), f)) return;
    const double fc = _wtof(f[0].second.c_str()), q = _wtof(f.back().second.c_str());
    if (fc <= 0 || q <= 0) { MessageBoxW(g_wnd, L"Frequency and Q must be positive numbers.", L"EQ Router", MB_ICONWARNING); return; }
    b.fc = fc;
    b.q = q;
    if (canGain(b.type)) b.gainDb = _wtof(f[1].second.c_str());
    if (!editable(pair, layer)) return;
    pushUndo(pair, layer);
    auto bands = bandsOf(pair, layer);
    bands[size_t(band)] = b;
    applyBands(pair, layer, bands, true);
}

bool validFileName(const std::wstring& n) {
    return !n.empty() && n.find_first_of(L"\\/:*?\"<>|") == std::wstring::npos && n.back() != L'.' && n.back() != L' ';
}

void renamePreset(int pair) {
    const Curve& c = g_curves[pair];
    if (!c.isPreset) return;
    std::vector<std::pair<std::wstring, std::wstring>> f{{L"Name", stem(c.path)}};
    if (!promptFields(L"Rename preset", f)) return;
    std::wstring name = f[0].second;
    while (!name.empty() && name.front() == L' ') name.erase(name.begin());
    if (!validFileName(name)) { MessageBoxW(g_wnd, L"That isn't a valid file name.", L"EQ Router", MB_ICONWARNING); return; }
    const std::wstring old = c.path, path = profilesDir() + L"\\" + name + L".txt";
    if (_wcsicmp(old.c_str(), path.c_str()) == 0) return;
    if (GetFileAttributesW(path.c_str()) != INVALID_FILE_ATTRIBUTES) {
        MessageBoxW(g_wnd, (L"\"" + name + L".txt\" already exists.").c_str(), L"EQ Router", MB_ICONWARNING);
        return;
    }
    flushSave(pair);
    if (!MoveFileW(old.c_str(), path.c_str())) { MessageBoxW(g_wnd, L"Rename failed.", L"EQ Router", MB_ICONERROR); return; }
    scanProfiles();
    auto keep = g_undo[pair];
    for (int q = 0; q < g_pairs; ++q)
        if (_wcsicmp(g_curves[q].path.c_str(), old.c_str()) == 0) setProfile(q, path);
    g_undo[pair] = keep;  // same preset, new name
}

void deletePreset(int pair) {
    const Curve& c = g_curves[pair];
    if (!c.isPreset) return;
    const std::wstring old = c.path;
    if (MessageBoxW(g_wnd, (L"Delete the preset \"" + stem(old) + L"\"?").c_str(), L"EQ Router",
                    MB_ICONQUESTION | MB_YESNO | MB_DEFBUTTON2) != IDYES)
        return;
    g_savePending[pair] = false;
    // Fall back to the profile it was edited from, if that's still there.
    std::wstring fallback;
    if (!c.editedFrom.empty())
        for (const auto& p : g_profiles)
            if (_wcsicmp(stem(p).c_str(), c.editedFrom.c_str()) == 0 && _wcsicmp(p.c_str(), old.c_str()) != 0) fallback = p;
    if (!DeleteFileW(old.c_str())) { MessageBoxW(g_wnd, L"Delete failed.", L"EQ Router", MB_ICONERROR); return; }
    scanProfiles();
    for (int q = 0; q < g_pairs; ++q)
        if (_wcsicmp(g_curves[q].path.c_str(), old.c_str()) == 0) setProfile(q, fallback);
}

void newPreset(int pair) { saveAsNewPreset(pair, L"Custom EQ", PeqSpec{}, L""); }

void duplicatePreset(int pair) {
    const Curve& c = g_curves[pair];
    if (!c.isPeq) return;
    flushSave(pair);
    const std::wstring from = stem(c.path);
    saveAsNewPreset(pair, from + L" (copy)", PeqSpec{c.preampDb, c.bands}, from);
}

constexpr FilterType kTypes[] = {FilterType::Peak, FilterType::LowShelf, FilterType::HighShelf,
                                 FilterType::LowPass, FilterType::HighPass, FilterType::Notch};
constexpr int kMaxBands = 30;
constexpr int ID_EXTRA_ADD_AT = 5220;

double defaultQ(FilterType t) { return t == FilterType::Peak ? 1.41 : t == FilterType::Notch ? 5.0 : 0.71; }

// Right-click on a filter plot: band options on a marker, add a band elsewhere (to the
// parametric preset, or as an extra filter on top of any profile).
void showPlotMenu(int pair, int x, int y) {
    Curve& c = g_curves[pair];
    const Extras& xs = g_extras[pair];
    const RectF& P = g_rects[pair].fplot;
    HMENU m = CreatePopupMenu();
    const int marker = markerAt(pair, x, y);
    const auto [layer, band] = marker >= 0 ? markerBand(pair, marker) : std::pair{LAYER_PROFILE, -1};
    const double f = freqAtX(P, float(x));
    const std::wstring at = f >= 1000 ? fmtNum(f / 1000, 2) + L" kHz" : fmtNum(f, 0) + L" Hz";
    const UINT extraFull = xs.bands.size() >= kMaxBands ? MF_GRAYED : 0;
    if (band >= 0) {
        HMENU t = CreatePopupMenu();
        for (int i = 0; i < 6; ++i)
            AppendMenuW(t, MF_STRING | (bandsOf(pair, layer)[size_t(band)].type == kTypes[i] ? MF_CHECKED : 0),
                        ID_BAND_TYPE + i, bandTypeName(kTypes[i]));
        AppendMenuW(m, MF_STRING, ID_BAND_EDIT, L"Edit values…");
        AppendMenuW(m, MF_POPUP, UINT_PTR(t), L"Type");
        AppendMenuW(m, MF_STRING, ID_BAND_DELETE, layer == LAYER_EXTRA ? L"Delete extra filter\tDel" : L"Delete band\tDel");
        if (layer == LAYER_EXTRA)
            AppendMenuW(m, MF_STRING | (xs.bypassed ? MF_CHECKED : 0), ID_EXTRA_BYPASS, L"Bypass extra filters");
    } else if (c.isPeq) {
        for (int i = 0; i < 6; ++i)
            AppendMenuW(m, MF_STRING | (c.bands.size() >= kMaxBands ? MF_GRAYED : 0), ID_BAND_ADD + i,
                        (L"Add " + std::wstring(bandTypeName(kTypes[i])) + L" at " + at).c_str());
        HMENU e = CreatePopupMenu();
        for (int i = 0; i < 6; ++i) AppendMenuW(e, MF_STRING | extraFull, ID_EXTRA_ADD_AT + i, bandTypeName(kTypes[i]));
        AppendMenuW(m, MF_POPUP, UINT_PTR(e), (L"Add extra filter at " + at).c_str());
    } else {
        for (int i = 0; i < 6; ++i)
            AppendMenuW(m, MF_STRING | extraFull, ID_EXTRA_ADD_AT + i,
                        (L"Add extra " + std::wstring(bandTypeName(kTypes[i])) + L" at " + at).c_str());
        AppendMenuW(m, MF_SEPARATOR, 0, nullptr);
        AppendMenuW(m, MF_STRING, ID_PRESET_NEW, L"New parametric preset");
    }
    AppendMenuW(m, MF_SEPARATOR, 0, nullptr);
    AppendMenuW(m, MF_STRING | (g_undo[pair].empty() ? MF_GRAYED : 0), ID_UNDO, L"Undo\tCtrl+Z");
    if (c.isPeq && !c.isPreset && layer == LAYER_PROFILE)
        AppendMenuW(m, MF_STRING | MF_GRAYED, 0, L"Edits are saved as a new preset");
    POINT pt{x, y};
    ClientToScreen(g_wnd, &pt);
    const int cmd = TrackPopupMenu(m, TPM_RETURNCMD | TPM_RIGHTBUTTON, pt.x, pt.y, 0, g_wnd, nullptr);
    DestroyMenu(m);
    if (cmd == 0) return;
    if (cmd == ID_PRESET_NEW) { newPreset(pair); return; }
    if (cmd == ID_UNDO) { undo(pair); return; }
    if (cmd == ID_EXTRA_BYPASS) { setExtrasBypassed(pair, !xs.bypassed); return; }
    if (cmd == ID_BAND_EDIT) { editBandValues(pair, layer, band); return; }
    const int target = cmd >= ID_EXTRA_ADD_AT && cmd < ID_EXTRA_ADD_AT + 6 ? LAYER_EXTRA : layer;
    if (!editable(pair, target)) return;
    pushUndo(pair, target);
    auto bands = bandsOf(pair, target);
    if (cmd == ID_BAND_DELETE) {
        bands.erase(bands.begin() + band);
    } else if (cmd >= ID_BAND_TYPE && cmd < ID_BAND_TYPE + 6) {
        PeqBand& b = bands[size_t(band)];
        const FilterType nt = kTypes[cmd - ID_BAND_TYPE];
        if (!canGain(nt)) b.gainDb = 0;
        if (nt == FilterType::Notch && b.q < 2) b.q = 5;
        if ((nt == FilterType::LowShelf || nt == FilterType::HighShelf || nt == FilterType::LowPass ||
             nt == FilterType::HighPass) && b.q > 2)
            b.q = 0.71;
        b.type = nt;
    } else if ((cmd >= ID_BAND_ADD && cmd < ID_BAND_ADD + 6) || target == LAYER_EXTRA) {
        const FilterType nt = kTypes[target == LAYER_EXTRA ? cmd - ID_EXTRA_ADD_AT : cmd - ID_BAND_ADD];
        const double db = std::clamp(dbAtY(P, float(y), g_rects[pair].frange), -12.0, 12.0);
        bands.push_back({nt, f, canGain(nt) ? db : 0.0, defaultQ(nt)});
    }
    applyBands(pair, target, bands, true);
}

// The card's "extra filters" button: add one at a typical spot, bypass, clear.
void showExtrasMenu(int pair, POINT screenPt) {
    const Extras& xs = g_extras[pair];
    HMENU m = CreatePopupMenu();
    const UINT full = xs.bands.size() >= kMaxBands ? MF_GRAYED : 0;
    const wchar_t* labels[] = {L"Add peak (1 kHz)", L"Add low shelf (105 Hz, +3 dB)", L"Add high shelf (10 kHz, +3 dB)",
                               L"Add low-pass (18 kHz)", L"Add high-pass (30 Hz)", L"Add notch (1 kHz)"};
    for (int i : {1, 2, 0, 4, 3, 5}) AppendMenuW(m, MF_STRING | full, ID_EXTRA_ADD + i, labels[i]);
    if (!xs.bands.empty()) {
        AppendMenuW(m, MF_SEPARATOR, 0, nullptr);
        AppendMenuW(m, MF_STRING | (xs.bypassed ? MF_CHECKED : 0), ID_EXTRA_BYPASS, L"Bypass extra filters");
        AppendMenuW(m, MF_STRING, ID_EXTRA_CLEAR, L"Remove all extra filters");
    }
    AppendMenuW(m, MF_SEPARATOR, 0, nullptr);
    AppendMenuW(m, MF_STRING | MF_GRAYED, 0, L"Drag on the plot to adjust; right-click a band for more");
    const int cmd = TrackPopupMenu(m, TPM_RETURNCMD | TPM_RIGHTBUTTON, screenPt.x, screenPt.y, 0, g_wnd, nullptr);
    DestroyMenu(m);
    if (cmd == ID_EXTRA_BYPASS) { setExtrasBypassed(pair, !xs.bypassed); return; }
    if (cmd == ID_EXTRA_CLEAR) {
        pushUndo(pair, LAYER_EXTRA);
        applyBands(pair, LAYER_EXTRA, {}, true);
        return;
    }
    if (cmd < ID_EXTRA_ADD || cmd >= ID_EXTRA_ADD + 6) return;
    const PeqBand defaults[] = {{FilterType::Peak, 1000, 0, 1.41},    {FilterType::LowShelf, 105, 3, 0.71},
                                {FilterType::HighShelf, 10000, 3, 0.71}, {FilterType::LowPass, 18000, 0, 0.71},
                                {FilterType::HighPass, 30, 0, 0.71},  {FilterType::Notch, 1000, 0, 5}};
    pushUndo(pair, LAYER_EXTRA);
    auto bands = xs.bands;
    bands.push_back(defaults[cmd - ID_EXTRA_ADD]);
    if (g_extras[pair].bypassed) g_extras[pair].bypassed = false;  // adding one means you want to hear it
    applyBands(pair, LAYER_EXTRA, bands, true);
}

void showProfileMenu(int pair, POINT screenPt) {
    scanProfiles();
    PairSettings ps[kMaxPairs];
    snapshot(ps);
    HMENU m = CreatePopupMenu();
    AppendMenuW(m, MF_STRING | (ps[pair].profile[0] ? 0 : MF_CHECKED), ID_MENU_PROFILE, L"No profile");
    for (size_t i = 0; i < g_profiles.size() && i < 500; ++i) {
        const bool sel = _wcsicmp(g_profiles[i].c_str(), ps[pair].profile) == 0;
        AppendMenuW(m, MF_STRING | (sel ? MF_CHECKED : 0), ID_MENU_PROFILE + 1 + int(i), fileName(g_profiles[i]).c_str());
    }
    if (g_profiles.empty()) AppendMenuW(m, MF_STRING | MF_GRAYED, 0, L"(profiles folder is empty)");
    const Curve& c = g_curves[pair];
    AppendMenuW(m, MF_SEPARATOR, 0, nullptr);
    AppendMenuW(m, MF_STRING, ID_PRESET_NEW, L"New parametric preset");
    if (c.isPeq && c.error.empty()) AppendMenuW(m, MF_STRING, ID_PRESET_DUP, L"Duplicate as new preset");
    if (c.isPreset) {
        AppendMenuW(m, MF_STRING, ID_PRESET_RENAME, L"Rename preset…");
        AppendMenuW(m, MF_STRING, ID_PRESET_DELETE, L"Delete preset");
    }
    const int cmd = TrackPopupMenu(m, TPM_RETURNCMD | TPM_RIGHTBUTTON, screenPt.x, screenPt.y, 0, g_wnd, nullptr);
    DestroyMenu(m);
    if (cmd == ID_PRESET_NEW) newPreset(pair);
    else if (cmd == ID_PRESET_DUP) duplicatePreset(pair);
    else if (cmd == ID_PRESET_RENAME) renamePreset(pair);
    else if (cmd == ID_PRESET_DELETE) deletePreset(pair);
    else if (cmd == ID_MENU_PROFILE) setProfile(pair, L"");
    else if (cmd > ID_MENU_PROFILE && cmd < ID_MENU_PROFILE + 1 + int(g_profiles.size()))
        setProfile(pair, g_profiles[size_t(cmd - ID_MENU_PROFILE - 1)]);
}

void showWindow() {
    ShowWindow(g_wnd, IsIconic(g_wnd) ? SW_RESTORE : SW_SHOW);
    SetForegroundWindow(g_wnd);
}

// ------------------------------------------------------------------------------ drawing helpers
void roundRect(GraphicsPath& p, const RectF& r, float rad) {
    const float d = rad * 2;
    p.AddArc(r.X, r.Y, d, d, 180, 90);
    p.AddArc(r.X + r.Width - d, r.Y, d, d, 270, 90);
    p.AddArc(r.X + r.Width - d, r.Y + r.Height - d, d, d, 0, 90);
    p.AddArc(r.X, r.Y + r.Height - d, d, d, 90, 90);
    p.CloseFigure();
}
void fillRound(Graphics& g, const RectF& r, float rad, const Color& c) {
    GraphicsPath p;
    roundRect(p, r, rad);
    SolidBrush b(c);
    g.FillPath(&b, &p);
}
void text(Graphics& g, const std::wstring& s, const RectF& r, float size, const Color& c, bool bold = false,
          StringAlignment h = StringAlignmentNear, StringAlignment v = StringAlignmentCenter) {
    FontFamily ff(L"Segoe UI");
    Font f(&ff, S(size), bold ? FontStyleBold : FontStyleRegular, UnitPixel);
    StringFormat sf;
    sf.SetAlignment(h);
    sf.SetLineAlignment(v);
    sf.SetTrimming(StringTrimmingEllipsisCharacter);
    sf.SetFormatFlags(StringFormatFlagsNoWrap);
    SolidBrush b(c);
    g.DrawString(s.c_str(), -1, &f, r, &sf, &b);
}
bool hit(const RectF& r, int x, int y) { return r.Contains(PointF(float(x), float(y))); }

float xOf(const RectF& plot, double f) {
    return plot.X + plot.Width * float(std::log(f / kFMin) / std::log(kFMax / kFMin));
}
float yOf(const RectF& plot, double db, double range) {
    return plot.Y + plot.Height * float(0.5 - 0.5 * db / range);
}

Color alpha(const Color& c, BYTE a) { return Color(a, c.GetR(), c.GetG(), c.GetB()); }

const Color cMeasured(255, 232, 176, 84), cTarget(255, 190, 196, 206);

// Symmetric dB range (multiple of 3) that fits the given extremes.
double fitRange(double peakAbsDb) { return std::clamp(std::ceil((peakAbsDb + 1.5) / 3.0) * 3.0, 6.0, 24.0); }

void drawGrid(Graphics& g, const RectF& plot, double range, const wchar_t* title) {
    fillRound(g, plot, S(6), Color(255, 21, 23, 28));
    Pen grid(cGrid, S(1));
    // frequency grid
    const double fl[] = {20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000};
    const wchar_t* fn[] = {L"20", L"50", L"100", L"200", L"500", L"1k", L"2k", L"5k", L"10k", L"20k"};
    for (int i = 0; i < 10; ++i) {
        const float x = xOf(plot, fl[i]);
        g.DrawLine(&grid, x, plot.Y, x, plot.Y + plot.Height);
        text(g, fn[i], RectF(x - S(20), plot.Y + plot.Height - S(16), S(40), S(14)), 10, cDim, false,
             StringAlignmentCenter);
    }
    // level grid
    const double step = range <= 6 ? 2 : (range <= 12 ? 3 : 6);
    for (double db = -range; db <= range + 1e-9; db += step) {
        const float y = yOf(plot, db, range);
        Pen p(db == 0 ? cLine : cGrid, S(db == 0 ? 1.5f : 1));
        g.DrawLine(&p, plot.X, y, plot.X + plot.Width, y);
        wchar_t lab[16];
        swprintf(lab, 16, L"%+.0f", db);
        if (db != -range && db != range)
            text(g, lab, RectF(plot.X + S(4), y - S(8), S(40), S(16)), 10, cDim);
    }
    text(g, title, RectF(plot.X + S(34), plot.Y + S(6), std::max(S(200), plot.Width - S(300)), S(16)), 10, cDim, true);
}

// A dB curve on the grid frequencies; NaN points break the line.
void drawDb(Graphics& g, const RectF& plot, const std::vector<double>& db, double range, const Color& col,
            float width, bool dashed) {
    Pen pen(col, S(width));
    pen.SetLineJoin(LineJoinRound);
    if (dashed) pen.SetDashStyle(DashStyleDash);
    std::vector<PointF> pts;
    auto flush = [&] {
        if (pts.size() > 1) g.DrawLines(&pen, pts.data(), INT(pts.size()));
        pts.clear();
    };
    for (size_t i = 0; i < g_freqs.size(); ++i) {
        if (std::isnan(db[i])) { flush(); continue; }
        pts.emplace_back(xOf(plot, g_freqs[i]), yOf(plot, std::clamp(db[i], -range, range), range));
    }
    flush();
}

// Response of a correction blended with the (level-matched) dry signal at amount w, as the driver applies it.
std::vector<double> appliedDb(const std::vector<cd>& H, double w, double dryGain) {
    std::vector<double> db(H.size());
    for (size_t i = 0; i < H.size(); ++i) db[i] = toDb(dryGain * (1.0 - w) + w * H[i]);
    return db;
}

void drawLegend(Graphics& g, const RectF& plot, std::initializer_list<std::tuple<const wchar_t*, Color, bool>> items) {
    float x = plot.X + plot.Width - S(10);
    const float y = plot.Y + S(6);
    for (auto it = std::rbegin(items); it != std::rend(items); ++it) {
        const auto& [label, col, dashed] = *it;
        const float tw = S(7.f * float(wcslen(label)) + 6);
        x -= tw;
        text(g, label, RectF(x, y, tw, S(16)), 11, cDim);
        Pen p(col, S(2.2f));
        if (dashed) p.SetDashStyle(DashStyleDash);
        g.DrawLine(&p, x - S(22), y + S(8), x - S(4), y + S(8));
        x -= S(36);
    }
}

void drawFilterPlot(Graphics& g, const RectF& plot, int pair, const PairSettings& s, bool alive) {
    const Curve& c = g_curves[pair];
    Rects& R = g_rects[pair];
    std::vector<PointF>& marks = R.marks;
    const Extras& xs = g_extras[pair];
    const double wet = s.enabled ? s.wet : 0.0;
    double peak = std::max(c.peakAbsDb, c.effPeakDb);
    for (double m : c.bandMarkDb) peak = std::max(peak, std::abs(m));
    for (double m : xs.bandMarkDb) peak = std::max(peak, std::abs(m));
    const double range = g_bandDrag.pair == pair && g_bandDrag.moved ? g_bandDrag.range : fitRange(peak);
    R.fplot = plot;
    R.frange = range;
    drawGrid(g, plot, range, c.isPeq || !xs.bands.empty() ? L"FILTER  •  drag a band, wheel = Q, right-click = more"
                                                          : L"FILTER  •  right-click to add an extra filter");
    marks.clear();
    if (c.L.empty()) return;

    Region clip(plot);
    g.SetClip(&clip);
    // each parametric band on its own (no preamp), faint; extra filters in their own colour
    const size_t nProfile = c.bandDb.size();
    auto hot = [&](size_t marker) { return g_hoverPair == pair && int(marker) == g_hoverBand; };
    for (size_t k = 0; k < nProfile; ++k)
        drawDb(g, plot, c.bandDb[k], range, hot(k) ? alpha(cText, 200) : alpha(cDim, 70), hot(k) ? 1.6f : 1.f, false);
    const BYTE extraAlpha = xs.bypassed ? 60 : 130;
    for (size_t k = 0; k < xs.bandDb.size(); ++k)
        drawDb(g, plot, xs.bandDb[k], range, hot(nProfile + k) ? alpha(cExtra, 230) : alpha(cExtra, extraAlpha),
               hot(nProfile + k) ? 1.6f : 1.f, xs.bypassed);
    // the full correction, faint, so you can see what dry/wet is scaling
    const bool stereo = !c.isPeq;  // PEQ is identical on both channels
    drawDb(g, plot, appliedDb(c.effL, 1.0, c.effDryGain), range, alpha(cAccent, 70), 1.2f, false);
    if (stereo) drawDb(g, plot, appliedDb(c.effR, 1.0, c.effDryGain), range, alpha(cAccent2, 70), 1.2f, false);
    // what is actually applied now
    const Color l = s.enabled ? cAccent : cOff, r = s.enabled ? cAccent2 : cOff;
    drawDb(g, plot, appliedDb(c.effL, wet, c.effDryGain), range, l, 2.4f, false);
    if (stereo) drawDb(g, plot, appliedDb(c.effR, wet, c.effDryGain), range, r, 2.0f, true);
    // band markers at (Fc, the band's own gain there): profile bands hollow, extras filled
    const float rad = S(4);
    SolidBrush fillB(cCard);
    Pen ring(s.enabled ? cText : cDim, S(1.5f));
    for (size_t k = 0; k < c.bands.size(); ++k) {
        const double fc = std::clamp(c.bands[k].fc, kFMin, kFMax);
        const PointF p(xOf(plot, fc), yOf(plot, std::clamp(c.bandMarkDb[k], -range, range), range));
        marks.push_back(p);
        g.FillEllipse(&fillB, p.X - rad, p.Y - rad, 2 * rad, 2 * rad);
        g.DrawEllipse(&ring, p.X - rad, p.Y - rad, 2 * rad, 2 * rad);
    }
    SolidBrush fillX(xs.bypassed || !s.enabled ? alpha(cExtra, 90) : cExtra);
    Pen ringX(cCard, S(1.5f));
    for (size_t k = 0; k < xs.bands.size(); ++k) {
        const double fc = std::clamp(xs.bands[k].fc, kFMin, kFMax);
        const PointF p(xOf(plot, fc), yOf(plot, std::clamp(xs.bandMarkDb[k], -range, range), range));
        marks.push_back(p);
        g.FillEllipse(&fillX, p.X - rad - S(0.5f), p.Y - rad - S(0.5f), 2 * rad + S(1), 2 * rad + S(1));
        g.DrawEllipse(&ringX, p.X - rad - S(0.5f), p.Y - rad - S(0.5f), 2 * rad + S(1), 2 * rad + S(1));
    }
    g.ResetClip();

    const bool extras = !xs.bands.empty();
    if (c.isPeq && extras)
        drawLegend(g, plot, {{L"Applied", l, false}, {L"Bands", alpha(cDim, 160), false}, {L"Extra", cExtra, xs.bypassed}});
    else if (c.isPeq) drawLegend(g, plot, {{L"Applied", l, false}, {L"Bands", alpha(cDim, 160), false}});
    else if (extras) drawLegend(g, plot, {{L"Left", l, false}, {L"Right", r, true}, {L"Extra", cExtra, xs.bypassed}});
    else drawLegend(g, plot, {{L"Left", l, false}, {L"Right", r, true}});
    if (!alive) text(g, L"driver not running", RectF(plot.X, plot.Y + plot.Height - S(34), plot.Width - S(10), S(16)),
                     11, cWarn, false, StringAlignmentFar);
}

// Measured response, target, and what you should hear with the correction as currently applied.
// Measured and expected are level-aligned to the target (or 0 dB) over 300 Hz - 3 kHz.
void drawResponsePlot(Graphics& g, const RectF& plot, const Curve& c, const PairSettings& s) {
    const double wet = s.enabled ? s.wet : 0.0;
    const double ref = c.hasTarget ? midMean(c.targetDb) : 0.0;
    const bool splitMeas = !c.measDbR.empty();
    std::vector<double> measL = c.measDb, measR = splitMeas ? c.measDbR : c.measDb;
    std::vector<double> expL = appliedDb(c.effL, wet, c.effDryGain), expR = appliedDb(c.effR, wet, c.effDryGain);
    for (size_t i = 0; i < measL.size(); ++i) { expL[i] += measL[i]; expR[i] += measR[i]; }
    const double mlOff = ref - midMean(measL), mrOff = ref - midMean(measR);
    const double lOff = ref - midMean(expL), rOff = ref - midMean(expR);
    double peak = 0;
    for (size_t i = 0; i < measL.size(); ++i) {
        measL[i] += mlOff; measR[i] += mrOff; expL[i] += lOff; expR[i] += rOff;
        for (double v : {measL[i], measR[i], expL[i], expR[i], c.targetDb.empty() ? 0.0 : c.targetDb[i]})
            if (!std::isnan(v)) peak = std::max(peak, std::abs(v));
    }
    const double range = fitRange(peak);
    drawGrid(g, plot, range, c.measInferred ? L"RESPONSE  •  inferred from FIR"
                                            : L"RESPONSE  •  aligned 300 Hz–3 kHz");

    Region clip(plot);
    g.SetClip(&clip);
    if (c.hasTarget) drawDb(g, plot, c.targetDb, range, alpha(cTarget, 170), 1.4f, true);
    drawDb(g, plot, measL, range, alpha(cMeasured, 210), 1.6f, false);
    if (splitMeas) drawDb(g, plot, measR, range, alpha(cMeasured, 150), 1.4f, true);
    const Color l = s.enabled ? cAccent : cOff, r = s.enabled ? cAccent2 : cOff;
    const bool stereo = !c.isPeq;  // PEQ is identical on both channels
    drawDb(g, plot, expL, range, l, 2.4f, false);
    if (stereo) drawDb(g, plot, expR, range, r, 2.0f, true);
    g.ResetClip();

    if (c.hasTarget)
        drawLegend(g, plot, {{L"Measured", cMeasured, false}, {L"Target", cTarget, true}, {L"With EQ", l, false}});
    else if (splitMeas)
        drawLegend(g, plot, {{L"Uncorrected L/R", cMeasured, false}, {L"With EQ L", l, false}, {L"R", r, true}});
    else
        drawLegend(g, plot, {{L"Measured", cMeasured, false}, {L"With EQ", l, false}});
}

const wchar_t* bandTypeName(FilterType t) {
    switch (t) {
    case FilterType::Peak: return L"Peak";
    case FilterType::LowShelf: return L"Low shelf";
    case FilterType::HighShelf: return L"High shelf";
    case FilterType::LowPass: return L"Low-pass";
    case FilterType::HighPass: return L"High-pass";
    default: return L"Notch";
    }
}

void drawBandTooltip(Graphics& g, const RectF& bounds, const PointF& at, int layer, int index, const PeqBand& b) {
    wchar_t s[128];
    const double fc = b.fc;
    swprintf(s, 128, fc >= 1000 ? L"%s%d  %s  %.2f kHz  %+.1f dB  Q %.2f" : L"%s%d  %s  %.0f Hz  %+.1f dB  Q %.2f",
             layer == LAYER_EXTRA ? L"Extra " : L"", index + 1, bandTypeName(b.type), fc >= 1000 ? fc / 1000 : fc,
             b.gainDb, b.q);
    const float w = S(7.f * float(wcslen(s)) + 12), h = S(24);
    float x = std::clamp(at.X - w / 2, bounds.X, bounds.X + bounds.Width - w);
    float y = at.Y - h - S(10);
    if (y < bounds.Y) y = at.Y + S(10);
    const RectF r(x, y, w, h);
    fillRound(g, r, S(5), Color(240, 44, 49, 59));
    text(g, s, r, 11, cText, false, StringAlignmentCenter);
}

// Meter fill height in px, x2, +1 when it's in the clipping colour: changes only when the drawing does.
int meterKey(const RectF& r, float level) {
    const float db = level > 1e-6f ? 20 * std::log10(level) : -90;
    const float frac = std::clamp((db + 60) / 60, 0.f, 1.f);
    return int(std::lround(r.Height * frac)) * 2 + (db > -1 ? 1 : 0);
}

void drawMeterFill(Graphics& g, const RectF& r, float level) {
    const int key = meterKey(r, level);
    const float h = float(key / 2);
    if (h <= 0) return;
    fillRound(g, RectF(r.X, r.Y + r.Height - h, r.Width, h), S(2), key & 1 ? cWarn : cAccent);
}

void freeSurface(Surface& s) {
    if (s.dc) {
        SelectObject(s.dc, s.old);
        DeleteObject(s.bmp);
        DeleteDC(s.dc);
    }
    s = {};
}

void ensureSurface(Surface& s, int w, int h) {
    if (s.dc && s.w == w && s.h == h) return;
    freeSurface(s);
    BITMAPINFO bi = {};
    bi.bmiHeader = {sizeof(BITMAPINFOHEADER), w, -h, 1, 32, BI_RGB};
    void* bits = nullptr;
    HDC screen = GetDC(nullptr);
    s.dc = CreateCompatibleDC(screen);
    s.bmp = CreateDIBSection(screen, &bi, DIB_RGB_COLORS, &bits, nullptr, 0);
    ReleaseDC(nullptr, screen);
    s.old = HBITMAP(SelectObject(s.dc, s.bmp));
    s.w = w;
    s.h = h;
}

// Everything except the meter fills.
void renderUi(HDC hdc, int W, int H) {
    Graphics g(hdc);
    g.SetSmoothingMode(SmoothingModeAntiAlias);
    g.SetTextRenderingHint(TextRenderingHintClearTypeGridFit);
    SolidBrush bg(cBg);
    g.FillRectangle(&bg, 0, 0, W, H);

    PairSettings ps[kMaxPairs];
    snapshot(ps);
    const float pad = S(16);

    // ---- header
    text(g, L"EQ Router", RectF(pad, S(10), S(200), S(30)), 20, cText, true);
    std::wstring status;
    Color statusCol = cDim;
    if (g_driverAlive) {
        wchar_t s[200];
        swprintf(s, 200, L"%s  \u2022  %.0f Hz  \u2022  %d-sample buffer", g_cb->targetDriver, g_cb->sampleRate,
                 g_cb->bufferSize);
        status = s;
    } else if (g_staleDriver) {
        status = L"Old EQ Router driver loaded \u2014 re-register this build, restart Voicemeeter";
        statusCol = cWarn;
    } else {
        status = L"Driver not running \u2014 select \"EQ Router\" as Voicemeeter A1";
        if (g_cb->driverError[0]) status += std::wstring(L"  (") + g_cb->driverError + L")";
        statusCol = cWarn;
    }
    text(g, status, RectF(pad + S(150), S(14), W - S(560), S(24)), 12, statusCol);
    const float bw = S(118), bh = S(28), by = S(12);
    g_btnStartup = RectF(W - pad - bw * 3 - S(16), by, bw, bh);
    g_btnRescan = RectF(W - pad - bw * 2 - S(8), by, bw, bh);
    g_btnFolder = RectF(W - pad - bw, by, bw, bh);
    const bool st = startupEnabled();
    fillRound(g, g_btnStartup, S(6), st ? Color(255, 38, 70, 58) : cCardHi);
    text(g, st ? L"\u2713 Start with Windows" : L"Start with Windows", g_btnStartup, 11, st ? cAccent : cDim, false,
         StringAlignmentCenter);
    fillRound(g, g_btnRescan, S(6), cCardHi);
    text(g, L"Rescan profiles", g_btnRescan, 11, cText, false, StringAlignmentCenter);
    fillRound(g, g_btnFolder, S(6), cCardHi);
    text(g, L"Open profiles folder", g_btnFolder, 11, cText, false, StringAlignmentCenter);

    // ---- one card per output pair
    const float top = S(52), gap = S(12);
    const float cardH = (H - top - pad - gap * float(g_pairs - 1)) / float(g_pairs);
    for (int p = 0; p < g_pairs; ++p) {
        Rects& R = g_rects[p];
        const PairSettings& s = ps[p];
        R.card = RectF(pad, top + float(p) * (cardH + gap), W - 2 * pad, cardH);
        fillRound(g, R.card, S(10), cCard);
        const float lx = R.card.X + S(16), lw = S(250);
        float y = R.card.Y + S(14);

        // title + outputs
        wchar_t outs[32];
        swprintf(outs, 32, L"Outputs %d\u2013%d", 2 * p + 1, 2 * p + 2);
        text(g, pairLabel(p), RectF(lx, y, lw - S(70), S(24)), 16, cText, true);
        text(g, outs, RectF(lx, y + S(22), lw, S(18)), 11, cDim);

        // on/off pill
        R.toggle = RectF(lx + lw - S(62), y + S(2), S(58), S(26));
        fillRound(g, R.toggle, S(13), s.enabled ? cAccent : cOff);
        const float kx = s.enabled ? R.toggle.X + R.toggle.Width - S(24) : R.toggle.X + S(2);
        SolidBrush knob(Color(255, 245, 247, 250));
        g.FillEllipse(&knob, kx, R.toggle.Y + S(2), S(22), S(22));
        text(g, s.enabled ? L"ON" : L"OFF",
             RectF(s.enabled ? R.toggle.X + S(6) : R.toggle.X + S(26), R.toggle.Y, S(30), R.toggle.Height), 10,
             s.enabled ? Color(255, 12, 40, 30) : cText, true, StringAlignmentCenter);
        y += S(52);

        // profile browser:  < name >
        text(g, L"PROFILE", RectF(lx, y, lw, S(16)), 10, cDim, true);
        y += S(18);
        R.prev = RectF(lx, y, S(30), S(32));
        R.next = RectF(lx + lw - S(30), y, S(30), S(32));
        R.name = RectF(lx + S(34), y, lw - S(68), S(32));
        fillRound(g, R.prev, S(6), cCardHi);
        fillRound(g, R.next, S(6), cCardHi);
        fillRound(g, R.name, S(6), cCardHi);
        text(g, L"\u25C0", R.prev, 12, cText, false, StringAlignmentCenter);
        text(g, L"\u25B6", R.next, 12, cText, false, StringAlignmentCenter);
        const std::wstring pname = s.profile[0] ? stem(s.profile) : L"No profile";
        text(g, pname + L"  \u25BE", RectF(R.name.X + S(8), R.name.Y, R.name.Width - S(16), R.name.Height), 12,
             s.profile[0] ? cText : cDim, false, StringAlignmentCenter);
        y += S(44);

        // dry / wet slider
        text(g, L"DRY / WET", RectF(lx, y, lw, S(16)), 10, cDim, true);
        wchar_t pct[16];
        swprintf(pct, 16, L"%d%%", int(std::lround(s.wet * 100)));
        text(g, pct, RectF(lx, y, lw, S(16)), 11, s.enabled ? cText : cDim, true, StringAlignmentFar);
        y += S(22);
        R.slider = RectF(lx, y, lw, S(22));
        const float ty = R.slider.Y + R.slider.Height / 2;
        fillRound(g, RectF(lx, ty - S(3), lw, S(6)), S(3), cCardHi);
        fillRound(g, RectF(lx, ty - S(3), lw * s.wet, S(6)), S(3), s.enabled ? cAccent : cOff);
        SolidBrush thumb(Color(255, 245, 247, 250));
        g.FillEllipse(&thumb, lx + lw * s.wet - S(8), ty - S(8), S(16), S(16));
        y += S(30);

        // meters + status line
        const float meterTop = y, meterH = std::max(S(20), R.card.Y + R.card.Height - S(36) - meterTop);
        g_meterRect[2 * p] = RectF(lx, meterTop, S(8), meterH);
        g_meterRect[2 * p + 1] = RectF(lx + S(12), meterTop, S(8), meterH);
        fillRound(g, g_meterRect[2 * p], S(2), Color(255, 21, 23, 28));
        fillRound(g, g_meterRect[2 * p + 1], S(2), Color(255, 21, 23, 28));
        std::wstring info;
        Color infoCol = cDim;
        if (g_driverAlive && g_cb->status[p].error[0]) { info = g_cb->status[p].error; infoCol = cWarn; }
        else if (!g_curves[p].error.empty()) { info = g_curves[p].error; infoCol = cWarn; }
        else if (s.profile[0]) {
            const Curve& c = g_curves[p];
            wchar_t d[128];
            if (c.isPeq)
                swprintf(d, 128, L"%s\n%zu bands  \u2022  preamp %+.1f dB",
                         c.isPreset ? L"Parametric preset (yours)" : L"Parametric EQ  \u2022  edits save as a new preset",
                         c.bands.size(), c.preampDb);
            else if (std::abs(c.firRate - deviceRate()) > 0.5)  // the driver resamples it on load
                swprintf(d, 128, L"Measured FIR\n%zu taps  \u2022  %.1f \u2192 %.1f kHz  \u2022  headroom %+.1f dB",
                         c.firTaps, c.firRate / 1000.0, deviceRate() / 1000.0, 20 * std::log10(c.headroom));
            else
                swprintf(d, 128, L"Measured FIR\n%zu taps  \u2022  %.1f kHz  \u2022  headroom %+.1f dB", c.firTaps,
                         c.firRate / 1000.0, 20 * std::log10(c.headroom));
            info = d;
            if (!s.enabled) info += c.effDryGain < 1 ? L"  \u2022  bypassed, level-matched" : L"  \u2022  bypassed";
            else if (s.wet < 0.999f) info += L"  \u2022  partial mix";
            info += c.measInferred ? L"\nResponse inferred from correction"
                    : c.hasMeas    ? L"\nMeasured response loaded"
                                   : L"\nNo measurement (add " + stem(s.profile) + L".csv)";
        }
        {
            FontFamily ff(L"Segoe UI");
            Font f(&ff, S(11), FontStyleRegular, UnitPixel);
            StringFormat sf;
            sf.SetTrimming(StringTrimmingEllipsisCharacter);
            sf.SetFormatFlags(StringFormatFlagsNoWrap);  // one line per \n, trimmed
            SolidBrush b(infoCol);
            g.DrawString(info.c_str(), -1, &f, RectF(lx + S(28), meterTop, lw - S(28), S(48)), &sf, &b);
        }

        // extra filters on top of the profile
        {
            const Extras& xs = g_extras[p];
            const float ey = std::min(meterTop + S(54), R.card.Y + R.card.Height - S(60));
            R.extras = RectF(lx + S(28), ey, lw - S(28), S(26));
            fillRound(g, R.extras, S(6), cCardHi);
            std::wstring label;
            Color col = cDim;
            if (xs.bands.empty()) {
                label = L"+ Extra filter";
            } else {
                wchar_t e[96];
                if (xs.bypassed)
                    swprintf(e, 96, L"Extra filters: %zu, bypassed  ▾", xs.bands.size());
                else
                    swprintf(e, 96, L"Extra filters: %zu  •  gain %+.1f dB  ▾", xs.bands.size(), xs.gainDb);
                label = e;
                col = xs.bypassed ? cDim : cExtra;
            }
            text(g, label, RectF(R.extras.X + S(10), R.extras.Y, R.extras.Width - S(20), R.extras.Height), 11, col);
        }
        text(g, L"Ctrl+Alt+" + std::to_wstring(p + 1) + L" toggle  \u2022  +Shift next profile",
             RectF(lx, R.card.Y + R.card.Height - S(28), lw + S(40), S(16)), 10, Color(255, 96, 104, 118));

        // plot
        R.plot = RectF(R.card.X + S(16) + lw + S(24), R.card.Y + S(12), R.card.Width - lw - S(56),
                       R.card.Height - S(24));
        const Curve& c = g_curves[p];
        if (c.hasMeas) {  // filter on top, measured / expected response below
            const float split = S(8), fh = (R.plot.Height - split) * 0.45f;
            const RectF upper(R.plot.X, R.plot.Y, R.plot.Width, fh);
            const RectF lower(R.plot.X, R.plot.Y + fh + split, R.plot.Width, R.plot.Height - fh - split);
            drawFilterPlot(g, upper, p, s, g_driverAlive);
            drawResponsePlot(g, lower, c, s);
        } else {
            drawFilterPlot(g, R.plot, p, s, g_driverAlive);
        }
        if (g_hoverPair == p && g_hoverBand >= 0 && size_t(g_hoverBand) < R.marks.size()) {
            const auto [layer, band] = markerBand(p, g_hoverBand);
            const auto& bands = bandsOf(p, layer);
            if (size_t(band) < bands.size())
                drawBandTooltip(g, R.plot, R.marks[size_t(g_hoverBand)], layer, band, bands[size_t(band)]);
        }
    }
}

// Re-renders the UI only if it changed, then composes the invalid area with the meter fills.
void paint(HDC hdc, const RECT& client, const RECT& upd) {
    const int W = client.right - client.left, H = client.bottom - client.top;
    if (W <= 0 || H <= 0) return;
    if (g_ui.w != W || g_ui.h != H) g_dirty = true;
    ensureSurface(g_ui, W, H);
    ensureSurface(g_comp, W, H);
    if (g_dirty) {
        renderUi(g_ui.dc, W, H);
        g_dirty = false;
    }
    const int ux = upd.left, uy = upd.top, uw = upd.right - upd.left, uh = upd.bottom - upd.top;
    BitBlt(g_comp.dc, ux, uy, uw, uh, g_ui.dc, ux, uy, SRCCOPY);
    {
        Graphics g(g_comp.dc);
        g.SetSmoothingMode(SmoothingModeAntiAlias);
        const RectF u{float(ux), float(uy), float(uw), float(uh)};
        for (int c = 0; c < 2 * g_pairs; ++c) {
            g_meterShown[c] = meterKey(g_meterRect[c], g_meter[c]);
            if (u.IntersectsWith(g_meterRect[c])) drawMeterFill(g, g_meterRect[c], g_meter[c]);
        }
    }
    BitBlt(hdc, ux, uy, uw, uh, g_comp.dc, ux, uy, SRCCOPY);
}

void invalidateMeter(int c) {
    const RectF& r = g_meterRect[c];
    RECT rc{LONG(std::floor(r.X)) - 1, LONG(std::floor(r.Y)) - 1, LONG(std::ceil(r.X + r.Width)) + 1,
            LONG(std::ceil(r.Y + r.Height)) + 1};
    InvalidateRect(g_wnd, &rc, FALSE);
}

// The meter timer runs only while the window can be seen.
void setMetersRunning(bool on) {
    if (on) {
        for (int c = 0; c < 2 * kMaxPairs; ++c) g_cb->peak[c] = 0.f;  // drop what piled up while hidden
        SetTimer(g_wnd, TIMER_METERS, 33, nullptr);
    } else {
        KillTimer(g_wnd, TIMER_METERS);
    }
}

// Everything the status line, cards and error text show that the driver or another writer can change.
uint64_t statusSignature() {
    uint64_t h = 1469598103934665603ull;
    auto mix = [&](const void* p, size_t n) {
        for (size_t i = 0; i < n; ++i) h = (h ^ static_cast<const unsigned char*>(p)[i]) * 1099511628211ull;
    };
    const LONG seq = g_cb->seq;
    const double sr = g_cb->sampleRate;
    const int32_t buf = g_cb->bufferSize;
    mix(&seq, sizeof seq);
    mix(&g_driverAlive, sizeof g_driverAlive);
    mix(&g_staleDriver, sizeof g_staleDriver);
    mix(&sr, sizeof sr);
    mix(&buf, sizeof buf);
    mix(g_cb->targetDriver, sizeof g_cb->targetDriver);
    mix(g_cb->driverError, sizeof g_cb->driverError);
    mix(g_cb->status, sizeof g_cb->status);
    return h;
}

// ------------------------------------------------------------------------------ input
void setWetFromX(int pair, int x, bool persist) {
    const RectF& r = g_rects[pair].slider;
    const float w = std::clamp((float(x) - r.X) / r.Width, 0.f, 1.f);
    editPair(pair, [&](PairSettings& s) { s.wet = std::round(w * 100) / 100; }, persist);
}

void onClick(int x, int y) {
    if (hit(g_btnFolder, x, y)) {
        ShellExecuteW(nullptr, L"open", profilesDir().c_str(), nullptr, nullptr, SW_SHOWNORMAL);
        return;
    }
    if (hit(g_btnRescan, x, y)) { scanProfiles(); loadAllExtras(); refreshCurves(true); redraw(); return; }
    if (hit(g_btnStartup, x, y)) { setStartup(!startupEnabled()); redraw(); return; }
    for (int p = 0; p < g_pairs; ++p) {
        const Rects& R = g_rects[p];
        if (hit(R.toggle, x, y)) { editPair(p, [](PairSettings& s) { s.enabled = !s.enabled; }); return; }
        if (hit(R.prev, x, y)) { stepProfile(p, -1); return; }
        if (hit(R.next, x, y)) { stepProfile(p, +1); return; }
        if (hit(R.name, x, y)) {
            POINT pt{LONG(R.name.X), LONG(R.name.Y + R.name.Height)};
            ClientToScreen(g_wnd, &pt);
            showProfileMenu(p, pt);
            return;
        }
        if (hit(RectF(R.slider.X - S(8), R.slider.Y, R.slider.Width + S(16), R.slider.Height), x, y)) {
            g_dragPair = p;
            SetCapture(g_wnd);
            setWetFromX(p, x, false);
            return;
        }
        if (hit(R.extras, x, y)) {
            POINT pt{LONG(R.extras.X), LONG(R.extras.Y + R.extras.Height)};
            ClientToScreen(g_wnd, &pt);
            showExtrasMenu(p, pt);
            return;
        }
        if (const int k = markerAt(p, x, y); k >= 0) {  // press on a band marker: drag it
            const auto [layer, band] = markerBand(p, k);
            g_bandDrag = BandDrag{p, layer, band, x, y, bandsOf(p, layer)[size_t(band)], R.frange, false};
            SetCapture(g_wnd);
            return;
        }
        if (hit(R.plot, x, y)) {  // click the plot for a quick A/B
            editPair(p, [](PairSettings& s) { s.enabled = !s.enabled; });
            return;
        }
    }
}

// Dragging a band marker: horizontal = frequency, vertical = gain (the marker sits at the
// band's own gain at Fc, which for a shelf is half its gain, so shelves move at 2x).
void onBandDrag(int x, int y) {
    BandDrag& d = g_bandDrag;
    if (!d.moved) {
        if (std::abs(x - d.x0) + std::abs(y - d.y0) < int(S(3))) return;
        // first real movement: fork the profile if needed, then start an undo step
        if (!editable(d.pair, d.layer) || size_t(d.band) >= bandsOf(d.pair, d.layer).size()) {
            d.pair = -1;
            ReleaseCapture();
            return;
        }
        pushUndo(d.pair, d.layer);
        d.moved = true;
        SetTimer(g_wnd, TIMER_SAVE, 40, nullptr);
    }
    const RectF& P = g_rects[d.pair].fplot;
    PeqBand b = d.start;
    b.fc = d.start.fc * std::pow(kFMax / kFMin, double(x - d.x0) / P.Width);
    if (canGain(b.type)) {
        const double ddb = -double(y - d.y0) / P.Height * 2 * d.range;
        b.gainDb = d.start.gainDb + ddb * (b.type == FilterType::Peak ? 1 : 2);
    }
    auto bands = bandsOf(d.pair, d.layer);
    bands[size_t(d.band)] = b;
    g_hoverPair = d.pair;  // keep the tooltip on the band being dragged
    g_hoverBand = d.band + (d.layer == LAYER_EXTRA ? int(g_curves[d.pair].bands.size()) : 0);
    applyBands(d.pair, d.layer, bands, false);
}

void endBandDrag() {
    if (g_bandDrag.pair < 0) return;
    const int p = g_bandDrag.pair;
    const bool moved = g_bandDrag.moved;
    g_bandDrag = BandDrag{};
    ReleaseCapture();
    if (moved) {
        KillTimer(g_wnd, TIMER_SAVE);
        flushSave(p);
    }
    redraw();
}

// Highlights the parametric band whose marker is under the cursor.
void onHover(int x, int y) {
    int hp = -1, hb = -1;
    float best = S(9) * S(9);
    for (int p = 0; p < g_pairs; ++p)
        for (size_t k = 0; k < g_rects[p].marks.size(); ++k) {
            const float dx = g_rects[p].marks[k].X - float(x), dy = g_rects[p].marks[k].Y - float(y);
            if (dx * dx + dy * dy < best) { best = dx * dx + dy * dy; hp = p; hb = int(k); }
        }
    if (hp != g_hoverPair || hb != g_hoverBand) {
        g_hoverPair = hp;
        g_hoverBand = hb;
        redraw();
    }
    TRACKMOUSEEVENT tme{sizeof(tme), TME_LEAVE, g_wnd, 0};
    TrackMouseEvent(&tme);
}

void onWheel(int x, int y, int delta) {
    for (int p = 0; p < g_pairs; ++p) {
        const Rects& R = g_rects[p];
        if (const int k = markerAt(p, x, y); k >= 0) {  // wheel on a band marker: Q
            const auto [layer, band] = markerBand(p, k);
            if (!editable(p, layer) || size_t(band) >= bandsOf(p, layer).size()) return;
            const DWORD now = GetTickCount();
            if (g_lastWheelBand != k || g_lastEditPair != p || now - g_lastWheelEdit > 1000) pushUndo(p, layer);
            g_lastWheelBand = k;
            g_lastWheelEdit = now;
            auto bands = bandsOf(p, layer);
            bands[size_t(band)].q *= delta > 0 ? 1.12 : 1 / 1.12;
            g_hoverPair = p;
            g_hoverBand = k;
            applyBands(p, layer, bands, true);
            return;
        }
        if (hit(R.slider, x, y)) {
            editPair(p, [&](PairSettings& s) { s.wet = std::clamp(s.wet + (delta > 0 ? 0.05f : -0.05f), 0.f, 1.f); });
            return;
        }
        if (hit(R.name, x, y) || hit(R.prev, x, y) || hit(R.next, x, y)) { stepProfile(p, delta > 0 ? -1 : 1); return; }
    }
}

// ------------------------------------------------------------------------------ tray
void addTrayIcon() {
    g_nid = {};
    g_nid.cbSize = sizeof(g_nid);
    g_nid.hWnd = g_wnd;
    g_nid.uID = 1;
    g_nid.uFlags = NIF_ICON | NIF_MESSAGE | NIF_TIP;
    g_nid.uCallbackMessage = WM_TRAY;
    g_nid.hIcon = LoadIconW(GetModuleHandleW(nullptr), MAKEINTRESOURCEW(1));
    if (!g_nid.hIcon) g_nid.hIcon = LoadIconW(nullptr, IDI_APPLICATION);
    wcscpy_s(g_nid.szTip, L"EQ Router");
    Shell_NotifyIconW(NIM_ADD, &g_nid);
}

void showTrayMenu() {
    PairSettings ps[kMaxPairs];
    snapshot(ps);
    HMENU m = CreatePopupMenu();
    AppendMenuW(m, MF_STRING | MF_DEFAULT, ID_MENU_SHOW, L"Open EQ Router");
    AppendMenuW(m, MF_SEPARATOR, 0, nullptr);
    for (int p = 0; p < g_pairs; ++p) {
        const std::wstring lab = pairLabel(p) + L"  (" + (ps[p].profile[0] ? stem(ps[p].profile) : L"no profile") + L")";
        AppendMenuW(m, MF_STRING | (ps[p].enabled ? MF_CHECKED : 0), ID_MENU_TOGGLE + p, lab.c_str());
    }
    AppendMenuW(m, MF_SEPARATOR, 0, nullptr);
    AppendMenuW(m, MF_STRING, ID_MENU_EXIT, L"Exit (corrections keep running)");
    POINT pt;
    GetCursorPos(&pt);
    SetForegroundWindow(g_wnd);
    const int cmd = TrackPopupMenu(m, TPM_RETURNCMD | TPM_RIGHTBUTTON, pt.x, pt.y, 0, g_wnd, nullptr);
    PostMessageW(g_wnd, WM_NULL, 0, 0);
    DestroyMenu(m);
    if (cmd == ID_MENU_SHOW) showWindow();
    else if (cmd == ID_MENU_EXIT) DestroyWindow(g_wnd);
    else if (cmd >= ID_MENU_TOGGLE && cmd < ID_MENU_TOGGLE + kMaxPairs)
        editPair(cmd - ID_MENU_TOGGLE, [](PairSettings& s) { s.enabled = !s.enabled; });
}

// ------------------------------------------------------------------------------ window proc
void updateScale() {
    const UINT dpi = GetDpiForWindow(g_wnd);
    g_scale = dpi ? float(dpi) / 96.f : 1.f;
}

void pollDriver() {
    const LONG beat = g_cb->driverHeartbeat;
    const DWORD now = GetTickCount();
    if (beat != g_lastBeat) { g_lastBeat = beat; g_lastBeatTick = now; }
    const bool alive = g_cb->driverRunning && now - g_lastBeatTick < 1500;
    if (alive != g_driverAlive) {
        g_driverAlive = alive;
        refreshCurves(true);  // PEQ curves depend on the device rate
    }
    bool stale = false;
    if (!alive) {
        if (HANDLE m = OpenFileMappingW(FILE_MAP_READ, FALSE, L"Local\\EQRouter.Control.v1")) { stale = true; CloseHandle(m); }
    }
    g_staleDriver = stale;
}

LRESULT CALLBACK wndProc(HWND h, UINT msg, WPARAM wp, LPARAM lp) {
    if (msg == g_taskbarCreated) { addTrayIcon(); return 0; }
    switch (msg) {
    case WM_CREATE:
        g_wnd = h;
        updateScale();
        SetTimer(h, TIMER_STATUS, 500, nullptr);
        return 0;
    case WM_SHOWWINDOW:
        setMetersRunning(wp && !IsIconic(h));
        break;
    case WM_SIZE:
        if (wp == SIZE_MINIMIZED) setMetersRunning(false);
        else if (IsWindowVisible(h)) setMetersRunning(true);
        return 0;
    case WM_DPICHANGED: {
        updateScale();
        g_dirty = true;
        const RECT* r = reinterpret_cast<const RECT*>(lp);
        SetWindowPos(h, nullptr, r->left, r->top, r->right - r->left, r->bottom - r->top, SWP_NOZORDER);
        return 0;
    }
    case WM_GETMINMAXINFO: {
        auto* mm = reinterpret_cast<MINMAXINFO*>(lp);
        mm->ptMinTrackSize = {LONG(S(860)), LONG(S(300 + 200 * float(g_pairs - 1)))};
        return 0;
    }
    case WM_ERASEBKGND: return 1;
    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC hdc = BeginPaint(h, &ps);
        RECT rc;
        GetClientRect(h, &rc);
        paint(hdc, rc, ps.rcPaint);
        EndPaint(h, &ps);
        return 0;
    }
    case WM_TIMER:
        if (wp == TIMER_METERS) {
            for (int c = 0; c < 2 * g_pairs; ++c) {
                const float v = g_driverAlive ? g_cb->peak[c] : 0.f;
                g_cb->peak[c] = 0.f;
                const float decayed = g_meter[c] * 0.86f;  // ~ 20 dB/s fall at 30 fps
                g_meter[c] = std::max(v, decayed < 1e-5f ? 0.f : decayed);
                if (meterKey(g_meterRect[c], g_meter[c]) != g_meterShown[c]) invalidateMeter(c);
            }
        } else if (wp == TIMER_SAVE) {
            for (int p = 0; p < g_pairs; ++p) flushSave(p);  // the tail of a throttled drag
        } else if (wp == TIMER_STATUS) {
            pollDriver();
            refreshCurves();  // picks up changes made by hotkeys or another writer
            const uint64_t sig = statusSignature();
            if (sig != g_statusSig) {
                g_statusSig = sig;
                redraw();
            }
        }
        return 0;
    case WM_LBUTTONDOWN: onClick(GET_X_LPARAM(lp), GET_Y_LPARAM(lp)); return 0;
    case WM_MOUSEMOVE:
        if (g_dragPair >= 0) setWetFromX(g_dragPair, GET_X_LPARAM(lp), false);
        else if (g_bandDrag.pair >= 0) onBandDrag(GET_X_LPARAM(lp), GET_Y_LPARAM(lp));
        else onHover(GET_X_LPARAM(lp), GET_Y_LPARAM(lp));
        return 0;
    case WM_MOUSELEAVE:
        if (g_hoverPair >= 0 && g_bandDrag.pair < 0) { g_hoverPair = g_hoverBand = -1; redraw(); }
        return 0;
    case WM_CAPTURECHANGED:
        if (g_bandDrag.pair >= 0 && HWND(lp) != h) endBandDrag();
        return 0;
    case WM_RBUTTONUP: {
        const int x = GET_X_LPARAM(lp), y = GET_Y_LPARAM(lp);
        for (int p = 0; p < g_pairs; ++p)
            if (hit(g_rects[p].fplot, x, y) && g_curves[p].error.empty()) { showPlotMenu(p, x, y); break; }
        return 0;
    }
    case WM_CHAR:
        if (wp == 0x1A) undo(g_lastEditPair);  // Ctrl+Z
        return 0;
    case WM_KEYDOWN:
        if (wp == VK_DELETE && g_hoverPair >= 0 && g_hoverBand >= 0 && g_bandDrag.pair < 0) {
            const int p = g_hoverPair;
            const auto [layer, band] = markerBand(p, g_hoverBand);
            if (size_t(band) < bandsOf(p, layer).size() && editable(p, layer)) {
                pushUndo(p, layer);
                auto bands = bandsOf(p, layer);
                bands.erase(bands.begin() + band);
                g_hoverBand = -1;
                applyBands(p, layer, bands, true);
            }
        }
        return 0;
    case WM_LBUTTONUP:
        if (g_bandDrag.pair >= 0) endBandDrag();
        if (g_dragPair >= 0) {
            setWetFromX(g_dragPair, GET_X_LPARAM(lp), true);  // persist once, on release
            g_dragPair = -1;
            ReleaseCapture();
        }
        return 0;
    case WM_MOUSEWHEEL: {
        POINT pt{GET_X_LPARAM(lp), GET_Y_LPARAM(lp)};
        ScreenToClient(h, &pt);
        onWheel(pt.x, pt.y, GET_WHEEL_DELTA_WPARAM(wp));
        return 0;
    }
    case WM_TRAY:
        if (LOWORD(lp) == WM_LBUTTONUP || LOWORD(lp) == WM_LBUTTONDBLCLK) showWindow();
        else if (LOWORD(lp) == WM_RBUTTONUP || LOWORD(lp) == WM_CONTEXTMENU) showTrayMenu();
        return 0;
    case WM_HOTKEY: {
        const int id = int(wp);
        if (id >= HK_TOGGLE && id < HK_TOGGLE + kMaxPairs && id - HK_TOGGLE < g_pairs)
            editPair(id - HK_TOGGLE, [](PairSettings& s) { s.enabled = !s.enabled; });
        else if (id >= HK_CYCLE && id < HK_CYCLE + kMaxPairs && id - HK_CYCLE < g_pairs)
            stepProfile(id - HK_CYCLE, +1);
        else if (id == HK_ALL)
            toggleAll();
        return 0;
    }
    case WM_CLOSE: ShowWindow(h, SW_HIDE); return 0;  // stays in the tray
    case WM_DESTROY:
        Shell_NotifyIconW(NIM_DELETE, &g_nid);
        freeSurface(g_ui);
        freeSurface(g_comp);
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(h, msg, wp, lp);
}

}  // namespace

int WINAPI wWinMain(HINSTANCE inst, HINSTANCE, PWSTR cmdLine, int show) {
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
    HANDLE single = CreateMutexW(nullptr, TRUE, L"Local\\EQRouter.App");
    if (GetLastError() == ERROR_ALREADY_EXISTS) {  // already running: bring it up
        if (HWND other = FindWindowW(kClass, nullptr)) {
            ShowWindow(other, SW_SHOW);
            SetForegroundWindow(other);
        }
        return 0;
    }
    const bool startInTray = cmdLine && wcsstr(cmdLine, L"--tray");

    bool created = false;
    g_cb = openControlBlock(g_mapping, created);
    g_changed = openChangedEvent();
    if (!g_cb || !g_changed) {
        MessageBoxW(nullptr, L"Could not create the shared control block.", L"EQ Router", MB_ICONERROR);
        return 1;
    }
    if (created || g_cb->magic != kMagic) {
        std::memset((void*)g_cb, 0, sizeof(ControlBlock));
        g_cb->magic = kMagic;
    }
    PairSettings ps[kMaxPairs] = {};
    loadState(ps);  // the saved state is authoritative at startup
    publish(ps, false);
    g_pairs = std::clamp(int(GetPrivateProfileIntW(L"ui", L"pairs", 2, stateFile().c_str())), 1, 4);

    g_freqs = logGrid(kGridPoints, kFMin, kFMax);

    GdiplusStartupInput gsi;
    GdiplusStartup(&g_gdiplusToken, &gsi, nullptr);

    WNDCLASSEXW wc = {sizeof(wc)};
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = wndProc;
    wc.hInstance = inst;
    wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    wc.hIcon = LoadIconW(inst, MAKEINTRESOURCEW(1));
    wc.lpszClassName = kClass;
    RegisterClassExW(&wc);
    g_taskbarCreated = RegisterWindowMessageW(L"TaskbarCreated");

    const UINT dpi = GetDpiForSystem();
    const float sc = float(dpi) / 96.f;
    HWND h = CreateWindowExW(0, kClass, L"EQ Router", WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT,
                             int(1060 * sc), int((g_pairs == 1 ? 380 : 330 * g_pairs + 70) * sc), nullptr, nullptr,
                             inst, nullptr);
    darkTitle(h);  // Windows 10 20H1+ / 11

    addTrayIcon();
    scanProfiles();
    loadAllExtras();
    pollDriver();
    refreshCurves(true);
    for (int i = 0; i < 4; ++i) {
        RegisterHotKey(h, HK_TOGGLE + i, MOD_CONTROL | MOD_ALT | MOD_NOREPEAT, '1' + i);
        RegisterHotKey(h, HK_CYCLE + i, MOD_CONTROL | MOD_ALT | MOD_SHIFT | MOD_NOREPEAT, '1' + i);
    }
    RegisterHotKey(h, HK_ALL, MOD_CONTROL | MOD_ALT | MOD_NOREPEAT, '0');
    if (!startInTray) ShowWindow(h, show);

    MSG m;
    while (GetMessageW(&m, nullptr, 0, 0) > 0) {
        TranslateMessage(&m);
        DispatchMessageW(&m);
    }
    GdiplusShutdown(g_gdiplusToken);
    UnmapViewOfFile(g_cb);
    CloseHandle(g_mapping);
    CloseHandle(g_changed);
    CloseHandle(single);
    return 0;
}
