// Biquad cascade (RBJ cookbook), double-precision state, and a parser for
// REW / AutoEQ / Equalizer APO style parametric EQ text:
//
//   Preamp: -6.4 dB
//   Filter 1: ON PK Fc 105 Hz Gain -3.5 dB Q 0.70
//   Filter 2: ON LSC Fc 105 Hz Gain 5.5 dB Q 0.71
//   Filter 3: ON HS Fc 10000 Hz Gain -2.0 dB
//
// Supported types: PK/PEQ, LS/LSC/LSQ, HS/HSC/HSQ, LP/LPQ, HP/HPQ, NO (notch).
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <complex>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace eqr {

struct BiquadCoefs { double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0; };

enum class FilterType { Peak, LowShelf, HighShelf, LowPass, HighPass, Notch };

struct PeqBand { FilterType type; double fc, gainDb, q; };

struct PeqSpec {
    double preampDb = 0;
    std::vector<PeqBand> bands;
};

inline BiquadCoefs designBiquad(const PeqBand& b, double sr) {
    const double A = std::pow(10.0, b.gainDb / 40.0);
    const double w0 = 2.0 * M_PI * b.fc / sr;
    const double cw = std::cos(w0), sw = std::sin(w0);
    const double q = b.q > 0 ? b.q : 0.7071067811865476;
    const double alpha = sw / (2.0 * q);
    double b0, b1, b2, a0, a1, a2;
    switch (b.type) {
    case FilterType::Peak:
        b0 = 1 + alpha * A; b1 = -2 * cw; b2 = 1 - alpha * A;
        a0 = 1 + alpha / A; a1 = -2 * cw; a2 = 1 - alpha / A; break;
    case FilterType::LowShelf: {
        const double s = 2 * std::sqrt(A) * alpha;
        b0 = A * ((A + 1) - (A - 1) * cw + s); b1 = 2 * A * ((A - 1) - (A + 1) * cw);
        b2 = A * ((A + 1) - (A - 1) * cw - s);
        a0 = (A + 1) + (A - 1) * cw + s; a1 = -2 * ((A - 1) + (A + 1) * cw);
        a2 = (A + 1) + (A - 1) * cw - s; break; }
    case FilterType::HighShelf: {
        const double s = 2 * std::sqrt(A) * alpha;
        b0 = A * ((A + 1) + (A - 1) * cw + s); b1 = -2 * A * ((A - 1) + (A + 1) * cw);
        b2 = A * ((A + 1) + (A - 1) * cw - s);
        a0 = (A + 1) - (A - 1) * cw + s; a1 = 2 * ((A - 1) - (A + 1) * cw);
        a2 = (A + 1) - (A - 1) * cw - s; break; }
    case FilterType::LowPass:
        b0 = (1 - cw) / 2; b1 = 1 - cw; b2 = (1 - cw) / 2;
        a0 = 1 + alpha; a1 = -2 * cw; a2 = 1 - alpha; break;
    case FilterType::HighPass:
        b0 = (1 + cw) / 2; b1 = -(1 + cw); b2 = (1 + cw) / 2;
        a0 = 1 + alpha; a1 = -2 * cw; a2 = 1 - alpha; break;
    case FilterType::Notch: default:
        b0 = 1; b1 = -2 * cw; b2 = 1; a0 = 1 + alpha; a1 = -2 * cw; a2 = 1 - alpha; break;
    }
    return {b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0};
}

// Stereo cascade, transposed direct form II, double state.
class BiquadCascade {
public:
    BiquadCascade() = default;
    BiquadCascade(const PeqSpec& spec, double sr) {
        for (const auto& b : spec.bands) c_.push_back(designBiquad(b, sr));
        s_.assign(c_.size() * 4, 0.0);
        gain_ = std::pow(10.0, spec.preampDb / 20.0);
    }
    bool empty() const { return c_.empty() && gain_ == 1.0; }

    void process(float* L, float* R, size_t n) {
        const size_t m = c_.size();
        for (size_t i = 0; i < n; ++i) {
            double l = L[i] * gain_, r = R[i] * gain_;
            for (size_t k = 0; k < m; ++k) {
                const BiquadCoefs& c = c_[k];
                double* s = &s_[k * 4];
                const double yl = c.b0 * l + s[0];
                s[0] = c.b1 * l - c.a1 * yl + s[1];
                s[1] = c.b2 * l - c.a2 * yl;
                const double yr = c.b0 * r + s[2];
                s[2] = c.b1 * r - c.a1 * yr + s[3];
                s[3] = c.b2 * r - c.a2 * yr;
                l = yl; r = yr;
            }
            // flush denormals in double state
            L[i] = float(l); R[i] = float(r);
        }
        for (double& v : s_) if (std::fabs(v) < 1e-30) v = 0.0;
    }

    void reset() { std::fill(s_.begin(), s_.end(), 0.0); }

private:
    std::vector<BiquadCoefs> c_;
    std::vector<double> s_;
    double gain_ = 1.0;
};

// ---------------------------------------------------------------------------- loudness
inline std::complex<double> evalBiquad(const BiquadCoefs& q, double f, double sr) {
    const std::complex<double> z1 = std::polar(1.0, -2 * M_PI * f / sr), z2 = z1 * z1;
    return (q.b0 + q.b1 * z1 + q.b2 * z2) / (1.0 + q.a1 * z1 + q.a2 * z2);
}

// n log-spaced frequencies from lo to hi (the grid the app plots on and loudness is measured on).
inline std::vector<double> logGrid(size_t n, double lo = 20, double hi = 20000) {
    std::vector<double> f(n);
    for (size_t i = 0; i < n; ++i) f[i] = lo * std::pow(hi / lo, double(i) / double(n - 1));
    return f;
}

// Power gain of ITU-R BS.1770 K-weighting at f: +4 dB high shelf near 1.7 kHz and a
// 38 Hz high-pass (RBJ approximations of the standard's filters).
inline double kWeightPower(double f, double sr) {
    const BiquadCoefs shelf = designBiquad({FilterType::HighShelf, 1681.97, 4.0, 0.7071752}, sr);
    const BiquadCoefs hp = designBiquad({FilterType::HighPass, 38.13, 0, 0.5003270}, sr);
    return std::norm(evalBiquad(shelf, f, sr) * evalBiquad(hp, f, sr));
}

// Loudness change (linear amplitude) of a stereo correction for pink noise, K-weighted:
// what a LUFS meter would show. freqs must be log-spaced (equal weight per octave = pink).
// powL/powR are |H|^2 at freqs.
inline double loudnessGain(const std::vector<double>& freqs, const std::vector<double>& powL,
                           const std::vector<double>& powR, double sr) {
    double num = 0, den = 0;
    for (size_t i = 0; i < freqs.size(); ++i) {
        if (freqs[i] >= sr / 2) break;
        const double k = kWeightPower(freqs[i], sr);
        num += k * 0.5 * (powL[i] + powR[i]);
        den += k;
    }
    return den > 0 ? std::sqrt(num / den) : 1.0;
}

// Gain (<= 1) for extra bands layered on a correction whose response at freqs is baseL/baseR
// (empty = flat), so the combination never boosts above unity. Only cuts where the sum would
// boost; extras that stay under the correction's own peak get no reduction. H receives the
// bands' response at freqs, gain not included.
inline double extrasGain(const std::vector<double>& freqs, const std::vector<std::complex<double>>& baseL,
                         const std::vector<std::complex<double>>& baseR, const std::vector<PeqBand>& bands,
                         double sr, std::vector<std::complex<double>>& H) {
    std::vector<BiquadCoefs> bq;
    for (const auto& b : bands) bq.push_back(designBiquad(b, sr));
    H.assign(freqs.size(), 1.0);
    double peak = 1;
    for (size_t i = 0; i < freqs.size(); ++i) {
        for (const auto& q : bq) H[i] *= evalBiquad(q, freqs[i], sr);
        if (freqs[i] >= sr / 2) continue;
        const double l = baseL.empty() ? 1.0 : std::abs(baseL[i]), r = baseR.empty() ? 1.0 : std::abs(baseR[i]);
        peak = std::max(peak, std::abs(H[i]) * std::max(l, r));
    }
    return 1 / peak;
}

// ---------------------------------------------------------------------------- parser
inline std::string upper(std::string s) { for (char& c : s) c = char(std::toupper((unsigned char)c)); return s; }

inline bool parseTypeToken(const std::string& t, FilterType& out) {
    const std::string u = upper(t);
    if (u == "PK" || u == "PEQ") out = FilterType::Peak;
    else if (u == "LS" || u == "LSC" || u == "LSQ") out = FilterType::LowShelf;
    else if (u == "HS" || u == "HSC" || u == "HSQ") out = FilterType::HighShelf;
    else if (u == "LP" || u == "LPQ") out = FilterType::LowPass;
    else if (u == "HP" || u == "HPQ") out = FilterType::HighPass;
    else if (u == "NO") out = FilterType::Notch;
    else return false;
    return true;
}

// Returns false and sets err on malformed input. Unknown non-filter lines are ignored.
inline bool parsePeqText(const std::string& text, PeqSpec& out, std::string& err) {
    out = {};
    std::istringstream in(text);
    std::string line;
    int lineNo = 0;
    while (std::getline(in, line)) {
        ++lineNo;
        if (auto h = line.find('#'); h != std::string::npos) line.resize(h);
        std::istringstream ls(line);
        std::vector<std::string> tok;
        for (std::string t; ls >> t;) tok.push_back(t);
        if (tok.empty()) continue;
        const std::string head = upper(tok[0]);
        if (head == "PREAMP:") {
            if (tok.size() < 2) { err = "line " + std::to_string(lineNo) + ": Preamp without value"; return false; }
            out.preampDb = std::stod(tok[1]);
            continue;
        }
        if (head != "FILTER" && head.rfind("FILTER", 0) != 0) continue;
        // Find ON/OFF then the type token.
        size_t i = 1;
        while (i < tok.size() && upper(tok[i]) != "ON" && upper(tok[i]) != "OFF") ++i;
        if (i >= tok.size()) continue;
        if (upper(tok[i]) == "OFF") continue;
        if (++i >= tok.size()) continue;
        PeqBand b{FilterType::Peak, 0, 0, 0.7071067811865476};
        if (!parseTypeToken(tok[i], b.type)) {
            err = "line " + std::to_string(lineNo) + ": unsupported filter type '" + tok[i] + "'";
            return false;
        }
        bool haveFc = false;
        for (size_t k = i + 1; k + 1 < tok.size(); ++k) {
            const std::string key = upper(tok[k]);
            try {
                if (key == "FC") { b.fc = std::stod(tok[k + 1]); haveFc = true; }
                else if (key == "GAIN") b.gainDb = std::stod(tok[k + 1]);
                else if (key == "Q") b.q = std::stod(tok[k + 1]);
            } catch (...) {
                err = "line " + std::to_string(lineNo) + ": bad number after " + tok[k];
                return false;
            }
        }
        if (!haveFc || b.fc <= 0) { err = "line " + std::to_string(lineNo) + ": missing Fc"; return false; }
        out.bands.push_back(b);
    }
    return true;
}

inline const char* typeToken(FilterType t) {
    switch (t) {
    case FilterType::Peak: return "PK";
    case FilterType::LowShelf: return "LSC";
    case FilterType::HighShelf: return "HSC";
    case FilterType::LowPass: return "LP";
    case FilterType::HighPass: return "HP";
    default: return "NO";
    }
}

// The same format parsePeqText reads (Equalizer APO / AutoEQ style). header: comment
// lines, written as "# ...".
inline std::string formatPeqText(const PeqSpec& spec, const std::vector<std::string>& header = {}) {
    std::string out;
    char line[160];
    for (const auto& h : header) out += "# " + h + "\n";
    std::snprintf(line, sizeof line, "Preamp: %.1f dB\n", spec.preampDb);
    out += line;
    for (size_t i = 0; i < spec.bands.size(); ++i) {
        const PeqBand& b = spec.bands[i];
        std::snprintf(line, sizeof line, "Filter %zu: ON %s Fc %.0f Hz Gain %.1f dB Q %.2f\n", i + 1,
                      typeToken(b.type), b.fc, b.gainDb, b.q);
        out += line;
    }
    return out;
}

inline bool loadPeqFile(const std::filesystem::path& path, PeqSpec& out, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { err = "cannot open " + path.filename().string(); return false; }
    std::stringstream ss; ss << f.rdbuf();
    return parsePeqText(ss.str(), out, err);
}

}  // namespace eqr
