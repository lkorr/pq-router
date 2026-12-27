// EQ Router: a pass-through ASIO driver that wraps a real ASIO driver (default:
// "Focusrite USB ASIO") and applies a correction per stereo output pair.
//
// The host (Voicemeeter) loads "EQ Router" like any ASIO driver. We load the real
// driver inside the same process, hand the host the real driver's own buffers,
// and filter the output buffers in place after the host has filled them. One
// clock, no resampling, no extra buffering: the only added latency is whatever
// the loaded filters have themselves.
//
// Build: CMakeLists.txt (needs the Steinberg ASIO SDK). Register (admin):
//   regsvr32 eqrouter_asio.dll
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <objbase.h>
#include <olectl.h>

#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "asiosys.h"
#include "asio.h"
#include "iasiodrv.h"

#include "../common/control.hpp"
#include "../dsp/engine.hpp"
#include "../dsp/sampleconv.hpp"

// {6F1C2A9E-4B7D-4E1A-9C52-3D8E0B7A41F5}
static const CLSID CLSID_EQRouter = {0x6f1c2a9e, 0x4b7d, 0x4e1a, {0x9c, 0x52, 0x3d, 0x8e, 0x0b, 0x7a, 0x41, 0xf5}};
static const wchar_t kDriverName[] = L"EQ Router";
static const char kDriverNameA[] = "EQ Router";
static const wchar_t kDefaultTarget[] = L"Focusrite USB ASIO";

static HINSTANCE g_module = nullptr;
static std::atomic<long> g_objects{0}, g_locks{0};

namespace {

void log(const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    OutputDebugStringA("[EQRouter] ");
    OutputDebugStringA(buf);
    OutputDebugStringA("\n");
}

std::wstring targetDriverName() {
    wchar_t buf[128] = {};
    DWORD sz = sizeof(buf);
    if (RegGetValueW(HKEY_CURRENT_USER, L"Software\\EQRouter", L"TargetDriver", RRF_RT_REG_SZ, nullptr, buf, &sz) ==
            ERROR_SUCCESS && buf[0])
        return buf;
    return kDefaultTarget;
}

bool lookupAsioClsid(const std::wstring& name, CLSID& out) {
    const std::wstring key = L"SOFTWARE\\ASIO\\" + name;
    wchar_t buf[64] = {};
    DWORD sz = sizeof(buf);
    if (RegGetValueW(HKEY_LOCAL_MACHINE, key.c_str(), L"CLSID", RRF_RT_REG_SZ, nullptr, buf, &sz) != ERROR_SUCCESS)
        return false;
    return SUCCEEDED(CLSIDFromString(buf, &out));
}

// Last-write time of a file, 0 if it can't be read. A profile rewritten in place (the app's
// parametric editor, or a text editor) is reloaded when this changes.
uint64_t fileTime(const std::wstring& path) {
    WIN32_FILE_ATTRIBUTE_DATA d;
    if (path.empty() || !GetFileAttributesExW(path.c_str(), GetFileExInfoStandard, &d)) return 0;
    return (uint64_t(d.ftLastWriteTime.dwHighDateTime) << 32) | d.ftLastWriteTime.dwLowDateTime;
}

eqr::SampleFmt mapType(ASIOSampleType t) {
    switch (t) {
    case ASIOSTInt16LSB: return eqr::SampleFmt::Int16;
    case ASIOSTInt24LSB: return eqr::SampleFmt::Int24;
    case ASIOSTInt32LSB: return eqr::SampleFmt::Int32;
    case ASIOSTFloat32LSB: return eqr::SampleFmt::Float32;
    case ASIOSTFloat64LSB: return eqr::SampleFmt::Float64;
    default: return eqr::SampleFmt::Unsupported;  // MSB and 32LSB16/18/20 variants: left untouched
    }
}

}  // namespace

// =============================================================================== driver
class EqRouterDriver : public IASIO {
public:
    EqRouterDriver() { ++g_objects; }
    virtual ~EqRouterDriver() {
        stopControl();
        if (real_) { real_->disposeBuffers(); real_->Release(); }
        if (cb_) { cb_->driverRunning = 0; UnmapViewOfFile(cb_); }
        if (mapping_) CloseHandle(mapping_);
        if (changed_) CloseHandle(changed_);
        if (s_instance == this) s_instance = nullptr;
        --g_objects;
    }

    // ---- IUnknown
    HRESULT STDMETHODCALLTYPE QueryInterface(REFIID riid, void** ppv) override {
        if (riid == IID_IUnknown || riid == CLSID_EQRouter) { *ppv = this; AddRef(); return S_OK; }
        *ppv = nullptr;
        return E_NOINTERFACE;
    }
    ULONG STDMETHODCALLTYPE AddRef() override { return ULONG(++refs_); }
    ULONG STDMETHODCALLTYPE Release() override {
        const long r = --refs_;
        if (r == 0) delete this;
        return ULONG(r);
    }

    // ---- IASIO
    ASIOBool init(void* sysHandle) override {
        s_instance = this;
        sysHandle_ = sysHandle;
        target_ = targetDriverName();
        bool created = false;
        cb_ = eqr::openControlBlock(mapping_, created);
        changed_ = eqr::openChangedEvent();
        if (cb_) {
            if (created || cb_->magic != eqr::kMagic) {
                std::memset((void*)cb_, 0, sizeof(eqr::ControlBlock));
                cb_->magic = eqr::kMagic;
                eqr::PairSettings ps[eqr::kMaxPairs] = {};
                eqr::loadState(ps);  // app not running: start from the saved state
                eqr::beginWrite(cb_);
                std::memcpy((void*)cb_->pairs, ps, sizeof ps);
                eqr::endWrite(cb_);
            }
            wcsncpy_s(cb_->targetDriver, target_.c_str(), _TRUNCATE);
        }
        if (target_ == kDriverName) return fail("EQ Router cannot wrap itself; set TargetDriver to a real driver");
        CLSID clsid;
        if (!lookupAsioClsid(target_, clsid)) return fail("target ASIO driver not found in registry: " + eqr::narrow(target_));
        if (FAILED(CoCreateInstance(clsid, nullptr, CLSCTX_INPROC_SERVER, clsid, reinterpret_cast<void**>(&real_))) || !real_)
            return fail("could not load target ASIO driver: " + eqr::narrow(target_));
        if (!real_->init(sysHandle)) {
            char msg[128] = {};
            real_->getErrorMessage(msg);
            return fail(std::string("target driver init failed: ") + msg);
        }
        setError("");
        log("wrapping %s", eqr::narrow(target_).c_str());
        return ASIOTrue;
    }

    void getDriverName(char* name) override { std::strcpy(name, kDriverNameA); }
    ASIOInt32 getDriverVersion() override { return 1; }
    void getErrorMessage(char* s) override {
        std::strncpy(s, error_.c_str(), 123);
        s[123] = 0;
    }

    ASIOError start() override { return real_ ? real_->start() : ASE_NotPresent; }
    ASIOError stop() override { return real_ ? real_->stop() : ASE_NotPresent; }
    ASIOError getChannels(ASIOInt32* in, ASIOInt32* out) override { return real_ ? real_->getChannels(in, out) : ASE_NotPresent; }
    ASIOError getLatencies(ASIOInt32* in, ASIOInt32* out) override { return real_ ? real_->getLatencies(in, out) : ASE_NotPresent; }
    ASIOError getBufferSize(ASIOInt32* mn, ASIOInt32* mx, ASIOInt32* pref, ASIOInt32* gran) override {
        return real_ ? real_->getBufferSize(mn, mx, pref, gran) : ASE_NotPresent;
    }
    ASIOError canSampleRate(ASIOSampleRate sr) override { return real_ ? real_->canSampleRate(sr) : ASE_NotPresent; }
    ASIOError getSampleRate(ASIOSampleRate* sr) override { return real_ ? real_->getSampleRate(sr) : ASE_NotPresent; }
    ASIOError setSampleRate(ASIOSampleRate sr) override {
        if (!real_) return ASE_NotPresent;
        const ASIOError e = real_->setSampleRate(sr);
        if (e == ASE_OK) rebuildRequested_ = true;
        return e;
    }
    ASIOError getClockSources(ASIOClockSource* c, ASIOInt32* n) override { return real_ ? real_->getClockSources(c, n) : ASE_NotPresent; }
    ASIOError setClockSource(ASIOInt32 r) override { return real_ ? real_->setClockSource(r) : ASE_NotPresent; }
    ASIOError getSamplePosition(ASIOSamples* p, ASIOTimeStamp* t) override {
        return real_ ? real_->getSamplePosition(p, t) : ASE_NotPresent;
    }
    ASIOError getChannelInfo(ASIOChannelInfo* info) override { return real_ ? real_->getChannelInfo(info) : ASE_NotPresent; }
    ASIOError controlPanel() override { return real_ ? real_->controlPanel() : ASE_NotPresent; }
    ASIOError future(ASIOInt32 sel, void* opt) override { return real_ ? real_->future(sel, opt) : ASE_NotPresent; }

    ASIOError createBuffers(ASIOBufferInfo* infos, ASIOInt32 numChannels, ASIOInt32 bufferSize, ASIOCallbacks* callbacks) override {
        if (!real_) return ASE_NotPresent;
        stopControl();  // the control thread must not see the engine being replaced
        client_ = callbacks;
        // Generic lambdas convert to the SDK's exact callback signatures (long or ASIOInt32).
        ourCallbacks_.bufferSwitch = [](auto index, auto direct) {
            if (s_instance) s_instance->onBufferSwitch(long(index), ASIOBool(direct));
        };
        ourCallbacks_.sampleRateDidChange = [](ASIOSampleRate sr) { s_sampleRateDidChange(sr); };
        ourCallbacks_.asioMessage = [](auto selector, auto value, void* message, double* opt) {
            return decltype(selector)(s_asioMessage(long(selector), long(value), message, opt));
        };
        ourCallbacks_.bufferSwitchTimeInfo = [](ASIOTime* t, auto index, auto direct) {
            return s_instance ? s_instance->onBufferSwitchTimeInfo(t, long(index), ASIOBool(direct)) : t;
        };
        const ASIOError e = real_->createBuffers(infos, numChannels, bufferSize, &ourCallbacks_);
        if (e != ASE_OK) return e;

        // Map created output channels to stereo pairs.
        ASIOInt32 nIn = 0, nOut = 0;
        real_->getChannels(&nIn, &nOut);
        const int pairs = std::min<int>(eqr::kMaxPairs, int(nOut / 2));
        outs_.assign(size_t(pairs) * 2, OutChan{});
        for (ASIOInt32 i = 0; i < numChannels; ++i) {
            if (infos[i].isInput || infos[i].channelNum >= pairs * 2) continue;
            ASIOChannelInfo ci = {};
            ci.channel = infos[i].channelNum;
            ci.isInput = ASIOFalse;
            if (real_->getChannelInfo(&ci) != ASE_OK) continue;
            OutChan& oc = outs_[size_t(infos[i].channelNum)];
            oc.fmt = mapType(ci.type);
            oc.present = oc.fmt != eqr::SampleFmt::Unsupported;
            oc.buf[0] = infos[i].buffers[0];
            oc.buf[1] = infos[i].buffers[1];
            if (!oc.present) log("output %ld has unsupported sample type %ld; left untouched", ci.channel, ci.type);
        }
        bufferSize_ = bufferSize;
        scratch_.assign(outs_.size(), std::vector<float>(size_t(bufferSize), 0.f));
        scratchPtrs_.resize(outs_.size());
        for (size_t c = 0; c < outs_.size(); ++c) scratchPtrs_[c] = scratch_[c].data();

        ASIOSampleRate sr = 44100;
        real_->getSampleRate(&sr);
        sampleRate_ = sr;
        engine_ = std::make_unique<eqr::Engine>(size_t(pairs), size_t(bufferSize), sr);
        block_ = eqr::chooseBlock(size_t(bufferSize));
        if (cb_) {
            cb_->sampleRate = sr;
            cb_->bufferSize = int32_t(bufferSize);
            cb_->numOutputs = int32_t(nOut);
            cb_->blockSize = int32_t(block_);
            cb_->driverRunning = 1;
        }
        loaded_.assign(size_t(pairs), std::wstring());
        loadedTime_.assign(size_t(pairs), 0);
        extrasTime_.assign(size_t(pairs), 0);
        baseL_.assign(size_t(pairs), {});
        baseR_.assign(size_t(pairs), {});
        extrasPaths_.clear();
        for (int p = 0; p < pairs; ++p) extrasPaths_.push_back(eqr::extrasPath(p));
        loadedSr_ = sr;
        startControl();
        log("buffers created: %ld frames, %.0f Hz, %d pairs, block %zu", bufferSize, sr, pairs, block_);
        return ASE_OK;
    }

    ASIOError disposeBuffers() override {
        stopControl();
        const ASIOError e = real_ ? real_->disposeBuffers() : ASE_NotPresent;
        engine_.reset();
        outs_.clear();
        client_ = nullptr;
        if (cb_) cb_->driverRunning = 0;
        return e;
    }

    ASIOError outputReady() override {
        // The host may signal "outputs ready" before returning from bufferSwitch; the
        // hardware may start reading right after, so filter first.
        if (inCallback_ && !processedThisCycle_) {
            processOutputs(currentIndex_);
            processedThisCycle_ = true;
        }
        return real_ ? real_->outputReady() : ASE_NotPresent;
    }

private:
    struct OutChan {
        bool present = false;
        eqr::SampleFmt fmt = eqr::SampleFmt::Unsupported;
        void* buf[2] = {nullptr, nullptr};
    };

    ASIOBool fail(const std::string& msg) {
        setError(msg);
        log("%s", msg.c_str());
        return ASIOFalse;
    }
    void setError(const std::string& msg) {
        error_ = msg;
        if (cb_) wcsncpy_s(cb_->driverError, eqr::widen(msg).c_str(), _TRUNCATE);
    }

    // ---- audio thread
    void processOutputs(long index) {
        eqr::Engine* eng = engine_.get();
        if (!eng) return;
        const long n = bufferSize_;
        for (size_t c = 0; c < outs_.size(); ++c) {
            const OutChan& oc = outs_[c];
            if (oc.present) eqr::toFloat(oc.buf[index], oc.fmt, scratchPtrs_[c], n);
            else std::fill(scratch_[c].begin(), scratch_[c].end(), 0.f);
        }
        eng->process(scratchPtrs_.data(), outs_.size(), size_t(n));
        if (cb_) {  // output meters for the app: max since it last read them
            const size_t nm = std::min(outs_.size(), size_t(2 * eqr::kMaxPairs));
            for (size_t c = 0; c < nm; ++c) {
                float pk = 0.f;
                const float* s = scratchPtrs_[c];
                for (long i = 0; i < n; ++i) pk = std::max(pk, std::fabs(s[i]));
                if (pk > cb_->peak[c]) cb_->peak[c] = pk;
            }
        }
        // Fully bypassed pairs are not written back: their output stays bit-identical to the host's.
        for (size_t c = 0; c < outs_.size(); ++c) {
            const OutChan& oc = outs_[c];
            if (oc.present && !eng->wasIdle(c / 2)) eqr::fromFloat(scratchPtrs_[c], oc.fmt, oc.buf[index], n);
        }
    }

    void onBufferSwitch(long index, ASIOBool direct) {
        currentIndex_ = index;
        processedThisCycle_ = false;
        inCallback_ = true;
        if (client_ && client_->bufferSwitch) client_->bufferSwitch(index, direct);
        if (!processedThisCycle_) processOutputs(index);
        inCallback_ = false;
    }
    ASIOTime* onBufferSwitchTimeInfo(ASIOTime* t, long index, ASIOBool direct) {
        currentIndex_ = index;
        processedThisCycle_ = false;
        inCallback_ = true;
        ASIOTime* r = t;
        if (client_ && client_->bufferSwitchTimeInfo) r = client_->bufferSwitchTimeInfo(t, index, direct);
        else if (client_ && client_->bufferSwitch) client_->bufferSwitch(index, direct);
        if (!processedThisCycle_) processOutputs(index);
        inCallback_ = false;
        return r;
    }

    static void s_sampleRateDidChange(ASIOSampleRate sr) {
        if (!s_instance) return;
        s_instance->rebuildRequested_ = true;
        if (s_instance->client_ && s_instance->client_->sampleRateDidChange) s_instance->client_->sampleRateDidChange(sr);
    }
    static long s_asioMessage(long selector, long value, void* message, double* opt) {
        if (!s_instance || !s_instance->client_ || !s_instance->client_->asioMessage) return 0;
        return long(s_instance->client_->asioMessage(selector, value, message, opt));
    }

    // ---- control thread: loads profiles, never touches the audio buffers
    void startControl() {
        stopControl();
        running_ = true;
        control_ = std::thread([this] { controlLoop(); });
    }
    void stopControl() {
        running_ = false;
        if (changed_) SetEvent(changed_);
        if (control_.joinable()) control_.join();
    }

    void controlLoop() {
        LONG lastSeq = -1;
        while (running_) {
            if (changed_) WaitForSingleObject(changed_, 250);
            else Sleep(250);
            if (!running_) break;
            if (!cb_ || !engine_) continue;
            InterlockedIncrement(&cb_->driverHeartbeat);

            bool rebuild = rebuildRequested_.exchange(false);
            if (rebuild) {
                ASIOSampleRate sr = sampleRate_;
                if (real_) real_->getSampleRate(&sr);
                // The engine's fades and the FIR rate check depend on the rate; the
                // host re-creates buffers after a rate change, which rebuilds the engine.
                if (sr != loadedSr_) { loadedSr_ = sr; cb_->sampleRate = sr; std::fill(loaded_.begin(), loaded_.end(), L""); }
            }

            eqr::PairSettings ps[eqr::kMaxPairs];
            LONG seq = 0;
            eqr::readSettings(cb_, ps, seq);
            const bool settingsChanged = seq != lastSeq;
            lastSeq = seq;

            if (settingsChanged) {
                // Any settings change retries pairs whose profile failed to load.
                for (size_t p = 0; p < loaded_.size(); ++p)
                    if (cb_->status[p].error[0]) loaded_[p].clear(), loaded_[p] += L'\x1';
            }
            for (size_t p = 0; p < loaded_.size(); ++p) {
                const std::wstring want = ps[p].profile;
                if (settingsChanged || rebuild) {
                    engine_->setEnabled(p, ps[p].enabled != 0);
                    engine_->setWet(p, ps[p].wet);
                }
                const uint64_t mtime = fileTime(want), xtime = fileTime(extrasPaths_[p]);
                const bool profileChanged = want != loaded_[p] || mtime != loadedTime_[p];
                if (!profileChanged && xtime == extrasTime_[p]) continue;
                if (profileChanged) {
                    loadedTime_[p] = mtime;
                    std::string err;
                    std::unique_ptr<eqr::Processor> proc;
                    if (!want.empty()) proc = eqr::Processor::fromFile(std::filesystem::path(want), block_, loadedSr_, err);
                    if (!want.empty() && !proc) {
                        wcsncpy_s(cb_->status[p].error, eqr::widen(err).c_str(), _TRUNCATE);
                        log("pair %zu: %s", p, err.c_str());
                    } else {
                        baseL_[p] = proc ? proc->responseL() : std::vector<std::complex<double>>{};
                        baseR_[p] = proc ? proc->responseR() : std::vector<std::complex<double>>{};
                        engine_->setProfile(p, std::move(proc));
                        wcsncpy_s(cb_->status[p].loaded, want.c_str(), _TRUNCATE);
                        cb_->status[p].error[0] = 0;
                    }
                    loaded_[p] = want;  // on failure: don't retry every tick; a settings change retries
                }
                // Extra filters: rebuilt with the profile too, as their gain depends on it.
                extrasTime_[p] = xtime;
                eqr::PeqSpec xs;
                bool bypassed = false;
                std::string xerr;
                std::unique_ptr<eqr::Processor> xp;
                if (eqr::loadExtras(extrasPaths_[p], xs, bypassed, xerr) && !bypassed && !xs.bands.empty())
                    xp = eqr::Processor::extras(baseL_[p], baseR_[p], xs.bands, block_, loadedSr_);
                else if (!xerr.empty())
                    log("pair %zu extra filters: %s", p, xerr.c_str());
                engine_->setExtras(p, std::move(xp));
            }
            engine_->collectGarbage();
        }
    }

    static inline EqRouterDriver* s_instance = nullptr;

    std::atomic<long> refs_{1};
    void* sysHandle_ = nullptr;
    IASIO* real_ = nullptr;
    ASIOCallbacks* client_ = nullptr;
    ASIOCallbacks ourCallbacks_ = {};
    std::wstring target_;
    std::string error_;

    std::vector<OutChan> outs_;
    std::vector<std::vector<float>> scratch_;
    std::vector<float*> scratchPtrs_;
    long bufferSize_ = 0;
    size_t block_ = 0;
    double sampleRate_ = 44100;
    std::unique_ptr<eqr::Engine> engine_;

    long currentIndex_ = 0;
    bool processedThisCycle_ = false;
    bool inCallback_ = false;

    eqr::ControlBlock* cb_ = nullptr;
    HANDLE mapping_ = nullptr, changed_ = nullptr;
    std::thread control_;
    std::atomic<bool> running_{false}, rebuildRequested_{false};
    std::vector<std::wstring> loaded_;
    std::vector<uint64_t> loadedTime_;
    double loadedSr_ = 0;
    // extra filters per pair (eqr::extrasPath) and the loaded profile's response they're gained against
    std::vector<std::wstring> extrasPaths_;
    std::vector<uint64_t> extrasTime_;
    std::vector<std::vector<std::complex<double>>> baseL_, baseR_;
};

// =============================================================================== COM plumbing
class ClassFactory : public IClassFactory {
public:
    HRESULT STDMETHODCALLTYPE QueryInterface(REFIID riid, void** ppv) override {
        if (riid == IID_IUnknown || riid == IID_IClassFactory) { *ppv = this; AddRef(); return S_OK; }
        *ppv = nullptr;
        return E_NOINTERFACE;
    }
    ULONG STDMETHODCALLTYPE AddRef() override { return 2; }
    ULONG STDMETHODCALLTYPE Release() override { return 1; }
    HRESULT STDMETHODCALLTYPE CreateInstance(IUnknown* outer, REFIID riid, void** ppv) override {
        if (outer) return CLASS_E_NOAGGREGATION;
        auto* d = new (std::nothrow) EqRouterDriver();
        if (!d) return E_OUTOFMEMORY;
        const HRESULT hr = d->QueryInterface(riid, ppv);
        d->Release();
        return hr;
    }
    HRESULT STDMETHODCALLTYPE LockServer(BOOL lock) override {
        lock ? ++g_locks : --g_locks;
        return S_OK;
    }
};
static ClassFactory g_factory;

extern "C" BOOL WINAPI DllMain(HINSTANCE h, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) { g_module = h; DisableThreadLibraryCalls(h); }
    return TRUE;
}

extern "C" HRESULT __stdcall DllGetClassObject(REFCLSID clsid, REFIID riid, void** ppv) {
    if (clsid != CLSID_EQRouter) return CLASS_E_CLASSNOTAVAILABLE;
    return g_factory.QueryInterface(riid, ppv);
}

extern "C" HRESULT __stdcall DllCanUnloadNow() { return (g_objects == 0 && g_locks == 0) ? S_OK : S_FALSE; }

static std::wstring clsidString() {
    wchar_t buf[64];
    StringFromGUID2(CLSID_EQRouter, buf, 64);
    return buf;
}

static bool setKey(HKEY root, const std::wstring& path, const wchar_t* name, const std::wstring& value) {
    HKEY k;
    if (RegCreateKeyExW(root, path.c_str(), 0, nullptr, 0, KEY_WRITE, nullptr, &k, nullptr) != ERROR_SUCCESS) return false;
    const LONG r = RegSetValueExW(k, name, 0, REG_SZ, reinterpret_cast<const BYTE*>(value.c_str()),
                                  DWORD((value.size() + 1) * sizeof(wchar_t)));
    RegCloseKey(k);
    return r == ERROR_SUCCESS;
}

extern "C" HRESULT __stdcall DllRegisterServer() {
    wchar_t path[MAX_PATH];
    GetModuleFileNameW(g_module, path, MAX_PATH);
    const std::wstring clsid = clsidString();
    const std::wstring base = L"SOFTWARE\\Classes\\CLSID\\" + clsid;
    bool ok = setKey(HKEY_LOCAL_MACHINE, base, nullptr, kDriverName) &&
              setKey(HKEY_LOCAL_MACHINE, base + L"\\InprocServer32", nullptr, path) &&
              setKey(HKEY_LOCAL_MACHINE, base + L"\\InprocServer32", L"ThreadingModel", L"Apartment") &&
              setKey(HKEY_LOCAL_MACHINE, std::wstring(L"SOFTWARE\\ASIO\\") + kDriverName, L"CLSID", clsid) &&
              setKey(HKEY_LOCAL_MACHINE, std::wstring(L"SOFTWARE\\ASIO\\") + kDriverName, L"Description", kDriverName);
    return ok ? S_OK : SELFREG_E_CLASS;
}

extern "C" HRESULT __stdcall DllUnregisterServer() {
    const std::wstring clsid = clsidString();
    RegDeleteTreeW(HKEY_LOCAL_MACHINE, (L"SOFTWARE\\Classes\\CLSID\\" + clsid).c_str());
    RegDeleteTreeW(HKEY_LOCAL_MACHINE, (std::wstring(L"SOFTWARE\\ASIO\\") + kDriverName).c_str());
    return S_OK;
}
