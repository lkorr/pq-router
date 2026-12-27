// Shared state between the tray app (writer) and the ASIO driver (reader), plus the
// on-disk state file. Windows only.
//
// The app writes pair settings under a seqlock (seq odd while writing) and signals
// an event. The driver copies the settings out, retrying if seq changed mid-copy,
// and writes back status fields the app shows in its menu.
#pragma once
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <shlobj.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cwchar>
#include <string>

#include "../dsp/biquad.hpp"

namespace eqr {

constexpr wchar_t kMappingName[] = L"Local\\EQRouter.Control.v2";
constexpr wchar_t kEventName[] = L"Local\\EQRouter.Changed.v2";
constexpr uint32_t kMagic = 0x51455232;  // "EQR2"
constexpr int kMaxPairs = 8;
constexpr int kPathLen = 260;

struct PairSettings {
    int32_t enabled;
    float wet;                  // dry/wet while enabled, 0..1
    wchar_t profile[kPathLen];  // full path to .wav (FIR) or .txt (PEQ); empty = none
};

struct PairStatus {
    wchar_t loaded[kPathLen];   // what the driver actually has loaded
    wchar_t error[256];         // last load error for this pair, empty if fine
};

struct ControlBlock {
    uint32_t magic;
    volatile LONG seq;          // seqlock: odd while the app is writing settings
    PairSettings pairs[kMaxPairs];
    // ---- written by the driver ----
    volatile LONG driverHeartbeat;  // incremented by the driver's control thread
    volatile LONG driverRunning;
    double sampleRate;
    int32_t bufferSize;
    int32_t numOutputs;
    int32_t blockSize;
    wchar_t targetDriver[128];
    wchar_t driverError[256];
    PairStatus status[kMaxPairs];
    // Output peak per channel since the app last cleared it (written by the audio thread).
    volatile float peak[2 * kMaxPairs];
};

// Opens (or creates) the shared block. Returns nullptr on failure.
inline ControlBlock* openControlBlock(HANDLE& mapping, bool& created) {
    mapping = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(ControlBlock), kMappingName);
    if (!mapping) return nullptr;
    created = GetLastError() != ERROR_ALREADY_EXISTS;
    auto* cb = static_cast<ControlBlock*>(MapViewOfFile(mapping, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(ControlBlock)));
    if (!cb) { CloseHandle(mapping); mapping = nullptr; return nullptr; }
    return cb;
}

inline HANDLE openChangedEvent() {
    return CreateEventW(nullptr, FALSE, FALSE, kEventName);  // auto-reset, opens if it exists
}

// Seqlock read of all pair settings. Safe against a concurrent writer.
inline void readSettings(const ControlBlock* cb, PairSettings out[kMaxPairs], LONG& seqOut) {
    for (;;) {
        const LONG s1 = cb->seq;
        if (s1 & 1) { YieldProcessor(); continue; }
        MemoryBarrier();
        std::memcpy(out, (const void*)cb->pairs, sizeof(PairSettings) * kMaxPairs);
        MemoryBarrier();
        if (cb->seq == s1) { seqOut = s1; return; }
    }
}

// Writer side (app). Only one writer process at a time (the app is single-instance).
inline void beginWrite(ControlBlock* cb) { InterlockedIncrement(&cb->seq); MemoryBarrier(); }
inline void endWrite(ControlBlock* cb) { MemoryBarrier(); InterlockedIncrement(&cb->seq); }

// ---------------------------------------------------------------- state file
inline std::wstring appDataDir() {
    wchar_t* p = nullptr;
    std::wstring dir;
    if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_RoamingAppData, 0, nullptr, &p))) dir = p;
    CoTaskMemFree(p);
    dir += L"\\EQRouter";
    CreateDirectoryW(dir.c_str(), nullptr);
    return dir;
}
inline std::wstring stateFile() { return appDataDir() + L"\\state.ini"; }
inline std::wstring profilesDir() {
    std::wstring d = appDataDir() + L"\\profiles";
    CreateDirectoryW(d.c_str(), nullptr);
    return d;
}

// Extra filters a pair applies on top of its profile: parametric EQ text the app writes to
// %APPDATA%\EQRouter\extras\pair<N>.txt. A "# Bypassed" header line turns them off without
// losing them. The Preamp line is only informational: the driver works out the gain itself
// from the loaded profile (extrasGain), so it stays right when the profile changes.
constexpr char kExtrasBypassed[] = "# Bypassed";

inline std::wstring extrasPath(int pair) {
    const std::wstring d = appDataDir() + L"\\extras";
    CreateDirectoryW(d.c_str(), nullptr);
    return d + L"\\pair" + std::to_wstring(pair) + L".txt";
}

// False if there is no file or it doesn't parse (err set); spec.preampDb is always 0.
inline bool loadExtras(const std::wstring& path, PeqSpec& spec, bool& bypassed, std::string& err) {
    spec = {};
    bypassed = false;
    std::ifstream f(std::filesystem::path(path), std::ios::binary);
    if (!f) return false;
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string text = ss.str();
    bypassed = text.find(kExtrasBypassed) != std::string::npos;
    if (!parsePeqText(text, spec, err)) return false;
    spec.preampDb = 0;
    return true;
}

inline void saveState(const PairSettings pairs[kMaxPairs]) {
    const std::wstring f = stateFile();
    for (int i = 0; i < kMaxPairs; ++i) {
        wchar_t sec[16];
        swprintf(sec, 16, L"pair%d", i);
        WritePrivateProfileStringW(sec, L"enabled", pairs[i].enabled ? L"1" : L"0", f.c_str());
        wchar_t wet[32];
        swprintf(wet, 32, L"%.3f", pairs[i].wet);
        WritePrivateProfileStringW(sec, L"wet", wet, f.c_str());
        WritePrivateProfileStringW(sec, L"profile", pairs[i].profile, f.c_str());
    }
}

inline void loadState(PairSettings pairs[kMaxPairs]) {
    const std::wstring f = stateFile();
    for (int i = 0; i < kMaxPairs; ++i) {
        wchar_t sec[16];
        swprintf(sec, 16, L"pair%d", i);
        pairs[i].enabled = GetPrivateProfileIntW(sec, L"enabled", 0, f.c_str());
        wchar_t wet[32];
        GetPrivateProfileStringW(sec, L"wet", L"1", wet, 32, f.c_str());
        pairs[i].wet = std::clamp(float(_wtof(wet)), 0.f, 1.f);
        GetPrivateProfileStringW(sec, L"profile", L"", pairs[i].profile, kPathLen, f.c_str());
    }
}

inline void savePairLabel(int i, const std::wstring& label) {
    wchar_t sec[16];
    swprintf(sec, 16, L"pair%d", i);
    WritePrivateProfileStringW(sec, L"label", label.c_str(), stateFile().c_str());
}

inline std::wstring pairLabel(int i) {
    wchar_t sec[16], buf[64], def[64];
    swprintf(sec, 16, L"pair%d", i);
    swprintf(def, 64, L"Outputs %d-%d", 2 * i + 1, 2 * i + 2);
    GetPrivateProfileStringW(sec, L"label", def, buf, 64, stateFile().c_str());
    return buf;
}

inline std::string narrow(const std::wstring& w) {
    if (w.empty()) return {};
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), int(w.size()), nullptr, 0, nullptr, nullptr);
    std::string s(size_t(n), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), int(w.size()), s.data(), n, nullptr, nullptr);
    return s;
}
inline std::wstring widen(const std::string& s) {
    if (s.empty()) return {};
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), int(s.size()), nullptr, 0);
    std::wstring w(size_t(n), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), int(s.size()), w.data(), n);
    return w;
}

}  // namespace eqr
