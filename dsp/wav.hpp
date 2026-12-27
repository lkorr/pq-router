// Minimal WAV reader: PCM 16/24/32-bit, IEEE float 32/64, WAVE_FORMAT_EXTENSIBLE.
#pragma once
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace eqr {

struct WavData {
    uint32_t sampleRate = 0;
    std::vector<std::vector<float>> channels;  // deinterleaved
};

inline bool readWav(const std::filesystem::path& path, WavData& out, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { err = "cannot open " + path.filename().string(); return false; }
    std::vector<char> buf((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    auto u16 = [&](size_t o) { uint16_t v; std::memcpy(&v, &buf[o], 2); return v; };
    auto u32 = [&](size_t o) { uint32_t v; std::memcpy(&v, &buf[o], 4); return v; };
    if (buf.size() < 12 || std::memcmp(buf.data(), "RIFF", 4) || std::memcmp(&buf[8], "WAVE", 4)) {
        err = path.filename().string() + ": not a RIFF/WAVE file"; return false;
    }
    uint16_t fmt = 0, nch = 0, bits = 0;
    uint32_t sr = 0;
    size_t dataOff = 0, dataLen = 0;
    for (size_t o = 12; o + 8 <= buf.size();) {
        const uint32_t len = u32(o + 4);
        if (!std::memcmp(&buf[o], "fmt ", 4) && len >= 16 && o + 8 + 16 <= buf.size()) {
            fmt = u16(o + 8); nch = u16(o + 10); sr = u32(o + 12); bits = u16(o + 22);
            if (fmt == 0xFFFE && len >= 40) fmt = u16(o + 8 + 24);  // extensible: sub-format GUID
        } else if (!std::memcmp(&buf[o], "data", 4)) {
            dataOff = o + 8;
            dataLen = std::min<size_t>(len, buf.size() - dataOff);
        }
        o += 8 + len + (len & 1);
    }
    if (!dataOff || !nch || !sr) { err = path.filename().string() + ": missing fmt or data chunk"; return false; }
    const size_t bps = bits / 8;
    if (!(fmt == 1 && (bits == 16 || bits == 24 || bits == 32)) && !(fmt == 3 && (bits == 32 || bits == 64))) {
        err = path.filename().string() + ": unsupported sample format"; return false;
    }
    const size_t frames = dataLen / (bps * nch);
    out.sampleRate = sr;
    out.channels.assign(nch, std::vector<float>(frames));
    const char* p = &buf[dataOff];
    for (size_t i = 0; i < frames; ++i) {
        for (size_t c = 0; c < nch; ++c, p += bps) {
            float v;
            if (fmt == 3 && bits == 32) { std::memcpy(&v, p, 4); }
            else if (fmt == 3) { double d; std::memcpy(&d, p, 8); v = float(d); }
            else if (bits == 16) { int16_t s; std::memcpy(&s, p, 2); v = s / 32768.f; }
            else if (bits == 24) {
                int32_t s = (uint8_t(p[0]) << 8) | (uint8_t(p[1]) << 16) | (uint32_t(uint8_t(p[2])) << 24);
                v = float(s / 2147483648.0);
            } else { int32_t s; std::memcpy(&s, p, 4); v = float(s / 2147483648.0); }
            out.channels[c][i] = v;
        }
    }
    return true;
}

}  // namespace eqr
