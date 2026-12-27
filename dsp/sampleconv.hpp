// Interleaving-free sample format conversion for ASIO buffers (little-endian formats).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace eqr {

enum class SampleFmt { Int16, Int24, Int32, Float32, Float64, Unsupported };

inline float i32ToF(int32_t v) { return float(double(v) * (1.0 / 2147483648.0)); }
inline int32_t fToI32(float f) {
    const double d = std::clamp(double(f), -1.0, 2147483647.0 / 2147483648.0) * 2147483648.0;
    return int32_t(std::lrint(d));
}

inline void toFloat(const void* src, SampleFmt t, float* dst, long n) {
    switch (t) {
    case SampleFmt::Int32: { auto s = static_cast<const int32_t*>(src); for (long i = 0; i < n; ++i) dst[i] = i32ToF(s[i]); break; }
    case SampleFmt::Float32: std::memcpy(dst, src, size_t(n) * 4); break;
    case SampleFmt::Float64: { auto s = static_cast<const double*>(src); for (long i = 0; i < n; ++i) dst[i] = float(s[i]); break; }
    case SampleFmt::Int16: { auto s = static_cast<const int16_t*>(src); for (long i = 0; i < n; ++i) dst[i] = s[i] / 32768.f; break; }
    case SampleFmt::Int24: {
        auto s = static_cast<const uint8_t*>(src);
        for (long i = 0; i < n; ++i, s += 3)
            dst[i] = i32ToF(int32_t((uint32_t(s[0]) << 8) | (uint32_t(s[1]) << 16) | (uint32_t(s[2]) << 24)));
        break;
    }
    default: std::fill(dst, dst + n, 0.f); break;
    }
}

inline void fromFloat(const float* src, SampleFmt t, void* dst, long n) {
    switch (t) {
    case SampleFmt::Int32: { auto d = static_cast<int32_t*>(dst); for (long i = 0; i < n; ++i) d[i] = fToI32(src[i]); break; }
    case SampleFmt::Float32: std::memcpy(dst, src, size_t(n) * 4); break;
    case SampleFmt::Float64: { auto d = static_cast<double*>(dst); for (long i = 0; i < n; ++i) d[i] = src[i]; break; }
    case SampleFmt::Int16: {
        auto d = static_cast<int16_t*>(dst);
        for (long i = 0; i < n; ++i) d[i] = int16_t(std::lrint(std::clamp(src[i], -1.f, 32767.f / 32768.f) * 32768.f));
        break;
    }
    case SampleFmt::Int24: {
        auto d = static_cast<uint8_t*>(dst);
        for (long i = 0; i < n; ++i, d += 3) {
            const int32_t v = fToI32(src[i]);
            d[0] = uint8_t(v >> 8); d[1] = uint8_t(v >> 16); d[2] = uint8_t(v >> 24);
        }
        break;
    }
    default: break;
    }
}

}  // namespace eqr
