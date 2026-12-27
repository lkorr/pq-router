// Zero-latency uniformly partitioned convolution (overlap-save) for one stereo pair.
//
// The partition size B equals the processing block, so no latency is added. Left and
// right share one complex FFT (z = L + iR) and one inverse FFT per block; their
// spectra are separated with conjugate symmetry before the per-channel multiply.
// All memory is allocated in the constructor; processBlock() is allocation-free.
#pragma once
#include <algorithm>
#include <cassert>
#include <vector>

#include "fft.hpp"

namespace eqr {

class StereoConvolver {
public:
    // irL / irR may differ in length; the shorter one is zero-padded.
    StereoConvolver(size_t blockSize, const std::vector<float>& irL, const std::vector<float>& irR)
        : B_(blockSize), N_(2 * blockSize), H_(blockSize + 1), fft_(2 * blockSize) {
        assert(B_ >= 2 && (B_ & (B_ - 1)) == 0 && "block size must be a power of two");
        const size_t len = std::max<size_t>(1, std::max(irL.size(), irR.size()));
        P_ = (len + B_ - 1) / B_;
        HL_.assign(P_ * H_, {});
        HR_.assign(P_ * H_, {});
        XL_.assign(P_ * H_, {});
        XR_.assign(P_ * H_, {});
        work_.assign(N_, {});
        histL_.assign(B_, 0.f);
        histR_.assign(B_, 0.f);
        aLr_.assign(H_, 0.f); aLi_.assign(H_, 0.f);
        aRr_.assign(H_, 0.f); aRi_.assign(H_, 0.f);

        const float scale = 1.0f / float(N_);  // fold inverse-FFT scaling into the filter
        for (size_t p = 0; p < P_; ++p) {
            std::fill(work_.begin(), work_.end(), cfloat{});
            for (size_t i = 0; i < B_; ++i) {
                const size_t k = p * B_ + i;
                work_[i] = cfloat((k < irL.size() ? irL[k] : 0.f) * scale,
                                  (k < irR.size() ? irR[k] : 0.f) * scale);
            }
            fft_.transform(work_.data(), false);
            split(work_.data(), &HL_[p * H_], &HR_[p * H_]);
        }
    }

    size_t blockSize() const { return B_; }
    size_t partitions() const { return P_; }

    // Processes exactly B samples per channel, in place.
    void processBlock(float* L, float* R) {
        cfloat* z = work_.data();
        for (size_t i = 0; i < B_; ++i) {
            z[i] = cfloat(histL_[i], histR_[i]);
            z[B_ + i] = cfloat(L[i], R[i]);
        }
        std::copy(L, L + B_, histL_.begin());
        std::copy(R, R + B_, histR_.begin());
        fft_.transform(z, false);

        pos_ = (pos_ + P_ - 1) % P_;  // newest input spectrum goes to slot pos_
        split(z, &XL_[pos_ * H_], &XR_[pos_ * H_]);

        std::fill(aLr_.begin(), aLr_.end(), 0.f); std::fill(aLi_.begin(), aLi_.end(), 0.f);
        std::fill(aRr_.begin(), aRr_.end(), 0.f); std::fill(aRi_.begin(), aRi_.end(), 0.f);
        float* __restrict lr = aLr_.data(); float* __restrict li = aLi_.data();
        float* __restrict rr = aRr_.data(); float* __restrict ri = aRi_.data();
        for (size_t p = 0; p < P_; ++p) {
            const size_t slot = (pos_ + p) % P_;  // X delayed by p blocks pairs with H[p]
            const cfloat* xl = &XL_[slot * H_];
            const cfloat* xr = &XR_[slot * H_];
            const cfloat* hl = &HL_[p * H_];
            const cfloat* hr = &HR_[p * H_];
            for (size_t k = 0; k < H_; ++k) {
                lr[k] += xl[k].real() * hl[k].real() - xl[k].imag() * hl[k].imag();
                li[k] += xl[k].real() * hl[k].imag() + xl[k].imag() * hl[k].real();
                rr[k] += xr[k].real() * hr[k].real() - xr[k].imag() * hr[k].imag();
                ri[k] += xr[k].real() * hr[k].imag() + xr[k].imag() * hr[k].real();
            }
        }
        // W = YL + i*YR, rebuilt over the full spectrum from the half spectra.
        for (size_t k = 0; k < H_; ++k) z[k] = cfloat(lr[k] - ri[k], li[k] + rr[k]);
        for (size_t k = 1; k < B_; ++k) z[N_ - k] = cfloat(lr[k] + ri[k], rr[k] - li[k]);
        fft_.transform(z, true);
        for (size_t i = 0; i < B_; ++i) {
            L[i] = z[B_ + i].real();
            R[i] = z[B_ + i].imag();
        }
    }

    void reset() {
        std::fill(XL_.begin(), XL_.end(), cfloat{});
        std::fill(XR_.begin(), XR_.end(), cfloat{});
        std::fill(histL_.begin(), histL_.end(), 0.f);
        std::fill(histR_.begin(), histR_.end(), 0.f);
    }

private:
    // From Z = FFT(a + i b) recover A = FFT(a), Bs = FFT(b) for k = 0..N/2.
    void split(const cfloat* Z, cfloat* A, cfloat* Bs) const {
        for (size_t k = 0; k < H_; ++k) {
            const cfloat zk = Z[k];
            const cfloat zn = std::conj(Z[(N_ - k) % N_]);
            A[k] = cfloat(0.5f * (zk.real() + zn.real()), 0.5f * (zk.imag() + zn.imag()));
            const float dr = zk.real() - zn.real(), di = zk.imag() - zn.imag();
            Bs[k] = cfloat(0.5f * di, -0.5f * dr);  // (zk - zn) / (2i)
        }
    }

    size_t B_, N_, H_, P_ = 0, pos_ = 0;
    FFT fft_;
    std::vector<cfloat> HL_, HR_, XL_, XR_, work_;
    std::vector<float> histL_, histR_, aLr_, aLi_, aRr_, aRi_;
};

}  // namespace eqr
