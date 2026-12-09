#pragma once

#include "dsp/stereo.h"
#include "dsp/filters.h"
#include "dsp/fast_math.h"
#include <algorithm>
#include <cmath>

namespace bends {

class InputStage {
public:
    void Init(float sample_rate) {
        _sample_rate = (sample_rate > 1000.0f) ? sample_rate : 48000.0f;
        Reset();
        _boot_fade_samples = 0;
        _boot_fade_total = static_cast<uint32_t>(_sample_rate * 0.85f);
    }

    void Reset() {
        _dc_block_l.Reset();
        _dc_block_r.Reset();
        _rf_l = 0.0f;
        _rf_r = 0.0f;
        _block_peak_l = 0.0f;
        _block_peak_r = 0.0f;
        _mono_blocks = 0;
        _stereo_blocks = 0;
        _is_mono = false;
        _mono_blend = 0.0f;
    }

    // Auto-detect mono TS cable plugged into stereo TRS input jack (ring shorted to GND).
    // Evaluates the previous block's DC-blocked & RF-filtered peaks at 750 Hz and smoothly
    // crossfades L -> R so mono instruments play centered on both sides without clicks.
    inline void DetectMono(const float* /*in_l*/, const float* /*in_r*/, size_t /*size*/) {
        float pl = _block_peak_l;
        float pr = _block_peak_r;
        _block_peak_l = 0.0f;
        _block_peak_r = 0.0f;

        if (pr > 0.0025f) {
            // Real audio present on Right channel: unlock true stereo immediately
            _mono_blocks = 0;
            if (++_stereo_blocks >= 2) {
                _is_mono = false;
            }
        } else if (pl > 0.004f && pr < 0.0006f && pr < pl * 0.02f) {
            // Left has signal while Right sits at grounded codec noise floor (~180 ms hysteresis)
            _stereo_blocks = 0;
            if (_mono_blocks < 140) _mono_blocks++;
            if (_mono_blocks >= 135) {
                _is_mono = true;
            }
        } else {
            _stereo_blocks = 0;
        }

        // Smooth ~25 ms click-free crossfade between true stereo (0) and mono-normaled L->R (1)
        float target = _is_mono ? 1.0f : 0.0f;
        _mono_blend += 0.06f * (target - _mono_blend);
        if (_mono_blend < 0.0001f) _mono_blend = 0.0f;
        else if (_mono_blend > 0.9999f) _mono_blend = 1.0f;
    }

    inline void PrepareBlock(float /*s30_amp*/) {
    }

    __attribute__((always_inline)) inline Stereo ProcessSample(float inl_raw, float inr_raw, float retention_in, float& out_boot_gain) {
        // Startup fade-in
        float boot_gain = 1.0f;
        if (__builtin_expect(_boot_fade_samples < _boot_fade_total, 0)) {
            float p = static_cast<float>(_boot_fade_samples) / static_cast<float>(_boot_fade_total);
            boot_gain = 0.5f * (1.0f - FastCos(p * kPi));
            _boot_fade_samples++;
        }
        out_boot_gain = boot_gain;

        float inl = inl_raw * boot_gain;
        float inr = inr_raw * boot_gain;

        // DC blocking (~3 Hz highpass)
        float in_l = _dc_block_l.Process(inl);
        float in_r = _dc_block_r.Process(inr);

        // Ultrasonic RF choke filter (~18.5 kHz)
        constexpr float kRfAlpha = 0.75f;
        _rf_l += kRfAlpha * (in_l - _rf_l);
        _rf_r += kRfAlpha * (in_r - _rf_r);

        // Track DC-blocked channel peaks for auto-mono TS cable normaling
        float al = std::abs(_rf_l);
        float ar = std::abs(_rf_r);
        if (al > _block_peak_l) _block_peak_l = al;
        if (ar > _block_peak_r) _block_peak_r = ar;

        float out_l = _rf_l;
        float out_r = _rf_r + _mono_blend * (_rf_l - _rf_r);
        return { out_l * retention_in, out_r * retention_in };
    }

    bool IsMono() const { return _is_mono; }

private:
    float     _sample_rate{48000.0f};
    DcBlocker _dc_block_l;
    DcBlocker _dc_block_r;

    float     _rf_l{0.0f};
    float     _rf_r{0.0f};
    float     _block_peak_l{0.0f};
    float     _block_peak_r{0.0f};
    uint16_t  _mono_blocks{0};
    uint16_t  _stereo_blocks{0};
    bool      _is_mono{false};
    float     _mono_blend{0.0f};

    uint32_t  _boot_fade_samples{0};
    uint32_t  _boot_fade_total{40800};
};

} // namespace bends
