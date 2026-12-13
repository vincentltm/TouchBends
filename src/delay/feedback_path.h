#pragma once

#include <algorithm>
#include "dsp/stereo.h"
#include "dsp/filters.h"
#include "delay/registers.h"
#include "tuning/tuning.h"

namespace bends {

class FeedbackPath {
public:
    void Init() {
        Reset();
    }

    void Reset() {
        _wet_out = {0.0f, 0.0f};
        _damp = {0.0f, 0.0f};
        _hp = {0.0f, 0.0f};
        _mud_hp = {0.0f, 0.0f};
        _erode = {0.0f, 0.0f};
        _smooth_gain = 0.0f;
        _smooth_cross = 0.0f;
        _smooth_alpha = 0.98f;
        _smooth_alpha_r = 0.98f;
        _smooth_alpha_hp = 0.0f;
        _target_gain = 0.0f;
        _target_cross = 0.0f;
        _target_alpha = 0.98f;
        _target_alpha_r = 0.98f;
        _target_alpha_hp = 0.0f;
        _inc_gain = 0.0f;
        _inc_cross = 0.0f;
        _inc_alpha = 0.0f;
        _inc_alpha_r = 0.0f;
        _inc_alpha_hp = 0.0f;
        _larsen_howl = 0.0f;
        _env_duck = 0.0f;
        _duck_gain = 1.0f;
        _infinite_hold = false;
        _larsen_active = false;
        _larsen_bp_l.Reset();
        _larsen_bp_r.Reset();
        _larsen_bp_l.SetBandpass(2400.0f, 6.0f);
        _larsen_bp_r.SetBandpass(2750.0f, 5.5f);
    }

    void PrepareBlock(const FeedbackRegisters& reg, float delay_knob_u = 0.5f, float clock_speed = 1.0f) {
        _smooth_gain = _target_gain;
        _smooth_cross = _target_cross;
        _smooth_alpha = _target_alpha;
        _smooth_alpha_r = _target_alpha_r;
        _smooth_alpha_hp = _target_alpha_hp;

        float drain_mult = (reg.drain > 0.02f) ? std::max(0.0f, 1.0f - reg.drain * 0.95f) : 1.0f;
        _eff_gain = std::clamp(reg.gain, 0.0f, tuning::kFeedbackCeiling) * drain_mult;
        if (reg.infinite_hold) {
            _eff_gain = 1.0f;
        }
        _infinite_hold = reg.infinite_hold;
        _larsen_howl = reg.larsen_howl;
        _env_duck = std::clamp(reg.env_duck, 0.0f, 1.0f);
        // Classic ping-pong crossfeed (0.0 = pure stereo dual delay, 1.0 = full ping-pong channel swap)
        float cross = std::clamp(reg.crossfeed, 0.0f, 1.0f);
        _cross_dir = 1.0f - cross;
        _cross_inv = cross;

        // Anti-aliasing HF damping when overclocked (> 1.0x):
        // Prevents recirculating repeats from accumulating supersonic alias reflection squeal
        float max_alpha = (clock_speed > 1.01f) ? std::clamp(0.98f / (clock_speed * 0.95f), 0.50f, 0.98f) : 0.98f;
        _alpha = std::clamp(reg.damp, 0.04f, max_alpha);
        // Symmetrical damping by default; subtle reflection absorption asymmetry only during active ping-pong bounce
        _alpha_r = (cross > 0.01f) ? std::clamp(reg.damp * 0.94f, 0.04f, max_alpha) : _alpha;

        // Short delay damping compensation (< 0.20):
        if (delay_knob_u < 0.20f) {
            float string_norm = 1.0f - (delay_knob_u * 5.0f); // 1.0 at min delay (highest pitch) -> 0.0 at 0.20
            float min_string_alpha = 0.92f + 0.06f * string_norm; // up to 0.98f
            _alpha = std::max(_alpha, min_string_alpha);
            _alpha_r = std::max(_alpha_r, min_string_alpha * 0.98f);
            if (_eff_gain > 0.60f) {
                _eff_gain = std::min(tuning::kFeedbackCeiling, _eff_gain * (1.0f + 0.08f * string_norm));
            }
        }
        _alpha_hp = std::clamp(reg.tone_hp, 0.0f, 0.35f);

        _loop_drive = 1.0f + reg.runaway * 0.50f;
        _recirc_fm = reg.recirc_fm;
        _recirc_active = (std::abs(reg.recirc_fm) > 0.01f);
        _cached_recirc_scale = 0.95f * reg.recirc_fm;

        _erode_amt = reg.erode;
        _erode_active = (reg.erode > 0.01f);
        if (_erode_active) {
            float er = std::min(1.0f, reg.erode);
            _erode_g1 = (1.0f - er);
            _erode_g2 = er * 1.05f;
        }

        _target_gain = _eff_gain;
        _target_cross = _cross_inv;

        constexpr float kRampStep = 1.0f / 64.0f;
        _inc_gain = (_target_gain - _smooth_gain) * kRampStep;
        _inc_cross = (_target_cross - _smooth_cross) * kRampStep;
    }

    __attribute__((always_inline)) inline Stereo Process(Stereo wet,
                                                         float osc_sig,
                                                         const FeedbackRegisters& reg = {},
                                                         float delay_knob_u = 0.5f,
                                                         float in_env = 0.0f) {
        // Per-sample parameter interpolation
        _smooth_cross += _inc_cross;

        // 1. Asymmetric Bipolar Tone Filter Network (1-pole Low-Pass + 1-pole High-Pass)
        // Subtle L/R damping divergence mimics physical room reflection acoustic absorption
        _damp.l += _alpha * (wet.l - _damp.l);
        _damp.r += _alpha_r * (wet.r - _damp.r);

        Stereo toned = _damp;
        if (_alpha_hp > 0.0005f) {
            _hp.l += _alpha_hp * (_damp.l - _hp.l);
            _hp.r += _alpha_hp * (_damp.r - _hp.r);
            toned.l = _damp.l - _hp.l;
            toned.r = _damp.r - _hp.r;
        } else {
            _hp = {0.0f, 0.0f};
        }

        // Stereo crossfeed
        Stereo crossed = toned;
        if (__builtin_expect(_smooth_cross > 0.001f, 0)) {
            float c_inv = _smooth_cross;
            float c_dir = 1.0f - c_inv;
            crossed = {
                toned.l * c_dir + toned.r * c_inv,
                toned.r * c_dir + toned.l * c_inv
            };
        }

        // Output wet repeats (with smooth envelope ducking / bloom when DLY+IN or FBK+MIX is active)
        if (__builtin_expect(_env_duck > 0.01f, 0)) {
            float duck_target = 1.0f - _env_duck * std::clamp((in_env - 0.04f) * 1.45f, 0.0f, 0.52f);
            float duck_rate = (duck_target < _duck_gain) ? 0.008f : 0.00028f; // fast duck ~2.5ms, musical bloom ~75ms
            _duck_gain += duck_rate * (duck_target - _duck_gain);
            _wet_out = crossed * _duck_gain;
        } else {
            _duck_gain += 0.002f * (1.0f - _duck_gain);
            _wet_out = crossed;
        }

        // Linear ramped feedback gain (+ per-sample clock burst / siren / karplus surge)
        _smooth_gain += _inc_gain;
        float eff_fb_gain = (!_infinite_hold && reg.gain > _smooth_gain) ? reg.gain : _smooth_gain;

        // Dynamic delay ducking under loud peaks (< 0.20 disabled for short delays)
        float tucking = 1.0f;
        if (__builtin_expect(in_env > 0.08f && !_infinite_hold && delay_knob_u >= 0.20f, 0)) {
            tucking = 1.0f - std::min(0.06f, (in_env - 0.08f) * 0.15f);
        }
        Stereo fb_sig = crossed * (eff_fb_gain * tucking);

        // DC offset stabilization
        _mud_decim = !_mud_decim;
        if (_mud_decim) {
            _mud_hp.l += 0.0032f * (fb_sig.l - _mud_hp.l);
            _mud_hp.r += 0.0032f * (fb_sig.r - _mud_hp.r);
        }
        fb_sig.l -= _mud_hp.l * 0.08f;
        fb_sig.r -= _mud_hp.r * 0.08f;

        // 3. FLT <-> FBK Loop Erosion (high-pass whistling trails)
        if (__builtin_expect(_erode_active, 0)) {
            _erode.l += 0.04f * (fb_sig.l - _erode.l);
            _erode.r += 0.04f * (fb_sig.r - _erode.r);
            fb_sig.l = fb_sig.l * _erode_g1 + (fb_sig.l - _erode.l) * _erode_g2;
            fb_sig.r = fb_sig.r * _erode_g1 + (fb_sig.r - _erode.r) * _erode_g2;
        }

        // 4. OSC <-> FBK Recirculating AM Ring Mod / Stereo auto-pan
        if (__builtin_expect(_recirc_active, 0)) {
            float m = osc_sig * _cached_recirc_scale;
            fb_sig.l *= (1.0f + m);
            fb_sig.r *= (1.0f - m);
        }

        // OUT <-> FBK feedback howl
        if (_larsen_howl > 0.01f) {
            float howl_l = _larsen_bp_l.Process(fb_sig.l) * (2.2f * _larsen_howl);
            float howl_r = _larsen_bp_r.Process(fb_sig.r) * (2.2f * _larsen_howl);
            fb_sig.l += howl_l;
            fb_sig.r += howl_r;
            _larsen_active = true;
        } else if (__builtin_expect(_larsen_active, 0)) {
            _larsen_bp_l.Reset();
            _larsen_bp_r.Reset();
            _larsen_active = false;
        }

        // 5. LoopGuard soft-clip ceiling protection
        if (_infinite_hold) {
            return {std::clamp(fb_sig.l, -1.0f, 1.0f), std::clamp(fb_sig.r, -1.0f, 1.0f)};
        }
        return (fb_sig * _loop_drive).SoftSat();
    }

    Stereo Damp() const { return _damp; }
    Stereo WetOut() const { return _wet_out; }
    float SmoothCross() const { return _smooth_cross; }
    float SmoothGain() const { return _smooth_gain; }

private:
    Stereo       _wet_out{0.0f, 0.0f};
    Stereo       _damp{0.0f, 0.0f};
    Stereo       _hp{0.0f, 0.0f};
    Stereo       _mud_hp{0.0f, 0.0f};
    Stereo       _erode{0.0f, 0.0f};
    Biquad       _larsen_bp_l;
    Biquad       _larsen_bp_r;

    // Block-rate hoisted coefficients
    float _eff_gain{0.0f};
    float _smooth_gain{0.0f};
    float _smooth_cross{0.0f};
    float _smooth_alpha{0.98f};
    float _smooth_alpha_r{0.98f};
    float _smooth_alpha_hp{0.0f};
    float _target_gain{0.0f};
    float _target_cross{0.0f};
    float _target_alpha{0.98f};
    float _target_alpha_r{0.98f};
    float _target_alpha_hp{0.0f};
    float _inc_gain{0.0f};
    float _inc_cross{0.0f};
    float _inc_alpha{0.0f};
    float _inc_alpha_r{0.0f};
    float _inc_alpha_hp{0.0f};
    float _alpha{0.98f};
    float _alpha_r{0.98f};
    float _alpha_hp{0.0f};
    float _cross_dir{1.0f};
    float _cross_inv{0.0f};
    float _loop_drive{1.0f};
    float _recirc_fm{0.0f};
    float _cached_recirc_scale{0.0f};
    float _erode_amt{0.0f};
    float _erode_g1{1.0f};
    float _erode_g2{0.0f};
    float _larsen_howl{0.0f};
    float _env_duck{0.0f};
    float _duck_gain{1.0f};
    bool  _infinite_hold{false};
    bool  _mud_decim{false};
    bool  _larsen_active{false};
    bool  _erode_active{false};
    bool  _recirc_active{false};
};

} // namespace bends
