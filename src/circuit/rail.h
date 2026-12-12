#pragma once

#include "circuit/nodes.h"
#include "circuit/health.h"
#include "dsp/fast_math.h"
#include "dsp/itcm.h"
#include <cmath>
#include <algorithm>

namespace bends {

class Rail {
public:
    void Init(float sample_rate) {
        (void)sample_rate;
        Reset();
    }

    BENDS_COLD void Reset() {
        _fader_vcc = 1.0f;
        _cap_voltage = 1.0f;
        _effective_vcc = 1.0f;
        _overvolt = 0.0f;
        _floating_gnd = 0.0f;
        _gnd_wander = 0.0f;
        _hum_phase = 0.0f;
        _inrush_pitch = 1.0f;
        _osc_drift = 1.0f;
        _drift_phase_lo = 0.0f;
        _drift_phase_hi = 0.0f;
        _drift_walk = 0.0f;
        _was_off = false;
        _rng = 0x51A7BEEFu;
        _cached_ripple_scale = 0.0f;
        _cached_min_v = 0.50f;
        _is_conducting = true;
        _motorboat_pulse = 0.0f;
    }

    // Call at control rate (~750 Hz)
    BENDS_COLD void ProcessControl(float fader_pos, float external_load, float network_vcc_pull, float direct_gnd_short = 0.0f) {
        float raw = std::clamp(Sanitize(fader_pos, 0.5f), 0.0f, 1.0f);
        // Center-neutral VCC fader:
        //   0.50 = nominal clean 9V (fader_vcc = 1.0, overvolt = 0.0)
        //   0.50 -> 0.00 = battery starve / brownout / floating ground
        //   0.50 -> 1.00 = overvoltage / overclocked rail (9V -> 18V+)
        float u_starve = std::clamp(raw * 2.0f, 0.0f, 1.0f);
        _overvolt = (raw > 0.52f) ? std::clamp((raw - 0.52f) / 0.48f, 0.0f, 1.0f) : 0.0f;
        // Smooth, musical starve taper: stays playable & gnarly down to ~3%, only cuts dead at the bottom stop
        _fader_vcc = (raw <= 0.012f) ? 0.0f : (0.04f + 0.96f * (u_starve * (0.85f + 0.15f * u_starve)));
        external_load = Sanitize(external_load, 0.0f);
        network_vcc_pull = Sanitize(network_vcc_pull, 0.0f);
        direct_gnd_short = std::clamp(Sanitize(direct_gnd_short, 0.0f), 0.0f, 1.0f);
        _cap_voltage = daisysp::fclamp(Sanitize(_cap_voltage, 1.0f), 0.0f, 1.0f);

        // Fast xorshift PRNG for stochastic brownout & floating-ground wander
        _rng ^= _rng << 13;
        _rng ^= _rng >> 17;
        _rng ^= _rng << 5;
        float rnd_bi = static_cast<float>(static_cast<int32_t>(_rng)) * (1.0f / 2147483648.0f);

        if (_fader_vcc <= 0.015f) {
            // Power off: immediate decay to 0V
            _cap_voltage *= 0.50f;
            if (_cap_voltage < 0.005f) _cap_voltage = 0.0f;
            _effective_vcc = _cap_voltage;
            _motorboat_pulse = 0.0f;
            _floating_gnd *= 0.85f;
            _is_conducting = false;
            _was_off = true;
            _inrush_pitch = 0.55f;
            return;
        }

        // Power-on inrush groan when bringing VCC up from dead battery
        if (_was_off && _cap_voltage > 0.08f) {
            _was_off = false;
        }
        _inrush_pitch += 0.012f * (1.0f - _inrush_pitch);

        // Direct VCC-GND finger short collapses overvoltage immediately
        if (direct_gnd_short > 0.05f) {
            _overvolt *= (1.0f - direct_gnd_short);
        }

        // Physical internal battery impedance: rises non-linearly as battery starves
        float starve_factor = 1.0f - _fader_vcc;
        float r_internal = 0.025f + 0.55f * (starve_factor * starve_factor);
        constexpr float c_rail = 0.220f; // Bulk reservoir capacitor (~220uF equivalent)
        constexpr float dt = 1.0f / 750.0f;

        // Dynamic Kirchhoff network DC pull effect on the battery
        float pull_effect = (network_vcc_pull < 0.0f) ? (network_vcc_pull * 0.35f) : (network_vcc_pull * 0.20f);
        float v_source = std::clamp(_fader_vcc + pull_effect, 0.005f, 1.0f);
        if (direct_gnd_short > 0.05f) {
            // Finger bridging VCC directly to GND drags the rail down into brownout proportional to pressure
            v_source *= (1.0f - 0.84f * direct_gnd_short);
            if (v_source < 0.03f) v_source = 0.03f;
        }

        // Stochastic hysteretic amplifier latch-up thresholds (only fully cuts out near bottom ~3-5%)
        float jitter = (_cap_voltage < 0.25f) ? (rnd_bi * 0.022f * starve_factor) : 0.0f;
        float v_cutoff = std::clamp(0.042f + jitter, 0.022f, 0.075f);
        float v_turn_on = std::clamp(0.098f + jitter * 1.2f, 0.072f, 0.140f);

        if (_is_conducting) {
            if (_cap_voltage < v_cutoff) {
                _is_conducting = false;
            }
        } else {
            if (_cap_voltage > v_turn_on) {
                _is_conducting = true;
            }
        }

        // Active dynamic current draw from the rail
        float i_load = _is_conducting ? (external_load * 0.95f + 0.015f * _cap_voltage) : (0.010f * _cap_voltage);

        // Direct ground short (finger bridge directly between VCC and GND)
        if (direct_gnd_short > 0.05f) {
            i_load += direct_gnd_short * (4.0f + 18.0f * direct_gnd_short) * _cap_voltage;
        }

        // Differential equation: C * (dv/dt) = I_charge - I_load
        float i_charge = (v_source - _cap_voltage) / r_internal;
        float dv = ((i_charge - i_load) / c_rail) * dt;

        _cap_voltage = std::clamp(_cap_voltage + dv, 0.005f, 1.0f);
        _effective_vcc = _cap_voltage;

        // Floating ground wander + faint 55 Hz ground-loop hum when rail starves or is shorted
        float eff_starve = std::max(starve_factor, 1.0f - _cap_voltage);
        float float_amt = (eff_starve > 0.22f) ? ((eff_starve - 0.22f) / 0.78f) : 0.0f;
        if (float_amt > 0.001f) {
            _gnd_wander = std::clamp(_gnd_wander * 0.992f + rnd_bi * 0.022f * float_amt, -0.45f, 0.45f);
            _hum_phase += 55.0f * dt;
            if (_hum_phase >= 1.0f) _hum_phase -= 1.0f;
            float hum = FastSin(_hum_phase * kTwoPi) * 0.08f * float_amt * float_amt;
            _floating_gnd = _gnd_wander * (0.35f + 0.65f * float_amt) + hum;
        } else {
            _gnd_wander *= 0.96f;
            _floating_gnd *= 0.92f;
        }

        // Motorboat pulse: tracks dynamic relaxation voltage deflection when starved or shorted
        float eff_v = std::min(_fader_vcc, _cap_voltage);
        if (eff_v < 0.34f && (external_load > 0.05f || direct_gnd_short > 0.05f)) {
            float starve_intensity = (0.34f - eff_v) * 2.94f;
            float dip = std::clamp((v_turn_on - _cap_voltage) / (v_turn_on - v_cutoff + 0.001f), 0.0f, 1.0f);
            _motorboat_pulse += 0.25f * (dip * starve_intensity - _motorboat_pulse);
        } else {
            _motorboat_pulse *= 0.82f;
            if (_motorboat_pulse < 0.001f) _motorboat_pulse = 0.0f;
        }

        // Subtle musical OSC pitch drift in opposite characters at low vs. high voltage:
        // Clean dead-zone near center (raw ~0.36..0.66 -> osc_drift = 1.0)
        float lo_amt = (raw < 0.36f) ? std::clamp((0.36f - raw) / 0.36f, 0.0f, 1.0f) : 0.0f;
        float hi_amt = (raw > 0.66f) ? std::clamp((raw - 0.66f) / 0.34f, 0.0f, 1.0f) : 0.0f;
        if (lo_amt > 0.001f) {
            // Low VCC: slow, lazy battery-sag "wow" (0.45-0.9 Hz, max ~±3.2% = ~±55 cents)
            _drift_phase_lo += (0.45f + 0.45f * lo_amt) * dt;
            if (_drift_phase_lo >= 1.0f) _drift_phase_lo -= 1.0f;
            _drift_walk = std::clamp(_drift_walk * 0.996f + rnd_bi * 0.004f * lo_amt, -1.0f, 1.0f);
            float wow = FastSin(_drift_phase_lo * kTwoPi) * 0.65f + _drift_walk * 0.35f;
            _osc_drift = 1.0f + wow * (0.032f * lo_amt * lo_amt);
        } else if (hi_amt > 0.001f) {
            // High VCC: delicate, nervous thermal flutter (4.2-7.2 Hz, max ~±2.0% = ~±34 cents)
            _drift_phase_hi += (4.2f + 3.0f * hi_amt) * dt;
            if (_drift_phase_hi >= 1.0f) _drift_phase_hi -= 1.0f;
            _drift_walk = std::clamp(_drift_walk * 0.985f + rnd_bi * 0.015f * hi_amt, -1.0f, 1.0f);
            float flutter = FastSin(_drift_phase_hi * kTwoPi) * 0.55f + _drift_walk * 0.45f;
            _osc_drift = 1.0f + flutter * (0.020f * hi_amt * hi_amt);
        } else {
            _drift_walk *= 0.95f;
            _osc_drift += 0.05f * (1.0f - _osc_drift);
        }

        _cached_ripple_scale = (1.0f - _cap_voltage) * 0.45f + _overvolt * 0.08f;
        _cached_min_v = _cap_voltage * 0.50f;
    }

    // Call per sample (48 kHz) with AC ripple from NodeVcc
    __attribute__((always_inline)) inline float Tick(float ac_ripple) {
        if (__builtin_expect(_cap_voltage <= 0.005f, 0)) {
            _effective_vcc = 0.0f;
            return 0.0f;
        }
        float ripple_v = _cap_voltage + ac_ripple * _cached_ripple_scale;
        _effective_vcc = daisysp::fclamp(ripple_v, _cached_min_v, 1.0f);
        return _effective_vcc;
    }

    float EffectiveVcc() const   { return _effective_vcc; }
    float CapVoltage() const     { return _cap_voltage; }
    float FaderVcc() const       { return _fader_vcc; }
    float Overvoltage() const    { return _overvolt; }
    float FloatingGnd() const    { return _floating_gnd; }
    float InrushPitch() const    { return _inrush_pitch; }
    float OscDrift() const       { return _osc_drift; }
    float MotorboatPulse() const { return _motorboat_pulse; }
    bool  IsConducting() const   { return _is_conducting; }

private:
    float    _fader_vcc{1.0f};
    float    _cap_voltage{1.0f};
    float    _effective_vcc{1.0f};
    float    _overvolt{0.0f};
    float    _floating_gnd{0.0f};
    float    _gnd_wander{0.0f};
    float    _hum_phase{0.0f};
    float    _inrush_pitch{1.0f};
    float    _osc_drift{1.0f};
    float    _drift_phase_lo{0.0f};
    float    _drift_phase_hi{0.0f};
    float    _drift_walk{0.0f};
    bool     _was_off{false};
    uint32_t _rng{0x51A7BEEFu};
    float    _cached_ripple_scale{0.0f};
    float    _cached_min_v{0.50f};
    bool     _is_conducting{true};
    float    _motorboat_pulse{0.0f};
};

} // namespace bends
