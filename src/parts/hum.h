#pragma once

#include "dsp/fast_math.h"
#include "circuit/health.h"
#include <cmath>
#include <algorithm>
#include <cstdint>

namespace bends {

class Hum {
public:
    void Init(float sample_rate) {
        _sample_rate = sample_rate;
        _phase_inc = (sample_rate > 0.0f) ? (50.0f * kTwoPi / sample_rate) : (50.0f * kTwoPi / 48000.0f);
        Reset();
    }

    void Reset() {
        _smooth_gnd_hum = 0.0f;
        _phase = 0.0f;
        _crackle_rng = 13579u;
        _crackle_filter = 0.0f;
        _ms_timer = 0;
        _ms_env = 0.0f;
        _ms_decay = 0.95f;
        _ms_phase = 0.0f;
        _ms_freq = 0.0f;
        _ms_pitch_sweep = 0.0f;
        _ms_type = 0;
        _mb_phase = 0.0f;
        _mb_env = 0.0f;
        _mb_tone_phase = 0.0f;
        _whine_phase = 0.0f;
        _whine_drift = 0.0f;
        _arc_env = 0.0f;
        _arc_sign = 1.0f;
        _lp_hiss = 0.0f;
        _vibe_timer = 18000;
    }

    __attribute__((always_inline)) inline void Tick(float v_rail_eff, float starve, float standalone_p_gnd, float gnd_prox,
                     float touched_nodes_sum, float amt_microsounds, float& out_hum, float overvolt = 0.0f, float in_env = 0.0f) {
        float eff_prox = std::max(0.0f, (gnd_prox - 0.10f) / 0.90f);

        float gnd_touch_hum = standalone_p_gnd * 0.045f;
        float hover_hum = (eff_prox * eff_prox) * 0.015f;

        float hum_target = gnd_touch_hum + hover_hum;
        _smooth_gnd_hum += (hum_target - _smooth_gnd_hum) * 0.008f;

        // Microsound burst generation on VCC-GND bridge
        float ms_activity = amt_microsounds;
        float ms_audio = 0.0f;

        if (ms_activity > 0.01f) {
            if (_ms_timer > 0) {
                _ms_timer--;
            } else {
                _crackle_rng = _crackle_rng * 1664525u + 1013904223u;
                uint32_t max_interval = static_cast<uint32_t>(28800.0f - ms_activity * 25000.0f);
                if (max_interval < 1200) max_interval = 1200;
                _ms_timer = 400 + (_crackle_rng % max_interval);

                uint32_t roll = (_crackle_rng >> 16) & 0x7FFF;
                if (ms_activity < 0.40f) {
                    _ms_type = (roll & 1) ? 0 : 3; // Clicks & noise pops
                } else if (ms_activity < 0.75f) {
                    _ms_type = (roll & 1) ? 1 : 0; // Chirps & clicks
                } else {
                    _ms_type = (roll & 1) ? 1 : 2; // Chirps & high squeals
                }

                _ms_env = (0.06f + 0.14f * ms_activity) * ms_activity;
                _ms_phase = 0.0f;

                if (_ms_type == 0) {
                    _ms_decay = 0.80f; // Soft pop
                } else if (_ms_type == 1) {
                    // Downward chirp
                    _ms_decay = 0.985f;
                    _ms_freq = 0.18f + 0.12f * (roll * (1.0f / 32768.0f));
                    _ms_pitch_sweep = -0.0005f - 0.0008f * ms_activity;
                } else if (_ms_type == 2) {
                    // Upward high squeal
                    _ms_decay = 0.992f;
                    _ms_freq = 0.25f + 0.15f * (roll * (1.0f / 32768.0f));
                    _ms_pitch_sweep = 0.0001f + 0.0002f * ms_activity;
                } else {
                    // Short noise burst / digital hash pop
                    _ms_decay = 0.94f;
                }
            }

            if (_ms_env > 0.0005f) {
                if (_ms_type == 0) {
                    ms_audio = _ms_env * 0.70f;
                    _ms_env *= _ms_decay;
                } else if (_ms_type == 1 || _ms_type == 2) {
                    _ms_phase += _ms_freq;
                    if (_ms_phase >= kTwoPi) _ms_phase -= kTwoPi;
                    _ms_freq += _ms_pitch_sweep;
                    if (_ms_freq < 0.005f) _ms_freq = 0.005f;

                    float s = FastSin(_ms_phase);
                    if (ms_activity > 0.50f) {
                        int16_t q = static_cast<int16_t>(s * 16384.0f);
                        uint8_t mask = static_cast<uint8_t>((ms_activity - 0.50f) * 60.0f);
                        q ^= (mask << 5);
                        s = static_cast<float>(q) * (1.0f / 16384.0f);
                    }
                    ms_audio = s * _ms_env;
                    _ms_env *= _ms_decay;
                } else {
                    _crackle_rng = _crackle_rng * 1664525u + 1013904223u;
                    float n = static_cast<float>(static_cast<int32_t>(_crackle_rng)) * 4.6566129e-10f;
                    ms_audio = n * _ms_env;
                    _ms_env *= _ms_decay;
                }
            }
        }

        // Self-generated hardware artifacts at voltage extremes (silent in clean center ~0.26..0.76)
        float lo_vibe = 0.0f;
        if (v_rail_eff < 0.42f && v_rail_eff > 0.022f) {
            float lo = std::clamp((0.42f - v_rail_eff) / 0.36f, 0.0f, 1.0f);
            float alive = std::clamp((v_rail_eff - 0.022f) / 0.035f, 0.0f, 1.0f);
            lo_vibe = lo * lo * alive;
        }
        float hi_vibe = (overvolt > 0.52f) ? std::clamp((overvolt - 0.52f) / 0.48f, 0.0f, 1.0f) : 0.0f;

        if (_smooth_gnd_hum < 0.0002f && ms_activity <= 0.01f && lo_vibe <= 0.001f && hi_vibe <= 0.001f) {
            out_hum = 0.0f;
            return;
        }

        // Advance 50/55 Hz mains/transformer phase whenever hum or voltage vibes are active
        _phase += _phase_inc;
        if (_phase >= kTwoPi) _phase -= kTwoPi;

        float buzz = 0.0f;
        if (_smooth_gnd_hum >= 0.0002f) {
            float sin1 = FastSin(_phase);
            float sin2 = FastSin(_phase * 2.0f);
            float harmonic_brightness = 0.20f + 0.40f * (standalone_p_gnd + eff_prox);
            buzz = sin1 * 0.75f + sin2 * 0.25f * harmonic_brightness;
        }

        // Electrostatic crackle & white noise generator
        _crackle_rng = _crackle_rng * 1664525u + 1013904223u;
        float white = static_cast<float>(static_cast<int32_t>(_crackle_rng)) * 4.6566129e-10f;
        float crackle = (white > 0.96f) ? (white - 0.96f) * 4.0f : ((white < -0.97f) ? (white + 0.97f) * 3.0f : 0.0f);
        _crackle_filter += (crackle - _crackle_filter) * 0.20f;
        _lp_hiss += (white - _lp_hiss) * 0.14f;

        float rail_vibe_audio = 0.0f;
        if (lo_vibe > 0.001f) {
            // Subtle, sparse dying-battery texture: whisper-soft 50 Hz floor + rare irregular crackle/thumps
            if (_vibe_timer > 0) {
                _vibe_timer--;
            } else {
                // Random gap ~0.45s..2.6s (never rhythmic/repetitive)
                uint32_t span = static_cast<uint32_t>(105000.0f - lo_vibe * 55000.0f);
                _vibe_timer = 21600u + (_crackle_rng % span);
                if ((_crackle_rng & 3u) == 0u) {
                    // Rare soft low-mid cap thump
                    _mb_env = (0.008f + 0.010f * lo_vibe) * (0.5f + 0.5f * std::abs(white));
                    _mb_tone_phase = 0.0f;
                } else {
                    // Soft dry battery crackle tick
                    _arc_env = (0.007f + 0.011f * lo_vibe) * (0.4f + 0.6f * std::abs(white));
                    _arc_sign = (_crackle_rng & 0x10000u) ? 1.0f : -1.0f;
                    _whine_drift = 0.0f;
                }
            }
            float mb_sig = 0.0f;
            if (_mb_env > 0.0001f) {
                _mb_tone_phase += 72.0f * kTwoPi * (1.0f / 48000.0f);
                if (_mb_tone_phase >= kTwoPi) _mb_tone_phase -= kTwoPi;
                mb_sig = FastSin(_mb_tone_phase) * _mb_env;
                _mb_env *= 0.9975f;
            }
            float tick_sig = 0.0f;
            if (_arc_env > 0.0001f) {
                tick_sig = (_arc_sign * 0.6f + white * 0.4f) * _arc_env;
                _arc_env *= 0.92f;
            }
            float gnd_float_hum = FastSin(_phase) * (0.0045f * lo_vibe);
            float warm_hiss = _lp_hiss * (0.0035f * lo_vibe);
            rail_vibe_audio += mb_sig + tick_sig + gnd_float_hum + warm_hiss;
        }

        if (hi_vibe > 0.001f) {
            float o2 = hi_vibe * hi_vibe;
            // Barely-there warm 100 Hz floor + faint hiss
            float tx_buzz = FastSin(_phase * 2.0f) * (0.003f * o2);
            float thermal = _lp_hiss * (0.0025f * o2);

            // Sparse, subtle random overvoltage dust: soft ESD ticks, faint cap sizzle, rare tiny blip
            if (_vibe_timer > 0) {
                _vibe_timer--;
            } else {
                // Random gap ~0.35s..2.4s (organic, non-repetitive)
                uint32_t span = static_cast<uint32_t>(98000.0f - o2 * 52000.0f);
                _vibe_timer = 16800u + (_crackle_rng % span);
                uint32_t kind = (_crackle_rng >> 16) & 3u;
                _arc_sign = (_crackle_rng & 0x10000u) ? 1.0f : -1.0f;
                if (kind == 0u || kind == 1u) {
                    // Delicate dry static tick (1-2ms)
                    _arc_env = (0.010f + 0.014f * hi_vibe) * (0.4f + 0.6f * std::abs(white));
                    _whine_drift = 0.0f;
                } else if (kind == 2u) {
                    // Subtle short crackle sizzle (5-10ms)
                    _arc_env = (0.008f + 0.011f * hi_vibe) * (0.4f + 0.6f * std::abs(white));
                    _whine_drift = 1.0f;
                } else {
                    // Rare, quiet tiny CMOS micro-blip (4-8ms)
                    _arc_env = (0.007f + 0.010f * hi_vibe) * (0.4f + 0.6f * std::abs(white));
                    _whine_drift = 2.0f;
                    _whine_phase = 0.0f;
                    _mb_tone_phase = (700.0f + static_cast<float>((_crackle_rng >> 8) & 0x3FFu) * 1.6f) * kTwoPi * (1.0f / 48000.0f);
                }
            }
            float arc_sig = 0.0f;
            if (_arc_env > 0.0001f) {
                if (_whine_drift < 0.5f) {
                    arc_sig = (_arc_sign * 0.70f + white * 0.30f) * _arc_env;
                    _arc_env *= 0.89f;
                } else if (_whine_drift < 1.5f) {
                    arc_sig = (white * 0.55f + _crackle_filter * 0.75f) * _arc_env;
                    _arc_env *= 0.992f;
                } else {
                    _whine_phase += _mb_tone_phase;
                    if (_whine_phase >= kTwoPi) _whine_phase -= kTwoPi;
                    _mb_tone_phase *= 0.9990f;
                    arc_sig = FastSin(_whine_phase) * _arc_env;
                    _arc_env *= 0.990f;
                }
            }
            rail_vibe_audio += tx_buzz + thermal + arc_sig;
        }

        // Duck idle voltage artifacts gently underneath incoming audio so they breathe in the quiet gaps
        float vibe_duck = 1.0f / (1.0f + in_env * 8.0f);
        float starve_buzz = buzz + (buzz * buzz - 0.5f) * starve * 0.50f;
        float gnd_hum_audio = (starve_buzz * 0.90f + _crackle_filter * 0.10f) * _smooth_gnd_hum + ms_audio + rail_vibe_audio * vibe_duck;

        float body_antenna_mult = 1.0f + std::min(0.5f, touched_nodes_sum * 0.5f);
        out_hum = gnd_hum_audio * body_antenna_mult;
    }

    float SmoothHum() const { return _smooth_gnd_hum; }

private:
    float _sample_rate{48000.0f};
    float _phase_inc{50.0f * kTwoPi / 48000.0f};
    float _smooth_gnd_hum{0.0f};
    float _phase{0.0f};
    uint32_t _crackle_rng{13579u};
    float _crackle_filter{0.0f};

    // Microsound state
    uint32_t _ms_timer{0};
    float    _ms_env{0.0f};
    float    _ms_decay{0.95f};
    float    _ms_phase{0.0f};
    float    _ms_freq{0.0f};
    float    _ms_pitch_sweep{0.0f};
    uint8_t  _ms_type{0};

    // Voltage-extreme self-generated artifact state (undervolt motorboating + overvolt coil whine/arcs)
    float    _mb_phase{0.0f};
    float    _mb_env{0.0f};
    float    _mb_tone_phase{0.0f};
    float    _whine_phase{0.0f};
    float    _whine_drift{0.0f};
    float    _arc_env{0.0f};
    float    _arc_sign{1.0f};
    float    _lp_hiss{0.0f};
    uint32_t _vibe_timer{18000};
};

} // namespace bends
