#pragma once

#include "circuit/nodes.h"
#include "surface/frame.h"
#include "tuning/tuning.h"
#include "dsp/fast_math.h"
#include "dsp/itcm.h"
#include <cmath>
#include <algorithm>

namespace bends {

struct ActiveBridge {
    uint8_t a;
    uint8_t b;
    float   g;
};

class Contacts {
public:
    static constexpr size_t kMaxActiveBridges = 8;

    Contacts() {
        Reset();
    }

    BENDS_COLD void Reset() {
        _has_latched_snapshot = false;
        _prev_is_latched = false;
        _was_touching_in_latch = false;
        _has_latched_bridges = false;
        _num_active_bridges = 0;
        _num_active_nodes = 0;
        _alone_node = -1;
        _total_current_load = 0.0f;
        _dynamic_motion = 0.0f;
        _digital_motion_ratio = 0.0f;
        _live_touched = 0;

        for (size_t i = 0; i < kSolverNodes; ++i) {
            _pressures[i] = 0.0f;
            _latched_pressures[i] = 0.0f;
            for (size_t j = 0; j < kSolverNodes; ++j) {
                _conductance[i][j] = 0.0f;
                _latched_conductance[i][j] = 0.0f;
            }
        }
        for (size_t i = 0; i < kPhysicalNodes; ++i) {
            _live_pressures[i] = 0.0f;
            _prev_pressures[i] = 0.0f;
            _sweat_drift[i] = 0.0f;
            _pad_drift[i] = 0.0f;
            _pad_dip[i] = 0.0f;
            _pad_dip_cd[i] = 0;
        }
        _crackle_seed = 0x9E3779B9u;
        for (size_t k = 0; k < 3; ++k) {
            _crosstalk[k] = CrosstalkBridge{};
        }
    }

    // Process touch surface contacts at block rate (750 Hz)
    BENDS_COLD void Process(const ControlFrame& frame, float bend_depth = 1.0f, float starve = 0.0f, float overvolt = 0.0f, float audio_env = 0.0f) {
        float sum_p = 0.0f;
        float sum_g = 0.0f;

        bool is_latched = frame.is_latched;

        // 0. Update bio-galvanic contact mechanics:
        // Fingertip perspiration accumulation under contact pressure, slow moisture evaporation on release
        float eff_live_p[kPhysicalNodes];
        for (size_t i = 0; i < kPhysicalNodes; ++i) {
            float raw = frame.pressures[i];
            if (raw > tuning::kTouchThreshold) {
                _sweat_drift[i] += 0.0015f * (0.24f * raw - _sweat_drift[i]);
            } else {
                _sweat_drift[i] *= 0.995f;
            }
            eff_live_p[i] = std::clamp(raw + _sweat_drift[i], 0.0f, 1.0f);
        }

        // 1. Calculate live physical bridges between pairs touched simultaneously
        float live_g[kPhysicalNodes][kPhysicalNodes] = {{0.0f}};
        uint8_t live_touched = 0;
        int8_t live_alone = -1;
        float sum_touched_p = 0.0f;
        float delta_p[kPhysicalNodes];

        uint8_t touched_idx[kPhysicalNodes];
        float total_motion = 0.0f;
        float digital_motion = 0.0f;
        for (size_t i = 0; i < kPhysicalNodes; ++i) {
            float pi = eff_live_p[i];
            delta_p[i] = std::abs(pi - _prev_pressures[i]);
            _prev_pressures[i] = pi;

            _live_pressures[i] = pi;
            if (pi > tuning::kTouchThreshold) {
                touched_idx[live_touched++] = static_cast<uint8_t>(i);
                live_alone = static_cast<int8_t>(i);
                sum_touched_p += pi;
                if (delta_p[i] > 0.003f) {
                    total_motion += delta_p[i];
                    if (i == NodeClk || i == NodeDly || i == NodeRst) {
                        digital_motion += delta_p[i];
                    }
                }
            }
        }
        _live_touched = live_touched;
        _dynamic_motion = total_motion;
        _digital_motion_ratio = (total_motion > 0.001f) ? (digital_motion / total_motion) : 0.0f;

        if (live_touched >= 2) {
            const float inv_sum_touched_p = (sum_touched_p > 0.001f) ? (1.0f / sum_touched_p) : 1.0f;
            for (uint8_t ti = 0; ti < live_touched; ++ti) {
                uint8_t i = touched_idx[ti];
                float pi = eff_live_p[i];
                for (uint8_t tj = ti + 1; tj < live_touched; ++tj) {
                    uint8_t j = touched_idx[tj];
                    float pj = eff_live_p[j];
                    float p_sum = pi + pj;
                    float num = 2.0f * pi * pj;
                    float p_direct = (std::abs(pi - pj) < 0.005f) ? pi : (num / p_sum);
                    float p_star = (sum_touched_p > p_sum) ? (num * inv_sum_touched_p) : p_direct;

                    // Adjacent copper seams share a direct local bridge (single coin or finger);
                    // Non-adjacent pairs span the player's body and obey star-mesh network current division:
                    float series_p = NodeTable::IsAdjacent(i, j) ? (0.70f * p_direct + 0.30f * p_star) : p_star;

                    // Fast galvanic series curve approximation (avoids 14-cycle VFP vsqrt in 66-pair loop)
                    float eff_series = (series_p > 0.005f) ? (series_p * (1.5f - 0.5f * series_p)) : series_p;
                    float g = eff_series * NodeTable::PhysicalWeight(i, j) * bend_depth;

                    live_g[i][j] = std::min(1.0f, g);
                    live_g[j][i] = live_g[i][j];
                }
            }
        }

        // 1b. Transient-driven parasitic crosstalk between physically adjacent pads
        // Kept in separate xtalk_g / xtalk_p arrays so Latch/Lock NEVER captures random voltage crosstalk!
        float xtalk_g[kPhysicalNodes][kPhysicalNodes] = {{0.0f}};
        float xtalk_p[kPhysicalNodes] = {0.0f};
        // Clean nominal zone around center (~0.35..0.66 on VCC fader); beyond that, crosstalk
        // ramps smoothly from rare subtle hairlines into dense, wild multi-pad shorts at the ends!
        {
            const bool starve_xtalk = (starve > 0.30f);
            const bool over_xtalk = (overvolt > 0.30f);
            const float raw_i = starve_xtalk
                ? std::clamp((starve - 0.30f) / 0.70f, 0.0f, 1.0f)
                : (over_xtalk ? std::clamp((overvolt - 0.30f) / 0.70f, 0.0f, 1.0f) : 0.0f);
            const float intensity = raw_i * raw_i; // smooth quadratic ramp (0 -> 1 with zero step)

            // Only musical, non-muting pairs (never OUT/AMP/MIX/RST/VCC <-> GND)
            static constexpr uint8_t kAdjStarve[8][2] = {
                {NodeOsc, NodeFlt}, {NodeFlt, NodeAmp}, {NodeClk, NodeGnd}, {NodeDly, NodeGnd},
                {NodeDly, NodeFbk}, {NodeClk, NodeDly}, {NodeMix, NodeFlt}, {NodeOsc, NodeAmp},
            };
            // High-voltage beat-breaking delay/clock glitch pool (weighted heavily toward CLK+DLY, DLY+GND, DLY+FBK; rare CLK+RST reverse)
            static constexpr uint8_t kAdjOver[16][2] = {
                {NodeClk, NodeDly}, {NodeClk, NodeDly}, {NodeClk, NodeDly}, {NodeClk, NodeDly},
                {NodeDly, NodeGnd}, {NodeDly, NodeGnd}, {NodeDly, NodeGnd},
                {NodeDly, NodeFbk}, {NodeDly, NodeFbk}, {NodeDly, NodeFbk},
                {NodeDly, NodeVcc}, {NodeDly, NodeVcc},
                {NodeOsc, NodeDly}, {NodeOsc, NodeDly},
                {NodeClk, NodeGnd},
                {NodeClk, NodeRst},
            };

            auto next_rand = [&]() -> uint32_t {
                _crackle_seed ^= _crackle_seed << 13;
                _crackle_seed ^= _crackle_seed >> 17;
                _crackle_seed ^= _crackle_seed << 5;
                return _crackle_seed;
            };

            // Transients strongly trigger glitches, with a gentle baseline pulse so beats break up organically
            const float sig_drive = std::clamp(0.22f + audio_env * 2.8f, 0.0f, 1.0f);

            for (size_t k = 0; k < 3; ++k) {
                CrosstalkBridge& gb = _crosstalk[k];
                if (gb.active) {
                    if (intensity <= 0.001f) {
                        gb.stage = 2; // smooth release when VCC returns to neutral
                    }
                    if (gb.stage == 0) {
                        // Attack
                        gb.env += gb.rise_rate;
                        if (gb.env >= 1.0f) {
                            gb.env = 1.0f;
                            gb.stage = 1;
                        }
                    } else if (gb.stage == 1) {
                        // Hold (occasionally locks for 1-3.5s, breathing gently; may snap-disconnect on a spike)
                        gb.drift_phase += 0.011f + 0.005f * static_cast<float>(k);
                        if (gb.hold_ticks > 0) {
                            gb.hold_ticks--;
                        } else {
                            gb.stage = 2;
                        }
                    } else {
                        // Release (either gentle fade or abrupt cold-solder snap-off)
                        gb.env -= gb.fall_rate;
                        if (gb.env <= 0.0f) {
                            gb.env = 0.0f;
                            gb.active = false;
                            gb.g = 0.0f;
                        }
                    }
                    if (gb.active) {
                        float breathe = 0.86f + 0.14f * FastSin(gb.drift_phase);
                        gb.g = gb.peak_g * gb.env * breathe;
                        if (gb.g > tuning::kBridgeThreshold) {
                            xtalk_g[gb.a][gb.b] = std::max(xtalk_g[gb.a][gb.b], gb.g);
                            xtalk_g[gb.b][gb.a] = xtalk_g[gb.a][gb.b];
                            xtalk_p[gb.a] = std::max(xtalk_p[gb.a], gb.g);
                            xtalk_p[gb.b] = std::max(xtalk_p[gb.b], gb.g);
                        }
                    }
                } else if (intensity > 0.01f && sig_drive > 0.05f) {
                    if (gb.cooldown > 0) {
                        gb.cooldown--;
                    } else {
                        // Layering: voice 0 starts sparse & subtle, voice 1 opens mid-way, voice 2 near full extreme
                        if (k == 1 && raw_i < 0.55f) continue;
                        if (k == 2 && raw_i < 0.82f) continue;
                        uint32_t r = next_rand();
                        uint32_t thresh = static_cast<uint32_t>((starve_xtalk ? 1050.0f : 1650.0f) * intensity * raw_i * sig_drive);
                        if ((r & 0xFFFFFu) < thresh) {
                            uint32_t r2 = next_rand();
                            bool picked = false;
                            if (live_touched >= 1 && (r2 & 3u) != 0u) {
                                uint8_t src = touched_idx[(r2 >> 2) % live_touched];
                                uint8_t cands[8];
                                uint8_t nc = 0;
                                for (uint8_t j = 0; j < 10; ++j) {
                                    bool is_mute_gnd = (src == NodeGnd || j == NodeGnd) &&
                                                       (src == NodeRst || j == NodeRst ||
                                                        src == NodeVcc || j == NodeVcc ||
                                                        src == NodeAmp || j == NodeAmp ||
                                                        src == NodeFlt || j == NodeFlt ||
                                                        src == NodeMix || j == NodeMix ||
                                                        src == NodeOut || j == NodeOut);
                                    if (j != src && NodeTable::IsAdjacent(src, j) && !is_mute_gnd) {
                                        cands[nc++] = j;
                                    }
                                }
                                if (nc > 0) {
                                    gb.a = src;
                                    gb.b = cands[(r2 >> 5) % nc];
                                    picked = true;
                                }
                            }
                            if (!picked) {
                                if (starve_xtalk) {
                                    uint8_t idx = r2 % 8;
                                    gb.a = kAdjStarve[idx][0];
                                    gb.b = kAdjStarve[idx][1];
                                } else {
                                    uint8_t idx = r2 % 16;
                                    gb.a = kAdjOver[idx][0];
                                    gb.b = kAdjOver[idx][1];
                                }
                            }
                            uint32_t r3 = next_rand();
                            // Long holds emerge gradually as raw_i rises (rare at mild stress, ~40% at full extreme)
                            bool long_lock = (raw_i > 0.40f) && ((r3 & 7u) < static_cast<uint32_t>(raw_i * 3.5f));
                            bool snap_off = ((r3 & 0x18u) == 0u);
                            float rand_g = static_cast<float>((r2 >> 8) & 0xFFu) * (1.0f / 255.0f);
                            uint32_t cd_scale = static_cast<uint32_t>(3800.0f * (1.0f - raw_i)); // sparser near center, denser at ends
                            if (starve_xtalk) {
                                gb.peak_g = 0.09f + (0.62f * intensity) * (0.45f + 0.55f * rand_g);
                                gb.rise_rate = 1.0f / (220.0f + static_cast<float>((r2 >> 16) & 0x1FFu));
                                gb.hold_ticks = long_lock
                                    ? static_cast<uint32_t>((350.0f + 500.0f * raw_i) + static_cast<float>(r3 & 0x5FFu) * raw_i)
                                    : (60u + static_cast<uint32_t>(static_cast<float>(90u + (r3 & 0x1FFu)) * (0.35f + 0.65f * raw_i)));
                                gb.fall_rate = snap_off ? 0.08f : (1.0f / (240.0f + static_cast<float>((r2 >> 20) & 0x2FFu)));
                                gb.cooldown = 1000u + cd_scale + ((r2 >> 10) & 0x7FFu);
                            } else {
                                gb.peak_g = 0.11f + (0.68f * intensity) * (0.45f + 0.55f * rand_g);
                                gb.rise_rate = 1.0f / (35.0f + static_cast<float>((r2 >> 16) & 0x7Fu));
                                gb.hold_ticks = long_lock
                                    ? static_cast<uint32_t>((300.0f + 420.0f * raw_i) + static_cast<float>(r3 & 0x4FFu) * raw_i)
                                    : (45u + static_cast<uint32_t>(static_cast<float>(75u + (r3 & 0x17Fu)) * (0.35f + 0.65f * raw_i)));
                                gb.fall_rate = snap_off ? 0.14f : (1.0f / (110.0f + static_cast<float>((r2 >> 20) & 0x1FFu)));
                                gb.cooldown = 800u + cd_scale + ((r2 >> 10) & 0x7FFu);
                            }
                            gb.stage = 0;
                            gb.env = 0.0f;
                            gb.drift_phase = static_cast<float>(r3 & 0x3Fu) * 0.1f;
                            gb.g = 0.0f;
                            gb.active = true;
                        }
                    }
                }
            }
        }

        // Latch snapshot management
        if (is_latched && !_prev_is_latched) {
            ClearLatched();
            _has_latched_snapshot = false;
            _was_touching_in_latch = (live_touched > 0);
            if (live_touched > 0) {
                for (size_t i = 0; i < kPhysicalNodes; ++i) {
                    if (eff_live_p[i] > tuning::kTouchThreshold) {
                        _latched_pressures[i] = eff_live_p[i];
                    }
                    for (size_t j = i + 1; j < kPhysicalNodes; ++j) {
                        if ((i == NodeGnd && j == NodeVcc) || (i == NodeVcc && j == NodeGnd)) continue; // Never latch power rail short
                        if (live_g[i][j] > tuning::kBridgeThreshold) {
                            _latched_conductance[i][j] = live_g[i][j];
                            _latched_conductance[j][i] = live_g[i][j];
                        }
                    }
                }
            }
        } else if (is_latched) {
            if (!_has_latched_snapshot) {
                if (live_touched > 0) {
                    for (size_t i = 0; i < kPhysicalNodes; ++i) {
                        if (eff_live_p[i] > tuning::kTouchThreshold) {
                            _latched_pressures[i] = std::max(_latched_pressures[i], eff_live_p[i]);
                        }
                        for (size_t j = i + 1; j < kPhysicalNodes; ++j) {
                            if ((i == NodeGnd && j == NodeVcc) || (i == NodeVcc && j == NodeGnd)) continue; // Never latch power rail short
                            if (live_g[i][j] > tuning::kBridgeThreshold) {
                                float peak_g = std::max(_latched_conductance[i][j], live_g[i][j]);
                                _latched_conductance[i][j] = peak_g;
                                _latched_conductance[j][i] = peak_g;
                            }
                        }
                    }
                    _was_touching_in_latch = true;
                } else if (_was_touching_in_latch) {
                    // Lock captured snapshot on release
                    _has_latched_snapshot = true;
                    _was_touching_in_latch = false;
                }
            }
        } else {
            // Latch switch is UP / Center: momentary only
            if (_prev_is_latched) {
                ClearLatched();
            }
            _has_latched_snapshot = false;
            _was_touching_in_latch = false;
        }
        _prev_is_latched = is_latched;

        // 3a. Voltage-extreme organic modulation for held & latched pads (smooth quadratic ramp from center)
        float pad_mod[kPhysicalNodes];
        const float lo_u = (starve > 0.20f) ? std::clamp((starve - 0.20f) / 0.80f, 0.0f, 1.0f) : 0.0f;
        const float hi_u = (overvolt > 0.20f) ? std::clamp((overvolt - 0.20f) / 0.80f, 0.0f, 1.0f) : 0.0f;
        const float lo_m = lo_u * lo_u;
        const float hi_m = hi_u * hi_u;
        const float audio_push = std::clamp(audio_env * 2.2f, 0.0f, 1.0f);
        for (size_t i = 0; i < kPhysicalNodes; ++i) {
            if (lo_m > 0.001f || hi_m > 0.001f) {
                _crackle_seed ^= _crackle_seed << 13;
                _crackle_seed ^= _crackle_seed >> 17;
                _crackle_seed ^= _crackle_seed << 5;
                float rnd = static_cast<float>(static_cast<int32_t>(_crackle_seed)) * (1.0f / 2147483648.0f);

                if (lo_m > 0.001f) {
                    // Undervolted: slow woozy bias drift + occasional brief contact sputter dips
                    _pad_drift[i] = std::clamp(_pad_drift[i] * 0.992f + (rnd * 0.014f - 0.0015f) * lo_m, -0.30f, 0.16f);
                    if (_pad_dip_cd[i] > 0) {
                        _pad_dip_cd[i]--;
                    } else if (((_crackle_seed >> 8) & 0x3FFu) < static_cast<uint32_t>(2.0f + 5.0f * lo_m * (0.6f + 0.8f * audio_push))) {
                        _pad_dip[i] = -(0.28f + 0.34f * lo_m) * (0.6f + 0.4f * std::abs(rnd));
                        _pad_dip_cd[i] = 450u + ((_crackle_seed >> 18) % 1400u); // ~0.6s..2.5s breather
                    }
                    _pad_dip[i] *= 0.975f; // smooth ~55ms recovery
                    float sag = -0.10f * lo_m * audio_push;
                    pad_mod[i] = std::clamp(1.0f + _pad_drift[i] + _pad_dip[i] + sag, 0.20f, 1.12f);
                } else {
                    // Overvolted: nervous thermal flutter + occasional sharp micro-surges / twitches
                    _pad_drift[i] = std::clamp(_pad_drift[i] * 0.978f + rnd * 0.026f * hi_m, -0.22f, 0.24f);
                    if (_pad_dip_cd[i] > 0) {
                        _pad_dip_cd[i]--;
                    } else if (((_crackle_seed >> 8) & 0x3FFu) < static_cast<uint32_t>(3.0f + 7.0f * hi_m * (0.5f + 0.9f * audio_push))) {
                        float dir = ((_crackle_seed & 1u) != 0u) ? 1.0f : -1.0f;
                        _pad_dip[i] = dir * (0.22f + 0.28f * hi_m) * (0.6f + 0.4f * std::abs(rnd));
                        _pad_dip_cd[i] = 300u + ((_crackle_seed >> 18) % 1100u); // ~0.4s..1.9s breather
                    }
                    _pad_dip[i] *= 0.955f; // crisp ~30ms twitch decay
                    pad_mod[i] = std::clamp(1.0f + _pad_drift[i] + _pad_dip[i], 0.25f, 1.25f);
                }
            } else {
                _pad_drift[i] *= 0.95f;
                _pad_dip[i] *= 0.92f;
                pad_mod[i] = 1.0f;
            }
        }

        // 3. Assemble total conductance matrix and active bridge list
        _num_active_bridges = 0;
        if (!is_latched) {
            for (size_t i = 0; i < kPhysicalNodes; ++i) {
                _conductance[i][i] = 0.0f;
                for (size_t j = i + 1; j < kPhysicalNodes; ++j) {
                    float total_g = live_g[i][j];
                    if (total_g > tuning::kBridgeThreshold && !((i == NodeGnd && j == NodeVcc) || (i == NodeVcc && j == NodeGnd))) {
                        total_g = std::clamp(total_g * 0.5f * (pad_mod[i] + pad_mod[j]), 0.0f, 1.0f);
                    }
                    total_g = std::max(total_g, xtalk_g[i][j]);
                    _conductance[i][j] = total_g;
                    _conductance[j][i] = total_g;

                    if (total_g > tuning::kBridgeThreshold) {
                        if (_num_active_bridges < kMaxActiveBridges) {
                            _active_bridges[_num_active_bridges++] = {
                                static_cast<uint8_t>(i),
                                static_cast<uint8_t>(j),
                                total_g
                            };
                        }
                        sum_g += total_g;
                    }
                }
            }
        } else {
            for (size_t i = 0; i < kPhysicalNodes; ++i) {
                _conductance[i][i] = 0.0f;
                for (size_t j = i + 1; j < kPhysicalNodes; ++j) {
                    float total_g = live_g[i][j];
                    if (_has_latched_snapshot) {
                        float latched = _latched_conductance[i][j];
                        total_g = std::clamp(latched + live_g[i][j] * (1.0f - latched), 0.0f, 1.0f);
                    } else {
                        total_g = std::max(live_g[i][j], _latched_conductance[i][j]);
                    }
                    if (total_g > tuning::kBridgeThreshold && !((i == NodeGnd && j == NodeVcc) || (i == NodeVcc && j == NodeGnd))) {
                        total_g = std::clamp(total_g * 0.5f * (pad_mod[i] + pad_mod[j]), 0.0f, 1.0f);
                    }
                    total_g = std::min(1.0f, std::max(total_g, xtalk_g[i][j]));
                    _conductance[i][j] = total_g;
                    _conductance[j][i] = total_g;

                    if (total_g > tuning::kBridgeThreshold) {
                        if (_num_active_bridges < kMaxActiveBridges) {
                            _active_bridges[_num_active_bridges++] = {
                                static_cast<uint8_t>(i),
                                static_cast<uint8_t>(j),
                                total_g
                            };
                        }
                        sum_g += total_g;
                    }
                }
            }
        }

        // 4. Update effective pad pressures
        int8_t latched_alone = -1;
        uint8_t active_nodes = 0;
        for (size_t i = 0; i < kPhysicalNodes; ++i) {
            float live_p = eff_live_p[i];
            float eff_p = live_p;
            if (is_latched && _has_latched_snapshot) {
                // Properly scales live touch on top of latched baseline
                float latched = _latched_pressures[i];
                eff_p = std::clamp(latched + live_p * (1.0f - latched), 0.0f, 1.0f);
            } else if (is_latched) {
                eff_p = std::max(live_p, _latched_pressures[i]);
            }
            if (eff_p > tuning::kTouchThreshold) {
                eff_p = std::clamp(eff_p * pad_mod[i], tuning::kTouchThreshold + 0.01f, 1.0f);
            }
            eff_p = std::max(eff_p, xtalk_p[i]);
            _pressures[i] = eff_p;
            sum_p += eff_p;
            if (eff_p > tuning::kTouchThreshold) {
                active_nodes++;
                latched_alone = static_cast<int8_t>(i);
            }
        }
        _num_active_nodes = active_nodes;

        // An isolated single pad is active if:
        // 1. Exactly 1 pad is touched live
        // 2. OR a single pad was latched alone without bridges
        if (live_touched == 1) {
            _alone_node = live_alone;
        } else if (live_touched == 0 && is_latched && _num_active_bridges == 0 && active_nodes == 1) {
            _alone_node = latched_alone;
        } else {
            _alone_node = -1;
        }

        // 5. Capacitive Body Coupling for NodeBody (Node 12)
        float body_p = 0.0f;
        for (size_t i = 0; i < kPhysicalNodes; ++i) {
            float p = _pressures[i];
            if (p > tuning::kTouchThreshold) {
                float g_body = p * 0.15f * bend_depth;
                _conductance[i][NodeBody] = g_body;
                _conductance[NodeBody][i] = g_body;
                body_p += p;
            } else {
                _conductance[i][NodeBody] = 0.0f;
                _conductance[NodeBody][i] = 0.0f;
            }
        }
        // Subtle ambient air field coupling to virtual body node when hands hover near the board
        float air_body = 0.0f;
        for (size_t i = 0; i < kPhysicalNodes; ++i) {
            air_body += frame.proximities[i] * 0.035f;
        }
        if (air_body > 0.005f) {
            _crackle_seed ^= _crackle_seed << 13;
            _crackle_seed ^= _crackle_seed >> 17;
            _crackle_seed ^= _crackle_seed << 5;
            float ac_flutter = ((static_cast<float>(_crackle_seed & 0xFF) / 255.0f) * 0.12f - 0.06f) * air_body;
            air_body = std::max(0.0f, air_body + ac_flutter);
        }
        _pressures[NodeBody] = std::min(1.0f, body_p + air_body);

        // Current draw onto power supply: multi-touch draws real galvanic current through the starved supply
        _total_current_load = std::min(1.0f, sum_p * 0.16f + sum_g * 0.32f);
        _has_latched_bridges = _has_latched_snapshot;
    }

    void ClearLatched() {
        _has_latched_snapshot = false;
        _has_latched_bridges = false;
        for (size_t i = 0; i < kSolverNodes; ++i) {
            _latched_pressures[i] = 0.0f;
            for (size_t j = 0; j < kSolverNodes; ++j) {
                _latched_conductance[i][j] = 0.0f;
            }
        }
    }

    __attribute__((always_inline)) inline float Conductance(size_t i, size_t j) const {
        return _conductance[i][j];
    }

    __attribute__((always_inline)) inline float Pressure(size_t i) const {
        return _pressures[i];
    }

    float TotalCurrentLoad() const { return _total_current_load; }

    uint8_t NumActiveBridges() const { return _num_active_bridges; }
    const ActiveBridge* ActiveBridges() const { return _active_bridges; }
    uint8_t NumActiveNodes() const { return _num_active_nodes; }

    bool IsAlone(size_t i) const {
        return (_alone_node == static_cast<int8_t>(i));
    }
    int8_t AloneNode() const { return _alone_node; }

    bool HasLatched() const {
        return _has_latched_bridges;
    }

    float DynamicMotion() const { return _dynamic_motion; }
    float DigitalMotionRatio() const { return _digital_motion_ratio; }

    inline float PressureLive(size_t i) const {
        return (i < kPhysicalNodes && _live_pressures[i] > tuning::kTouchThreshold) ? _live_pressures[i] : 0.0f;
    }
    inline uint8_t LiveTouchedCount() const { return _live_touched; }
    inline bool HasLatchedSnapshot() const { return _has_latched_snapshot; }
    inline float LatchedPressure(size_t i) const { return (i < kPhysicalNodes) ? _latched_pressures[i] : 0.0f; }
    inline float CrosstalkActivity() const {
        float max_g = 0.0f;
        for (size_t k = 0; k < 3; ++k) {
            if (_crosstalk[k].active && _crosstalk[k].g > max_g) max_g = _crosstalk[k].g;
        }
        return max_g;
    }

private:
    bool _has_latched_bridges{false};
    float _pressures[kSolverNodes]{0.0f};
    float _latched_pressures[kSolverNodes]{0.0f};
    float _live_pressures[kPhysicalNodes]{0.0f};
    float _conductance[kSolverNodes][kSolverNodes]{{0.0f}};
    float _latched_conductance[kSolverNodes][kSolverNodes]{{0.0f}};

    ActiveBridge _active_bridges[kMaxActiveBridges];
    uint8_t      _num_active_bridges{0};
    uint8_t      _num_active_nodes{0};
    uint8_t      _live_touched{0};
    int8_t       _alone_node{-1};
    float        _total_current_load{0.0f};
    float        _dynamic_motion{0.0f};
    float        _digital_motion_ratio{0.0f};

    bool     _has_latched_snapshot{false};
    bool     _prev_is_latched{false};
    bool     _was_touching_in_latch{false};

    float    _prev_pressures[kPhysicalNodes]{0.0f};
    float    _sweat_drift[kPhysicalNodes]{0.0f};
    float    _pad_drift[kPhysicalNodes]{0.0f};
    float    _pad_dip[kPhysicalNodes]{0.0f};
    uint16_t _pad_dip_cd[kPhysicalNodes]{0};
    uint32_t _crackle_seed{0x9E3779B9u};

    struct CrosstalkBridge {
        bool     active{false};
        uint8_t  stage{0}; // 0=attack, 1=hold, 2=release
        uint8_t  a{0};
        uint8_t  b{0};
        float    env{0.0f};
        float    drift_phase{0.0f};
        float    rise_rate{0.005f};
        float    fall_rate{0.005f};
        float    peak_g{0.0f};
        float    g{0.0f};
        uint32_t hold_ticks{0};
        uint32_t cooldown{0};
    };
    CrosstalkBridge _crosstalk[3];
};

} // namespace bends
