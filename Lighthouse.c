#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"

#define INPUT_PIN 15

#define NUM_BASE_STATIONS 2
#define MAX_NUM_INPUTS 1
#define MAX_SHORT_PULSES 16
#define MAX_LONG_PULSES 8

typedef uint32_t Timestamp;
typedef int32_t TimeDeltaUs;

typedef struct {
    Timestamp start_time;
    TimeDeltaUs pulse_len;
    uint8_t input_idx;
} Pulse;

typedef enum {
    FIX_NO_SIGNALS = 0,
    FIX_CYCLE_SYNCING = 1,
    FIX_CYCLE_SYNCED = 2
} FixLevel;

typedef struct {
    float angles[4];
    uint32_t updated_cycles[4];
} SensorAngles;

typedef struct {
    Timestamp time;
    FixLevel fix_level;
    uint32_t cycle_idx;
    int phase_id;
    SensorAngles sensors[MAX_NUM_INPUTS];
} SensorAnglesFrame;

typedef struct {
    Timestamp time;
    uint8_t base_station_idx;
    uint8_t bit;
    uint32_t cycle_idx;
} DataFrameBit;

typedef struct {
    DataFrameBit bits[NUM_BASE_STATIONS];
} DataFrameBitPair;

/* -------------------- constants from original logic -------------------- */

static const TimeDeltaUs min_long_pulse_len = 40;
static const TimeDeltaUs max_long_pulse_len = 300;

static const TimeDeltaUs long_pulse_starts_accepted_range = 30;
static const TimeDeltaUs long_pulse_starts[NUM_BASE_STATIONS] = {0, 410};

static const TimeDeltaUs cycle_period = 8333;
static const TimeDeltaUs angle_center_len = 4000;
static const TimeDeltaUs short_pulse_min_time = 4000 - (8333 / 3);
static const TimeDeltaUs short_pulse_max_time = 4000 + (8333 / 3);
static const TimeDeltaUs cycle_processing_point = short_pulse_max_time + 100;

enum CycleFixLevels {
    kCycleFixNone = 0,
    kCycleFixCandidate = 1,
    kCycleFixAcquired = 5,
    kCycleFixMax = 10,
};

enum PhaseFixLevels {
    kPhaseFixNone = 0,
    kPhaseFixCandidate = 1,
    kPhaseFixAcquired = 4,
    kPhaseFixFinal = 16,
};

/* -------------------- helpers -------------------- */

static inline bool within_range_of(TimeDeltaUs value, TimeDeltaUs target, TimeDeltaUs range) {
    TimeDeltaUs d = value - target;
    if (d < 0) d = -d;
    return d <= range;
}

static inline float fabsf_local(float x) {
    return x < 0 ? -x : x;
}

/* -------------------- phase classifier -------------------- */

typedef struct {
    int32_t prev_full_cycle_idx;
    uint8_t phase_history;
    int fix_level;
    int phase_shift;
    float pulse_base_len;
    DataFrameBit bits[NUM_BASE_STATIONS];
    float average_error;
} CyclePhaseClassifier;

static void cpc_reset(CyclePhaseClassifier *c) {
    c->fix_level = kPhaseFixNone;
    c->prev_full_cycle_idx = -1;
    c->phase_history = 0;
    c->phase_shift = 0;
    c->pulse_base_len = 62.5f;
    c->average_error = 0.0f;
    for (int b = 0; b < NUM_BASE_STATIONS; b++) {
        c->bits[b].base_station_idx = (uint8_t)b;
        c->bits[b].cycle_idx = 0;
        c->bits[b].bit = 0;
        c->bits[b].time = 0;
    }
}

static void cpc_init(CyclePhaseClassifier *c) {
    memset(c, 0, sizeof(*c));
    cpc_reset(c);
}

static void cpc_process_pulse_lengths(CyclePhaseClassifier *c, uint32_t cycle_idx, const TimeDeltaUs pulse_lens[NUM_BASE_STATIONS]) {
    int cur_phase_id = -1;

    if (pulse_lens[0] > 0 && pulse_lens[1] > 0) {
        int cur_more = pulse_lens[0] > pulse_lens[1];
        if ((int32_t)cycle_idx == c->prev_full_cycle_idx + 1) {
            c->phase_history = (uint8_t)((c->phase_history << 1) | cur_more);
            static const char phases[4] = {1, 2, 0, 3};
            cur_phase_id = phases[c->phase_history & 0x3];
        } else {
            c->phase_history = (uint8_t)cur_more;
        }
        c->prev_full_cycle_idx = (int32_t)cycle_idx;
    }

    if (cur_phase_id >= 0 && c->fix_level < kPhaseFixFinal) {
        if (c->fix_level == kPhaseFixNone) {
            c->fix_level = kPhaseFixCandidate;
            c->phase_shift = (cur_phase_id - (int)cycle_idx) & 0x3;
        } else {
            int expected_phase_id = ((int)cycle_idx + c->phase_shift) & 0x3;
            c->fix_level += (cur_phase_id == expected_phase_id) ? 1 : -1;
        }
    }
}

static float cpc_expected_pulse_len(CyclePhaseClassifier *c, bool skip, bool data, bool axis) {
    return c->pulse_base_len + ((skip << 2) | (data << 1) | axis) * 10.416f;
}

static int cpc_get_phase(CyclePhaseClassifier *c, uint32_t cycle_idx) {
    if (c->fix_level >= kPhaseFixAcquired) {
        return ((int)cycle_idx + c->phase_shift) & 0x3;
    }
    return -1;
}

static DataFrameBitPair cpc_get_data_bits(CyclePhaseClassifier *c, uint32_t cycle_idx, const TimeDeltaUs pulse_lens[NUM_BASE_STATIONS]) {
    int phase_id = cpc_get_phase(c, cycle_idx);

    if (phase_id >= 0) {
        for (int b = 0; b < NUM_BASE_STATIONS; b++) {
            if (pulse_lens[b] > 0) {
                bool skip = ((phase_id >> 1) != b);
                bool axis = (phase_id & 0x1) != 0;

                float mid_len = (cpc_expected_pulse_len(c, skip, true, axis) +
                                 cpc_expected_pulse_len(c, skip, false, axis)) * 0.5f;

                int pulse_len = pulse_lens[b];
                bool bit = pulse_len > mid_len;

                float error = pulse_len - cpc_expected_pulse_len(c, skip, bit, axis);
                c->pulse_base_len += error * 0.1f;
                float abs_error = fabsf_local(error);
                c->average_error = c->average_error * 0.9f + abs_error * 0.1f;

                if (abs_error < 5.0f) {
                    c->bits[b].bit = bit ? 1 : 0;
                    c->bits[b].cycle_idx = cycle_idx;
                }
            }
        }
    }

    DataFrameBitPair out;
    out.bits[0] = c->bits[0];
    out.bits[1] = c->bits[1];
    return out;
}

/* -------------------- pulse processor -------------------- */

typedef struct {
    uint32_t num_inputs;

    int cycle_fix_level;
    Timestamp cycle_start_time;
    uint32_t cycle_idx;

    Pulse cycle_long_pulses[NUM_BASE_STATIONS][MAX_LONG_PULSES];
    uint8_t cycle_long_counts[NUM_BASE_STATIONS];

    Pulse cycle_short_pulses[MAX_SHORT_PULSES];
    uint8_t cycle_short_count;

    Pulse unclassified_long_pulses[MAX_LONG_PULSES];
    uint8_t unclassified_long_count;

    CyclePhaseClassifier phase_classifier;
    SensorAnglesFrame angles_frame;

    TimeDeltaUs time_from_last_long_pulse;

    uint32_t last_print_ms;
} PulseProcessor;

static void pp_reset_cycle_pulses(PulseProcessor *pp) {
    pp->cycle_long_counts[0] = 0;
    pp->cycle_long_counts[1] = 0;
    pp->cycle_short_count = 0;
    pp->unclassified_long_count = 0;
}

static void pp_init(PulseProcessor *pp, uint32_t num_inputs) {
    memset(pp, 0, sizeof(*pp));
    pp->num_inputs = num_inputs;
    pp->cycle_fix_level = kCycleFixNone;
    pp->cycle_idx = 0;
    pp->time_from_last_long_pulse = 0;
    pp->angles_frame.phase_id = -1;
    for (int i = 0; i < MAX_NUM_INPUTS; i++) {
        for (int p = 0; p < 4; p++) {
            pp->angles_frame.sensors[i].angles[p] = 0.0f;
            pp->angles_frame.sensors[i].updated_cycles[p] = 0;
        }
    }
    cpc_init(&pp->phase_classifier);
}

static void pp_process_long_pulse(PulseProcessor *pp, const Pulse *p) {
    if (pp->cycle_fix_level == kCycleFixNone) {
        if (pp->unclassified_long_count > 0) {
            Pulse last_long_pulse = pp->unclassified_long_pulses[pp->unclassified_long_count - 1];
            pp->unclassified_long_count = 0;

            pp->time_from_last_long_pulse = (TimeDeltaUs)(p->start_time - last_long_pulse.start_time);
            if (within_range_of(pp->time_from_last_long_pulse,
                                cycle_period - long_pulse_starts[1],
                                long_pulse_starts_accepted_range)) {
                pp_reset_cycle_pulses(pp);
                pp->cycle_fix_level = kCycleFixCandidate;
                pp->cycle_start_time = p->start_time;
                pp->cycle_idx = 0;
                cpc_reset(&pp->phase_classifier);
            }
        }
    }

    bool pulse_classified = false;
    if (pp->cycle_fix_level >= kCycleFixCandidate) {
        TimeDeltaUs time_from_cycle_start = (TimeDeltaUs)(p->start_time - pp->cycle_start_time);
        for (int i = 0; i < NUM_BASE_STATIONS; i++) {
            if (within_range_of(time_from_cycle_start,
                                long_pulse_starts[i],
                                long_pulse_starts_accepted_range)) {
                if (pp->cycle_long_counts[i] < MAX_LONG_PULSES) {
                    pp->cycle_long_pulses[i][pp->cycle_long_counts[i]++] = *p;
                }
                pulse_classified = true;
                break;
            }
        }
    }

    if (!pulse_classified) {
        if (pp->unclassified_long_count < MAX_LONG_PULSES) {
            pp->unclassified_long_pulses[pp->unclassified_long_count++] = *p;
        }
    }
}

static void pp_process_short_pulse(PulseProcessor *pp, const Pulse *p) {
    if (pp->cycle_fix_level >= kCycleFixCandidate && p->input_idx < pp->num_inputs) {
        if (pp->cycle_short_count < MAX_SHORT_PULSES) {
            pp->cycle_short_pulses[pp->cycle_short_count++] = *p;
        }
    }
}

static void pp_consume(PulseProcessor *pp, const Pulse *p) {
    if (p->pulse_len >= max_long_pulse_len) {
        return;
    } else if (p->pulse_len >= min_long_pulse_len) {
        pp_process_long_pulse(pp, p);
    } else {
        pp_process_short_pulse(pp, p);
    }
}

static void pp_process_cycle_fix(PulseProcessor *pp, Timestamp cur_time) {
    (void)cur_time;

    TimeDeltaUs pulse_start_corrections[NUM_BASE_STATIONS] = {0, 0};
    TimeDeltaUs pulse_lens[NUM_BASE_STATIONS] = {0, 0};

    if (pp->cycle_long_counts[0] > 0 || pp->cycle_long_counts[1] > 0) {
        if (pp->cycle_fix_level < kCycleFixMax &&
            pp->cycle_long_counts[0] > 0 &&
            pp->cycle_long_counts[1] > 0) {
            pp->cycle_fix_level++;
        }

        for (int b = 0; b < NUM_BASE_STATIONS; b++) {
            uint32_t num_pulses = pp->cycle_long_counts[b];
            if (num_pulses > 0) {
                Timestamp expected_start_time = pp->cycle_start_time + long_pulse_starts[b];

                for (uint32_t i = 0; i < num_pulses; i++) {
                    const Pulse *pulse = &pp->cycle_long_pulses[b][i];
                    pulse_start_corrections[b] += (TimeDeltaUs)(pulse->start_time - expected_start_time);
                    pulse_lens[b] += pulse->pulse_len;
                }

                if (num_pulses > 1) {
                    pulse_start_corrections[b] /= (TimeDeltaUs)num_pulses;
                    pulse_lens[b] /= (TimeDeltaUs)num_pulses;
                }
            }
        }

        cpc_process_pulse_lengths(&pp->phase_classifier, pp->cycle_idx, pulse_lens);
        DataFrameBitPair bits = cpc_get_data_bits(&pp->phase_classifier, pp->cycle_idx, pulse_lens);
        bits.bits[0].time = pp->cycle_start_time;
        bits.bits[1].time = pp->cycle_start_time;

        int cycle_phase = cpc_get_phase(&pp->phase_classifier, pp->cycle_idx);

        if (cycle_phase >= 0) {
            Pulse *best_short = NULL;
            TimeDeltaUs best_short_timing = 0;

            uint32_t emitting_base = (uint32_t)(cycle_phase >> 1);
            Timestamp base_pulse_start = pp->cycle_start_time +
                                         long_pulse_starts[emitting_base] +
                                         pulse_start_corrections[emitting_base];

            for (uint32_t i = 0; i < pp->cycle_short_count; i++) {
                Pulse *sp = &pp->cycle_short_pulses[i];
                TimeDeltaUs pulse_timing = (TimeDeltaUs)((sp->start_time + sp->pulse_len / 2) - base_pulse_start);

                if (pulse_timing > short_pulse_min_time && pulse_timing < short_pulse_max_time) {
                    if (!best_short || best_short->pulse_len < sp->pulse_len) {
                        best_short = sp;
                        best_short_timing = pulse_timing;
                    }
                }
            }

            if (best_short) {
                SensorAngles *angles = &pp->angles_frame.sensors[0];
                angles->angles[cycle_phase] =
                    ((float)(best_short_timing - angle_center_len) / (float)cycle_period) * (float)M_PI;
                angles->updated_cycles[cycle_phase] = pp->cycle_idx;
            }
        }

        if ((to_ms_since_boot(get_absolute_time()) - pp->last_print_ms) >= 100) {
            pp->last_print_ms = to_ms_since_boot(get_absolute_time());

            float a0 = pp->angles_frame.sensors[0].angles[0];
            float a1 = pp->angles_frame.sensors[0].angles[1];
            float a2 = pp->angles_frame.sensors[0].angles[2];
            float a3 = pp->angles_frame.sensors[0].angles[3];
            int phase = cpc_get_phase(&pp->phase_classifier, pp->cycle_idx);

            printf("fix=%d, cycle=%lu, phase=%d, "
                   "B=%d, C=%d, sweep_cnt=%d, "
                   "bit0=%d, bit1=%d, "
                   "ang=[%.4f, %.4f, %.4f, %.4f]\n",
                   pp->cycle_fix_level,
                   (unsigned long)pp->cycle_idx,
                   phase,
                   pp->cycle_long_counts[0],
                   pp->cycle_long_counts[1],
                   pp->cycle_short_count,
                   bits.bits[0].bit,
                   bits.bits[1].bit,
                   a0, a1, a2, a3);
        }

    } else {
        pp->cycle_fix_level--;
    }

    pp_reset_cycle_pulses(pp);
    pp->cycle_start_time += cycle_period + pulse_start_corrections[0];
    pp->cycle_idx++;
}

static void pp_do_work(PulseProcessor *pp, Timestamp cur_time) {
    if (pp->cycle_fix_level >= kCycleFixCandidate) {
        if ((TimeDeltaUs)(cur_time - pp->cycle_start_time) > cycle_processing_point) {
            pp_process_cycle_fix(pp, cur_time);
        }
    } else {
        static uint32_t last_no_signal_ms = 0;
        uint32_t now_ms = to_ms_since_boot(get_absolute_time());
        if (now_ms - last_no_signal_ms >= 1000) {
            last_no_signal_ms = now_ms;
            printf("No signal\n");
        }
    }
}

/* -------------------- GPIO interrupt capture -------------------- */

static volatile uint32_t pulse_start_time_us = 0;
static volatile bool waiting_for_falling = false;
static PulseProcessor g_pp;

static void gpio_callback(uint gpio, uint32_t events) {
    if (gpio != INPUT_PIN) return;

    uint32_t now = time_us_32();

    if (events & GPIO_IRQ_EDGE_RISE) {
        pulse_start_time_us = now;
        waiting_for_falling = true;
    } else if ((events & GPIO_IRQ_EDGE_FALL) && waiting_for_falling) {
        Pulse p;
        p.start_time = pulse_start_time_us;
        p.pulse_len = (TimeDeltaUs)(now - pulse_start_time_us);
        p.input_idx = 0;
        pp_consume(&g_pp, &p);
        waiting_for_falling = false;
    }
}

/* -------------------- main -------------------- */

int main(void) {
    stdio_init_all();
    pp_init(&g_pp, 1);

    gpio_init(INPUT_PIN);
    gpio_set_dir(INPUT_PIN, GPIO_IN);
    gpio_pull_down(INPUT_PIN);

    gpio_set_irq_enabled_with_callback(
        INPUT_PIN,
        GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
        true,
        &gpio_callback
    );

    printf("Pico pulse processor started on GPIO %d\n", INPUT_PIN);

    while (1) {
        pp_do_work(&g_pp, time_us_32());
        tight_loop_contents();
    }

    return 0;
}