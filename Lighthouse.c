#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "pulser.pio.h"

typedef struct {
    uint32_t sync_a_ticks;
    uint32_t sync_b_ticks;
    uint32_t short_pulse_time_ticks;
} lighthouse_frame_t;

typedef enum {
    DECODER_SEARCHING = 0,
    DECODER_HAVE_AB,
    DECODER_LOCKED
} decoder_status_t;

typedef struct {
    uint64_t start_ticks;
    uint32_t width_ticks;
    bool valid;
} pulse_info_t;

typedef struct {
    decoder_status_t status;

    uint64_t timeline_ticks;
    uint64_t pulse_count;
    uint64_t frame_count;

    pulse_info_t last_wide;
    bool have_ab_candidate;

    uint64_t cand_a_start;
    uint32_t cand_a_width;
    uint64_t cand_b_start;
    uint32_t cand_b_width;

    lighthouse_frame_t last_frame;
    uint64_t last_frame_wall_us;

    uint32_t last_low_ticks;
    uint32_t last_high_ticks;
} lighthouse_decoder_t;

static inline float ticks_to_us(uint32_t ticks) {
    return (float)ticks / 48.0f;
}

static inline bool in_range_u32(uint32_t v, uint32_t lo, uint32_t hi) {
    return (v >= lo) && (v <= hi);
}

// Pulse classification windows in 48 MHz ticks
enum {
    WIDE_MIN_TICKS  = 3000,
    WIDE_MAX_TICKS  = 6500,

    // ~10 us nominal short pulse, allow generous margin
    SHORT_MIN_TICKS = 150,
    SHORT_MAX_TICKS = 1200,

    // Sync B begins about 400 us after Sync A begins
    AB_DELTA_MIN_TICKS = 16000,   // ~333 us
    AB_DELTA_MAX_TICKS = 23000,   // ~479 us

    // Short pulse occurs 1222..6777 us after A
    SHORT_FROM_A_MIN_TICKS = 1222 * 48,
    SHORT_FROM_A_MAX_TICKS = 6777 * 48,

    // Lock considered stale if no full frame has decoded recently
    LOCK_STALE_US = 50000
};

static inline bool is_wide_pulse(uint32_t high_ticks) {
    return in_range_u32(high_ticks, WIDE_MIN_TICKS, WIDE_MAX_TICKS);
}

static inline bool is_short_pulse(uint32_t high_ticks) {
    return in_range_u32(high_ticks, SHORT_MIN_TICKS, SHORT_MAX_TICKS);
}

static void lighthouse_decoder_init(lighthouse_decoder_t *d) {
    *d = (lighthouse_decoder_t){0};
    d->status = DECODER_SEARCHING;
}

static void lighthouse_decoder_note_stale(lighthouse_decoder_t *d, uint64_t now_us) {
    if (d->status == DECODER_LOCKED) {
        if ((now_us - d->last_frame_wall_us) > LOCK_STALE_US) {
            d->status = d->have_ab_candidate ? DECODER_HAVE_AB : DECODER_SEARCHING;
        }
    }
}

static bool lighthouse_decoder_process_event(
    lighthouse_decoder_t *d,
    const pulser_event_t *ev,
    lighthouse_frame_t *out_frame
) {
    const uint64_t pulse_start = d->timeline_ticks + ev->low_ticks;
    const uint64_t pulse_end   = pulse_start + ev->high_ticks;

    d->timeline_ticks = pulse_end;
    d->pulse_count++;
    d->last_low_ticks = ev->low_ticks;
    d->last_high_ticks = ev->high_ticks;

    const bool wide  = is_wide_pulse(ev->high_ticks);
    const bool shortp = is_short_pulse(ev->high_ticks);

    // Expire old A/B candidate if we are already beyond the valid short window.
    if (d->have_ab_candidate) {
        uint64_t age_from_a = pulse_start - d->cand_a_start;
        if (age_from_a > (uint64_t)SHORT_FROM_A_MAX_TICKS + 5000u) {
            d->have_ab_candidate = false;
            d->status = DECODER_SEARCHING;
        }
    }

    // Detect A/B by finding two consecutive wide pulses whose START times differ by ~400 us.
    if (wide) {
        if (d->last_wide.valid) {
            uint64_t delta_starts = pulse_start - d->last_wide.start_ticks;
            if (delta_starts >= AB_DELTA_MIN_TICKS && delta_starts <= AB_DELTA_MAX_TICKS) {
                d->cand_a_start = d->last_wide.start_ticks;
                d->cand_a_width = d->last_wide.width_ticks;
                d->cand_b_start = pulse_start;
                d->cand_b_width = ev->high_ticks;
                d->have_ab_candidate = true;
                d->status = DECODER_HAVE_AB;
            }
        }

        d->last_wide.start_ticks = pulse_start;
        d->last_wide.width_ticks = ev->high_ticks;
        d->last_wide.valid = true;
    }

    // Once A/B are known, the next valid short pulse in the allowed window completes the frame.
    if (d->have_ab_candidate && shortp) {
        uint64_t short_from_a = pulse_start - d->cand_a_start;
        if (short_from_a >= SHORT_FROM_A_MIN_TICKS &&
            short_from_a <= SHORT_FROM_A_MAX_TICKS) {

            d->last_frame.sync_a_ticks = d->cand_a_width;
            d->last_frame.sync_b_ticks = d->cand_b_width;
            d->last_frame.short_pulse_time_ticks = (uint32_t)short_from_a;

            d->frame_count++;
            d->last_frame_wall_us = time_us_64();
            d->status = DECODER_LOCKED;
            d->have_ab_candidate = false;

            if (out_frame) {
                *out_frame = d->last_frame;
            }
            return true;
        }
    }

    return false;
}

static const char *status_name(decoder_status_t st) {
    switch (st) {
        case DECODER_SEARCHING: return "SEARCHING";
        case DECODER_HAVE_AB:   return "HAVE_AB";
        case DECODER_LOCKED:    return "LOCKED";
        default:                return "UNKNOWN";
    }
}

static void print_status(const lighthouse_decoder_t *d) {
    printf("[status] %s  pulses=%llu  frames=%llu",
           status_name(d->status),
           d->pulse_count,
           d->frame_count);

    if (d->status == DECODER_HAVE_AB) {
        uint32_t a_to_b = (uint32_t)(d->cand_b_start - d->cand_a_start);
        printf("  candidate: A=%lu ticks (%.2f us), B=%lu ticks (%.2f us), A->B=%lu ticks (%.2f us)",
               d->cand_a_width, ticks_to_us(d->cand_a_width),
               d->cand_b_width, ticks_to_us(d->cand_b_width),
               a_to_b, ticks_to_us(a_to_b));
    } else if (d->status == DECODER_LOCKED) {
        uint64_t age_us = time_us_64() - d->last_frame_wall_us;
        printf("  data: A=%lu ticks (%.2f us), B=%lu ticks (%.2f us), short=%lu ticks (%.2f us), age=%llu us",
               d->last_frame.sync_a_ticks, ticks_to_us(d->last_frame.sync_a_ticks),
               d->last_frame.sync_b_ticks, ticks_to_us(d->last_frame.sync_b_ticks),
               d->last_frame.short_pulse_time_ticks, ticks_to_us(d->last_frame.short_pulse_time_ticks),
               age_us);
    } else {
        printf("  last pulse: low=%lu ticks (%.2f us), high=%lu ticks (%.2f us)",
               d->last_low_ticks, ticks_to_us(d->last_low_ticks),
               d->last_high_ticks, ticks_to_us(d->last_high_ticks));
    }

    printf("\n");
}

int main(void) {
    stdio_init_all();
    sleep_ms(1500);

    const uint gpio_in = 15;
    PIO pio = pio0;
    const uint sm = 0;

    uint offset = pulser_program_load(pio, gpio_in);
    pulser_program_init(pio, sm, offset, gpio_in);

    lighthouse_decoder_t decoder;
    lighthouse_decoder_init(&decoder);

    uint64_t next_status_us = time_us_64() + 500000;

    printf("Lighthouse decoder on GPIO %u\n", gpio_in);
    printf("Units: 48 MHz ticks (1 tick = 20.833 ns)\n");

    while (true) {
        pulser_event_t ev;
        while (pulser_get_event_nonblocking(pio, sm, &ev)) {
            lighthouse_frame_t frame;
            if (lighthouse_decoder_process_event(&decoder, &ev, &frame)) {
                printf("[frame] A=%lu ticks (%.2f us), B=%lu ticks (%.2f us), short=%lu ticks (%.2f us)\n",
                       frame.sync_a_ticks, ticks_to_us(frame.sync_a_ticks),
                       frame.sync_b_ticks, ticks_to_us(frame.sync_b_ticks),
                       frame.short_pulse_time_ticks, ticks_to_us(frame.short_pulse_time_ticks));
            }
        }

        uint64_t now_us = time_us_64();
        lighthouse_decoder_note_stale(&decoder, now_us);

        if (now_us >= next_status_us) {
            print_status(&decoder);
            next_status_us = now_us + 500000;
        }

        tight_loop_contents();
    }

    return 0;
}