#ifndef PULSER_PIO_H
#define PULSER_PIO_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"

typedef struct {
    uint32_t low_ticks;
    uint32_t high_ticks;
} pulser_event_t;

enum {
    PULSER_WAIT_LOW = 0,
    PULSER_MOV_X_LOW,
    PULSER_COUNT_LOW_CHECK,
    PULSER_COUNT_LOW_DEC,
    PULSER_GOT_RISE,
    PULSER_PUSH_LOW,
    PULSER_MOV_X_HIGH,
    PULSER_COUNT_HIGH_CHECK,
    PULSER_HIGH_DONE,
    PULSER_STILL_HIGH,
    PULSER_PUSH_HIGH,
    PULSER_PROGRAM_LENGTH
};

static inline uint pulser_program_load(PIO pio, uint gpio_pin) {
    uint16_t instructions[PULSER_PROGRAM_LENGTH];

    instructions[PULSER_WAIT_LOW]         = pio_encode_wait_gpio(false, gpio_pin);
    instructions[PULSER_MOV_X_LOW]        = pio_encode_mov_not(pio_x, pio_null);
    instructions[PULSER_COUNT_LOW_CHECK]  = pio_encode_jmp_pin(PULSER_GOT_RISE);
    instructions[PULSER_COUNT_LOW_DEC]    = pio_encode_jmp_x_dec(PULSER_COUNT_LOW_CHECK);
    instructions[PULSER_GOT_RISE]         = pio_encode_mov_not(pio_isr, pio_x);
    instructions[PULSER_PUSH_LOW]         = pio_encode_push(false, true);

    instructions[PULSER_MOV_X_HIGH]       = pio_encode_mov_not(pio_x, pio_null);
    instructions[PULSER_COUNT_HIGH_CHECK] = pio_encode_jmp_pin(PULSER_STILL_HIGH);
    instructions[PULSER_HIGH_DONE]        = pio_encode_jmp(PULSER_PUSH_HIGH);
    instructions[PULSER_STILL_HIGH]       = pio_encode_jmp_x_dec(PULSER_COUNT_HIGH_CHECK);
    instructions[PULSER_PUSH_HIGH]        = pio_encode_mov_not(pio_isr, pio_x);

    const struct pio_program program = {
        .instructions = instructions,
        .length = PULSER_PROGRAM_LENGTH,
        .origin = -1,
    };

    return pio_add_program(pio, &program);
}

static inline void pulser_program_init(
    PIO pio,
    uint sm,
    uint offset,
    uint gpio_pin
) {
    pio_sm_config c = pio_get_default_sm_config();

    sm_config_set_jmp_pin(&c, gpio_pin);
    sm_config_set_wrap(&c, offset + PULSER_WAIT_LOW, offset + PULSER_PUSH_HIGH);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_NONE);

    // 96 MHz SM clock -> effective 48 MHz timing ticks
    const float target_sm_hz = 96.0f * 1000.0f * 1000.0f;
    const float clkdiv = (float)clock_get_hz(clk_sys) / target_sm_hz;
    sm_config_set_clkdiv(&c, clkdiv);

    pio_gpio_init(pio, gpio_pin);
    gpio_pull_down(gpio_pin);
    pio_sm_set_consecutive_pindirs(pio, sm, gpio_pin, 1, false);

    pio_sm_init(pio, sm, offset, &c);
    pio_sm_set_enabled(pio, sm, true);
}

static inline bool pulser_event_available(PIO pio, uint sm) {
    return pio_sm_get_rx_fifo_level(pio, sm) >= 2;
}

static inline bool pulser_get_event_nonblocking(PIO pio, uint sm, pulser_event_t *ev) {
    if (!pulser_event_available(pio, sm)) {
        return false;
    }
    ev->low_ticks = pio_sm_get(pio, sm);
    ev->high_ticks = pio_sm_get(pio, sm);
    return true;
}

static inline pulser_event_t pulser_get_event_blocking(PIO pio, uint sm) {
    pulser_event_t ev;
    ev.low_ticks = pio_sm_get_blocking(pio, sm);
    ev.high_ticks = pio_sm_get_blocking(pio, sm);
    return ev;
}

#endif