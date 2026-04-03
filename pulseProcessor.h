#pragma once

#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"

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
    Timestamp time;
    uint8_t base_station_idx;
    uint8_t bit;
    uint32_t cycle_idx;
} DataFrameBit;

typedef struct {
    int32_t prev_full_cycle_idx;
    uint8_t phase_history;
    int fix_level;
    int phase_shift;
    float pulse_base_len;
    DataFrameBit bits[NUM_BASE_STATIONS];
    float average_error;
} CyclePhaseClassifier;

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
    DataFrameBit bits[NUM_BASE_STATIONS];
} DataFrameBitPair;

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