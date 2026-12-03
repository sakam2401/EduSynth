// reference for PIO stuff: https://deepwiki.com/raspberrypi/pico-examples/3-programmable-io-(pio)

#ifndef DCO_H
#define DCO_H

#include "pins.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"

#include <stdint.h>

// ANALOGUE VALUES (as fitted) ===================
#define R101 4.7e3f
#define R104 100e3f
#define R106 100e3f
#define R110 10e3f // 10k resistor used in actual circuit (I think) (8.2k is used in LTSpice sim)
#define C106 10e-9f // integrator cap
#define V_IO 3.3f // GPIO HIGH level
#define V_PEAK 3.6f // ramp peak: 2 * 12 V * R116 / R117 (36k, 240k fitted)
// ===============================================
#define K_SLOPE ((R110 * C106 * V_PEAK) / ((R106 / (R101 + R104)) * V_IO)) // duty = K_SLOPE / t_ramp makes the ramp peak at V_PEAK at any frequency.
#define RESET_PULSE_US 3.0f // reset pulse width
#define PWM_TOP 16383 // 150 MHz (MASTER CLOCK from rp) / 16384 = 9.16 kHz
#define F_MIN_HZ 8.0f
#define F_MAX_HZ 12000.0f // from testing -> the amplitude does NOT scale properly after around 12kHz

// we could omit these should the centering resistors do their job
#define CAL_GAIN 1.0f
#define CAL_OFFSET 0.0f

// PIO reset 
static const uint16_t ramp_reset_code[] = {0x9098, 0xb027, 0x1020, 0xb046, 0x1084, 0x0045};

static const pio_program_t ramp_reset_program = {
    .instructions = ramp_reset_code,
    .length = 6,
    .origin = -1,
    .pio_version = 1,
#if PICO_PIO_VERSION > 0
    .used_gpio_ranges = 0,
#endif
};

// STATE BELOW =================

static PIO dco_pio;
static uint dco_sm;
static uint dco_slice;
static uint dco_chan;
static float dco_fsys; // system clock, Hz
static uint32_t dco_hi_cycles; // reset pulse length, clock cycles


// SETUP DCO BELOW =====================
// Purpose: Sets up the PIO (RAMP_RESET) and PWM (RAMP_CONTROL); starts silent.
// Inputs: none.
// Outputs: 0 on success, 1 if no PIO state machine is free.
int setup_dco(void)
{
    dco_fsys = (float)clock_get_hz(clk_sys);
    dco_hi_cycles = (uint32_t)(RESET_PULSE_US * 1e-6f * dco_fsys + 0.5f);

    // RAMP_RESET BELOW -> grabs a PIO state machine for GPIO 37.
    uint offset;
    if (!pio_claim_free_sm_and_add_program_for_gpio_range(&ramp_reset_program, &dco_pio, &dco_sm, &offset, RAMP_RESET, 1, true)) {
        return 1;
    }

    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, offset + 0, offset + 5);
    sm_config_set_sideset(&c, 1, false, false); // 1 side-set pin
    sm_config_set_sideset_pins(&c, RAMP_RESET);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TXGET); // RX FIFO = mailbox

    pio_gpio_init(dco_pio, RAMP_RESET);
    pio_sm_set_consecutive_pindirs(dco_pio, dco_sm, RAMP_RESET, 1, true);
    pio_sm_init(dco_pio, dco_sm, offset, &c);

    dco_pio->rxf_putget[dco_sm][0] = 0; // start in reset (silent)

    pio_sm_put(dco_pio, dco_sm, dco_hi_cycles - 5); // reset length into ISR
    pio_sm_exec(dco_pio, dco_sm, pio_encode_pull(false, false));
    pio_sm_exec(dco_pio, dco_sm, pio_encode_mov(pio_isr, pio_osr));
    pio_sm_set_enabled(dco_pio, dco_sm, true);

    // RAMP_CONTROL BELOW -> PWM slice 11, channel B =====================================================
    gpio_set_function(RAMP_CONTROL, GPIO_FUNC_PWM);
    dco_slice = pwm_gpio_to_slice_num(RAMP_CONTROL);
    dco_chan = pwm_gpio_to_channel(RAMP_CONTROL);

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_wrap(&cfg, PWM_TOP);
    pwm_config_set_clkdiv_int(&cfg, 1);
    pwm_init(dco_slice, &cfg, true);
    pwm_set_chan_level(dco_slice, dco_chan, 0);

    return 0;
}

// Purpose: Sets the oscillator frequency (period and matching slope).
// Inputs: hz = frequency in Hz, clamped to F_MIN_HZ .. F_MAX_HZ.
// Outputs: none.
static void dco_set_frequency(float hz)
{
    if (!(hz >= F_MIN_HZ)) {
        hz = F_MIN_HZ; // also catches NaN
    }
    if (hz > F_MAX_HZ) {
        hz = F_MAX_HZ;
    }    

    uint32_t period = (uint32_t)(dco_fsys / hz + 0.5f); // clock cycles
    if (period < dco_hi_cycles + 2) period = dco_hi_cycles + 2;

    // slope: the ramp rises for the period minus the reset pulse.
    float t_ramp = (float)(period - dco_hi_cycles) / dco_fsys;
    float duty = CAL_GAIN * K_SLOPE / t_ramp + CAL_OFFSET;

    if (duty < 0.0f) {
        duty = 0.0f;
    } 
    if (duty > 1.0f) {
        duty = 1.0f;
    }

    pwm_set_chan_level(dco_slice, dco_chan, (uint16_t)(duty * (PWM_TOP + 1) + 0.5f));

    // period: PIO picks it up at start of its next cycle.
    dco_pio->rxf_putget[dco_sm][0] = period - dco_hi_cycles - 1; // period = hi + low + 1
}

#endif