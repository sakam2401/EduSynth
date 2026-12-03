#ifndef DAC_H
#define DAC_H

#include <stdint.h>
#include "pins.h"

// The I2C bus is multiplexed to the DACs. Mux output select (SEL_2:SEL_1:SEL_0):
//   A0 (000) = filter resonance
//   A3 (011) = filter cutoff
//   A5 (101) = VCA level
#define DAC_MUX_RESONANCE 0
#define DAC_MUX_CUTOFF    3
#define DAC_MUX_VCA       5

// Give up on an I2C transfer after this long (a 2-byte write takes ~0.3 ms at 100 kHz)
#define DAC_I2C_TIMEOUT_US 5000

// MCP4706 command byte: 000 = write volatile DAC register, remaining bits unused
#define DAC_CMD_WRITE_DAC 0x00

// Select a mux output, write one 8-bit value, deselect.
// Returns 0 on success, 1 if the device did not ACK.
static int dac_write(uint8_t mux, uint8_t value){ 
	gpio_put_masked((1u << DAC_SEL_0) | (1u << DAC_SEL_1) | (1u << DAC_SEL_2),
			(((uint32_t)mux >> 0 & 1) << DAC_SEL_0) |
			(((uint32_t)mux >> 1 & 1) << DAC_SEL_1) |
			(((uint32_t)mux >> 2 & 1) << DAC_SEL_2));
	gpio_put(DAC_ENABLE, 0);
	//TODO: Verify MCP4706 data format against the datasheet
	uint8_t buf[2] = { DAC_CMD_WRITE_DAC, value };
	// Timed write: a stuck bus returns an error instead of hanging forever
	int ret = i2c_write_timeout_us(DAC_I2C, DAC_ADDRESS, buf, sizeof(buf), false, DAC_I2C_TIMEOUT_US);
	//gpio_put(DAC_ENABLE, 1);
	if (ret < 0) return 1; // Negative value when there's an error
	return 0;
}

static int write_filter_cutoff(uint8_t value){
	return dac_write(DAC_MUX_CUTOFF, value);
}

static int write_filter_resonance(uint8_t value){
	return dac_write(DAC_MUX_RESONANCE, value);
}

static int write_vca_level(uint8_t value){
	return dac_write(DAC_MUX_VCA, value);
}

#endif

