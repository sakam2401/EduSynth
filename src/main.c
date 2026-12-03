// jonah-written includes
#include "pins.h"
#include "analog.h"
// patching.h left out for validation because PATCH_TOGGLE IRQ and motor loop would conflict with the button handling and the ADSR pots below
#include "display.h"
#include "dac.h"
#include "dco.h"
#include "envgen.h"
 
volatile int g_settings[NUM_SETTINGS];
volatile int patch_num;
volatile int motor_num;

#define TICK_US 1000 // loop period (main)
#define BUTTON_STABLE_MS 20 
#define GATE_RAMP_MS 2.0f // GATE mode on/off ramp (a step would click)
#define KEY_CENTER_NOTE 60
#define MIDDLE_C 60 // middle C -> 261.63 Hz
#define MAX_HELD 16 // like on the DX7, we have notes remembered for last-note priority (monophony things)

#define VCA_TEST_MS 0 // actual
// #define VCA_TEST_MS 15000 =============== for joe testing
//#define VCA_TEST_CODE 128
#define CUTOFF_CODE_MAX 11 // review math for resistor network, and if implemented maybe this can change

enum { WAVE_NONE, WAVE_PULSE, WAVE_SAW, WAVE_BOTH };
enum { BTN_UP, BTN_DOWN, BTN_SAVE, BTN_TOGGLE, NUM_BTNS };

static const uint btn_pins[NUM_BTNS] = {PATCH_UP, PATCH_DOWN, PATCH_SAVE, PATCH_TOGGLE};
static bool btn_held[NUM_BTNS];
static uint8_t btn_count[NUM_BTNS];

// version 2 implementation
static const int octave_shift[] = {-12, 0, 24, 36, 48}; // for 40Hz <-> 10kHz stretch
#define OCTAVE_MIN (-1)
#define OCTAVE_MAX (OCTAVE_MIN + (int)(sizeof(octave_shift) / sizeof(octave_shift[0])) - 1)

static int wave = WAVE_NONE;
static bool vca_gate = false; // false = ENV mode ; true = GATE mode (we boot with ENV mode EN)
static float gate_level = 0.0f;
static int octave = 0; // -1 ... + 3 ================== -1, 0 or +1 // from version 1
static int num_held = 0;
static uint8_t held[MAX_HELD]; // held notes, most recent last
static uint32_t tick_ms = 0;

// function declarations
int setup(void);
int setup_pins(void);
void midi_task(void); // for midi.c

int setup(void) {
	if (setup_pins()) {
		return 1;
	}
	if (setup_dco()) {
		return 2;
	}
	if (setup_display()) {
		return 3;
	} 
	if (setup_analog()) {
		return 4;
	}

	gpio_put(MOTOR_ENABLE, 1); // motor muxes off (not used yet)
	write_vca_level(255); // vca closed
	write_filter_resonance(0);
	write_filter_cutoff(0); // V_f = 0 V: highest cutoff available
	dco_set_frequency(261.63f); // middle C until the first note (OSC_OUT test)
	return 0;
}

// Purpose: Sets the DCO to most recently held note, with the octave shift.
// Inputs: none (reads held[] and octave).
// Outputs: none. Keeps the last pitch when no note is held.
static void update_pitch(void) {
	if (num_held == 0) {
		return;
	} 

	int n = held[num_held - 1] - KEY_CENTER_NOTE + MIDDLE_C + octave_shift[octave + 1];
	dco_set_frequency(440.0f * powf(2.0f, (n - 69) / 12.0f)); // A4 = note 69 = 440 Hz
}

// Purpose: Removes a note from the held list.
// Inputs: note = MIDI note number.
// Outputs: none.
static void remove_note(uint8_t note) {
	for (int i = 0; i < num_held; i++) {
		if (held[i] == note) {

			for (int j = i; j < num_held - 1; j++) {
				held[j] = held[j + 1];
			}
			num_held--;

			return;
		}
	}
}

// Purpose: MIDI Note On (called from midi.c). New note takes over.
// Inputs: note = MIDI note number.
// Outputs: none (sets pitch, retriggers the envelope).
void handle_note_on(uint8_t note) {
	remove_note(note);
	if (num_held == MAX_HELD) {
		remove_note(held[0]); // full: drop the oldest
	} 
	held[num_held++] = note;
	update_pitch();
	envgen_gate_on();
}

// Purpose: MIDI Note Off (called from midi.c).
// Inputs: note = MIDI note number.
// Outputs: none (falls back to the previous held note, or releases).
void handle_note_off(uint8_t note) {
	remove_note(note);

	if (num_held == 0) {
		envgen_gate_off();
	}
	else {
		update_pitch(); // no retrigger -> ADD THIS TO MEET STRETCH GOAL
	}
}

// Purpose: Switches U103 to one of the four waveform states.
// Inputs: w = WAVE_NONE, WAVE_PULSE, WAVE_SAW or WAVE_BOTH.
// Outputs: none (RAMP_SEL and PULSE_SEL also light D101 and D102).
static void set_wave(int w) {
	wave = w;
	gpio_put(PULSE_SEL, (w == WAVE_PULSE || w == WAVE_BOTH));
	gpio_put(RAMP_SEL, (w == WAVE_SAW || w == WAVE_BOTH));
}

// Purpose: Debounces the buttons (active low).
// Inputs: none. Called every tick.
// Outputs: none (updates btn_held).
static void read_buttons(void){
	for (int i = 0; i < NUM_BTNS; i++) {
		bool raw; 
		
		raw = !gpio_get(btn_pins[i]);

		if (raw == btn_held[i]) {
			btn_count[i] = 0;
		} 
		else if (++btn_count[i] >= BUTTON_STABLE_MS) {
			btn_held[i] = raw;
			btn_count[i] = 0;
		}
	}
}

// Purpose: waveform EN, env/gate mode EN, oct +/-.
// Inputs: none (reads btn_held).
// Outputs: none.
static void handle_buttons(void){
	static bool toggle_prev = false;
	static bool combo_prev = false;
	static bool up_prev = false;
	static bool down_prev = false;
	static bool combo_used = false; // TOGGLE was part of the combo this press

	bool toggle = btn_held[BTN_TOGGLE];
	bool combo = toggle && btn_held[BTN_SAVE];
	bool up = btn_held[BTN_UP];
	bool down = btn_held[BTN_DOWN];

	// patch toggle + save
	if (combo && !combo_prev) {
		vca_gate = !vca_gate;
		combo_used = true;
		gpio_put(DEBUG_1, vca_gate);
	}

	// toggle released: next waveform, unless TOGGLE was used in the combo // CHANGE THIS ON REV2 WHEN WE HAVE MORE BUTTONS
	if (toggle_prev && !toggle) {
		if (!combo_used) {
			set_wave((wave + 1) % 4);
		} 
		combo_used = false;
	}

	// UP / DOWN pressed: octave up / down, held note follows right away
	if (up && !up_prev && octave < OCTAVE_MAX) {
		octave++;
		update_pitch();
	}
	if (down && !down_prev && octave > OCTAVE_MIN) {
		octave--;
		update_pitch();
	}

	// for testing: repurpose D2 as octave LED: off = default, on = OCT+1, blinking = OCT-1
	bool oct_led;
	switch (octave) {
		case -1: oct_led = (tick_ms & 256) != 0; break;
		case 1: oct_led = true; break;
		case 2: oct_led = (tick_ms & 64) != 0; break;
		case 3: oct_led = (tick_ms & 32) != 0; break;
		default: oct_led = false; break;
	}

	gpio_put(DEBUG_3, oct_led);
	gpio_put(DEBUG_0, num_held > 0);

	toggle_prev = toggle;
	combo_prev = combo;
	up_prev = up;
	down_prev = down;
}

// Purpose: set the filter cutoff from the CUTOFF pot plus FILT ENV AMT x envelope and the resonance from its pot.
// Inputs: e = envelope level, 0.0 to 1.0 (the same envelope as the vca).
// Outputs: none (writes the cutoff and resonance DACs only when their codes change).

//ensure that in hardware, potentiometers inputs are not floating
static void update_vcf(float e) {
	static int last_cut = -1;
	static int last_res = -1;

	float x = g_settings[SETTING_CUTOFF] / (float)SETTING_MAX + (g_settings[SETTING_ENV_AMT] / (float)SETTING_MAX) * e; // Position in the cutoff sweep: 0 = lowest cutoff, 1 = highest
	if (x > 1.0f) {
		x = 1.0f;
	}

	int cut = (int)(CUTOFF_CODE_MAX * (1.0f - x) + 0.5f); // FREQ_CTRL is -19 mV/oct: a higher code (voltage) gives a lower cutoff
	int res = (int)(g_settings[SETTING_RESONANCE] / (float)SETTING_MAX * 255.0f + 0.5f); // Q_CTRL takes current

	if (cut != last_cut) {
		write_filter_cutoff((uint8_t)cut);
		last_cut = cut;
	}
	if (res != last_res) {
		write_filter_resonance((uint8_t)res);
		last_res = res;
	}
}

// Purpose: runs the ADSR (or gate) and writes the VCA DAC.
// Inputs: none (reads the ADSR pots from g_settings).
// Outputs: none.
static void update_vca(void) {
	envgen_set_pots(g_settings[SETTING_ATTACK] / (float)SETTING_MAX, g_settings[SETTING_DECAY] / (float)SETTING_MAX, g_settings[SETTING_SUSTAIN] / (float)SETTING_MAX, g_settings[SETTING_RELEASE] / (float)SETTING_MAX);

	float e = envgen_update(TICK_US * 1e-6f);
	update_vcf(e); // filter follows the envelope in ENV or GATE mode

	float step = (TICK_US * 1e-3f) / GATE_RAMP_MS;
	float target = (num_held > 0) ? 1.0f : 0.0f;

	if (gate_level < target) {
		gate_level = fminf(gate_level + step, target);
	} 
	if (gate_level > target) {
		gate_level = fmaxf(gate_level - step, target);
	}

	float g = vca_gate ? gate_level : e;
	uint8_t code = 255; // closed
	if (g > 1e-5f) {
		float c = -51.2f * log10f(g) + 0.5f;
		code = (c >= 255.0f) ? 255 : (uint8_t)c; // clamp: 256 would wrap to 0 (open)
	}
	/*
	if (tick_ms <= VCA_TEST_MS) {
		code = VCA_TEST_CODE; // VCA DAC test after reset
	}
	*/

	write_vca_level(code);
}

// ============== MAIN FUNCTION BELOW ==============
int main(void) {

	// blink an LED code
	// end of blink LED code

	int error = setup();
	if (error) {
		return error;
	}

	absolute_time_t next = get_absolute_time();
	for (;;) { 
		next = delayed_by_us(next, TICK_US);
		tick_ms++;
		midi_task();
		read_buttons();
		handle_buttons();
		update_vca();
		sleep_until(next);
	}


	return 0;
}