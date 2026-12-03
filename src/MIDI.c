#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
 
#define MIDI_UART uart0 // should be same as in pins.h
#define MIDI_CHANNEL (-1) // set to -1 for OMNI mode
 
// user-facing 
void handle_note_on(uint8_t note);
void handle_note_off(uint8_t note);

static void note_on(uint8_t chan, uint8_t note, uint8_t vel)
{
    (void)chan; (void)vel; // omni, velocity not used
    handle_note_on(note);
}
 
static void note_off(uint8_t chan, uint8_t note, uint8_t vel)
{
    (void)chan; (void)vel;
    handle_note_off(note);
}
 
// ring buffer
// Size must be a power of two so the mask wraps correctly.
 
#define RB_SIZE 256
#define RB_MASK (RB_SIZE - 1)
 
static volatile uint8_t rb_buf[RB_SIZE];
static volatile uint16_t rb_head = 0; // written by ISR
static volatile uint16_t rb_tail = 0; // written by main loop
 
static inline bool rb_pop(uint8_t *out)
{
    if (rb_tail == rb_head) {
        return false;
    }

    *out = rb_buf[rb_tail];
    rb_tail = (rb_tail + 1) & RB_MASK;
    return true;
}
 
// ---------------------------------------------------------------- ISR
 
void midi_uart_irq(void) // installed by setup_pins()
{
    while (uart_is_readable(MIDI_UART)) {
        uint8_t b = (uint8_t)uart_get_hw(MIDI_UART)->dr;
        uint16_t next = (rb_head + 1) & RB_MASK;
        if (next != rb_tail) {
            rb_buf[rb_head] = b;
            rb_head = next;
        }
        // byte is dropped rather than overwriting unread data.
    }
}
 
// --------------------------------------------------------------- parser
//
// Handles:
//   running status           (status byte omitted on repeated messages)
//   Note On with velocity 0  (treated as Note Off, per the spec)
//   real-time bytes F8..FF   (may appear mid-message, ignored here)
//   system common F1..F7     (cancels running status)
//   SysEx F0..F7             (skipped)
 
static uint8_t  p_status = 0;   // current running status byte, 0 = none
static uint8_t  p_data[2];
static uint8_t  p_count = 0;   // data bytes collected so far
static uint8_t  p_expect = 0;   // data bytes this message needs
static bool     p_in_sysex = false;
 
static uint8_t data_bytes_for(uint8_t status)
{
    switch (status & 0xF0) {
        case 0x80:  // Note Off
        case 0x90:  // Note On
        case 0xA0:  // Poly Aftertouch
        case 0xB0:  // Control Change
        case 0xE0:  // Pitch Bend
            return 2;
        case 0xC0:  // Program Change
        case 0xD0:  // Channel Aftertouch
            return 1;
        default:
            return 0;
    }
}
 
static void dispatch(void)
{
    uint8_t type = p_status & 0xF0;
    uint8_t chan = p_status & 0x0F;
 
    if (MIDI_CHANNEL >= 0 && chan != (uint8_t)MIDI_CHANNEL) return;
 
    if (type == 0x90) {
        if (p_data[1] == 0) note_off(chan, p_data[0], 0);
        else                note_on(chan, p_data[0], p_data[1]);
    } else if (type == 0x80) {
        note_off(chan, p_data[0], p_data[1]);
    }
}
 
static void midi_parse_byte(uint8_t b)
{
    
    if (b >= 0xF8) {
        return;
    }
    
 
    if (b & 0x80) { // header/status byte
        if (b == 0xF7) {       
            p_in_sysex = false;
            return;
        }
        if (b == 0xF0) { // end of sysex
            p_in_sysex = true;
            p_status = 0;
            p_count = 0;
            return;
        }
        p_in_sysex = false;
 
        if (b >= 0xF1 && b <= 0xF6) { // cancel running status
            p_status = 0;
            p_count = 0;
            return;
        }
 
        p_status = b;
        p_expect = data_bytes_for(b);
        p_count  = 0;
        return;
    }
 
    // data byte
    if (p_in_sysex) {
        return;
    }
    if (p_status == 0) {
        return; // data with no status, discard
    }
 
    p_data[p_count++] = b;
    if (p_count >= p_expect) {
        dispatch();
        p_count = 0; // stay armed for running status
    }
}
 
// public API

// Call this repeatedly from the main loop.
void midi_task(void)
{
    uint8_t b;
    while (rb_pop(&b)) midi_parse_byte(b);
}
