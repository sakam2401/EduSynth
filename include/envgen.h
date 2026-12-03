#ifndef ENVGEN_H
#define ENVGEN_H

#include <stdbool.h> // omit
#include <math.h>

#define ATTACK_MIN_S 0.001f
#define DR_MIN_S 0.002f // decay and release minimum
#define TIME_SPAN 5000.0f // max/min time ratio of each pot
#define ATTACK_TARGET 1.3f // overshoot -> should stop at 1.0
#define ATTACK_TAU_DIV 1.4663f // attack will reach 1.0 level in the exact attack time -> ln(1.3 / 0.3)
#define DR_TAU_DIV 4.6052f // ln(100): 99 % of the way in one DECAY/RELEASE time -> ln(100)
#define IDLE_LEVEL 1e-4f // below this (-80 dB) the release is FINISHED (completely inaudible)

typedef enum {ENVGEN_IDLE, ENVGEN_ATTACK, ENVGEN_DECAY, ENVGEN_SUSTAIN, ENVGEN_RELEASE} envgen_stage_t;

static envgen_stage_t env_stage = ENVGEN_IDLE;
static float env_level = 0.0f;
static float env_attack_s = 0.01f;
static float env_decay_s = 0.2f;
static float env_sustain = 0.7f;
static float env_release_s = 0.3f;

// Purpose: convert a time constant into a per-step RC filter coefficient.
// Inputs: dt_s = step length, tau_s = time constant; in sec
// Outputs: fraction of the remaining distance to cover in this step, 0 to 1.
static float rc_coef(float dt_s, float tau_s)
{
    return 1.0f - expf(-dt_s / tau_s);
}

// Purpose: set the four envelope controls from ADSR pots, respectively
// Inputs: a, d, s, r = pot positions, 0.0 to 1.0.
// Outputs: none.
static void envgen_set_pots(float a, float d, float s, float r)
{
    env_attack_s = ATTACK_MIN_S * powf(TIME_SPAN, a);
    env_decay_s = DR_MIN_S * powf(TIME_SPAN, d);
    env_sustain = s;
    env_release_s = DR_MIN_S * powf(TIME_SPAN, r);
}

// Purpose: Starts the attack (key down).
// Inputs: none.
// Outputs: none 
static void envgen_gate_on(void)
{
    env_stage = ENVGEN_ATTACK;
}

// Purpose: Starts the release (key up).
// Inputs: none.
// Outputs: none.
static void envgen_gate_off(void)
{
    if (env_stage != ENVGEN_IDLE) env_stage = ENVGEN_RELEASE;
}

// Purpose: Advances the envelope by one time step.
// Inputs: dt_s = time since the last call, in seconds.
// Outputs: envelope level, 0.0 to 1.0.
static float envgen_update(float dt_s)
{
    switch (env_stage) {
    case ENVGEN_ATTACK:
        env_level += (ATTACK_TARGET - env_level) * rc_coef(dt_s, env_attack_s / ATTACK_TAU_DIV);
        if (env_level >= 1.0f) {
            env_level = 1.0f;
            env_stage = ENVGEN_DECAY;
        }
        break;

    case ENVGEN_DECAY: { // added brackets just for safety; protect the scope D:
        env_level += (env_sustain - env_level) * rc_coef(dt_s, env_decay_s / DR_TAU_DIV);
        
        // more robust decay check for more correct timing
        // float decay_threshold = 0.01f * fabsf(1.0f - env_sustain);
        float decay_threshold = 0.01f * (1.0f - env_sustain); 

        if (fabsf(env_level - env_sustain) <= decay_threshold) {
            env_level = env_sustain;
            env_stage = ENVGEN_SUSTAIN;
        }
        break; 
    }

    case ENVGEN_SUSTAIN:
        env_level = env_sustain; // sustain pot follow
        break;

    case ENVGEN_RELEASE:
        env_level += (0.0f - env_level) * rc_coef(dt_s, env_release_s / DR_TAU_DIV);
        if (env_level < IDLE_LEVEL) {
            env_level = 0.0f;
            env_stage = ENVGEN_IDLE;
        }
        break;

    case ENVGEN_IDLE:
    default:
        env_level = 0.0f;
        break;
    }
    return env_level;
}

#endif
