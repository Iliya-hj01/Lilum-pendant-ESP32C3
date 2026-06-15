#pragma once

#include <stdint.h>
#include "led_engine.h"   // led_base_t (animation base identifiers)

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Sequence data model
// ---------------------------------------------------------------------------
// A "sequence" is a scripted animation timeline tied to a single song. When the
// phone reports that song_id is playing (and the current position in ms), the
// pendant plays the matching sequence's steps aligned to the song clock.
//
// Sequences are compiled into the firmware (see sequences.cpp); there is no
// runtime upload path yet.

// One scripted animation step on the song timeline.
typedef struct {
    uint32_t start_ms;     // when this step begins, in ms from the start of the song
    uint32_t duration_ms;  // how long the step lasts, in ms
    uint8_t  base;         // animation base (led_base_t)
    uint8_t  brightness;   // target brightness 0..255 (before fade envelope)
    uint8_t  bpm;          // tempo driving the base's primary motion
    uint8_t  hue;          // base color hue 0..255 (primary color driver)
    uint8_t  palette_id;   // palette selector (forward-looking; hue stays primary)
    uint8_t  direction;    // 0 = forward, 1 = reverse
    uint16_t fade_in_ms;   // brightness ramp-up at the start of the step
    uint16_t fade_out_ms;  // brightness ramp-down at the end of the step
} SequenceStep;

// A full sequence: an ordered list of steps for one song.
typedef struct {
    uint16_t            song_id;     // identifier supplied by the phone
    const SequenceStep *steps;       // pointer to the step array
    uint16_t            step_count;  // number of steps
} Sequence;

// Number of entries in the (forward-looking) palette stub table.
#define SEQUENCE_NUM_PALETTES 4

// Returns the sequence matching song_id, or NULL if none is compiled in.
const Sequence *sequences_find(uint16_t song_id);

#ifdef __cplusplus
}
#endif
