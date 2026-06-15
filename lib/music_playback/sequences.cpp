#include "sequences.h"

#include <stddef.h>

// ---------------------------------------------------------------------------
// Palette stub table (forward-looking)
// ---------------------------------------------------------------------------
// palette_id in a step is reserved for future palette-based coloring. For now
// the LED engine colors animations from the step's `hue`. These hue anchors are
// kept here so a later revision can expand them into real CRGBPalette entries
// without changing the sequence data format.
const uint8_t g_sequence_palette_hues[SEQUENCE_NUM_PALETTES] = {
    0,    // 0: rainbow / red anchor
    96,   // 1: green anchor
    160,  // 2: blue anchor
    224,  // 3: magenta anchor
};

// ---------------------------------------------------------------------------
// Example sequence (song_id = 1)
// ---------------------------------------------------------------------------
// A demonstration timeline that exercises every animation base, brightness and
// fade behavior. Times are in milliseconds from the start of the song.
static const SequenceStep kSong1Steps[] = {
    // start    dur     base               bri  bpm  hue  pal dir  fadeIn fadeOut
    {     0,   8000,  LED_BASE_RAINBOW,    180, 120,   0,  0,  0,   1500,  1000 },
    {  8000,   8000,  LED_BASE_VORTEX,     200,  90, 160,  2,  0,    800,   800 },
    { 16000,   8000,  LED_BASE_WINGS,      200, 100,  96,  1,  0,    600,   600 },
    { 24000,   8000,  LED_BASE_PORTAL,     180,  70, 224,  3,  1,    600,   600 },
    { 32000,   8000,  LED_BASE_SINELON,    220, 130,  20,  0,  0,    600,   600 },
    { 40000,   8000,  LED_BASE_CONFETTI,   200, 140,   0,  0,  0,    600,  1500 },
};

// ---------------------------------------------------------------------------
// Compiled-in sequence table
// ---------------------------------------------------------------------------
static const Sequence kSequences[] = {
    { 1, kSong1Steps, (uint16_t)(sizeof(kSong1Steps) / sizeof(kSong1Steps[0])) },
};

static const uint16_t kNumSequences =
    (uint16_t)(sizeof(kSequences) / sizeof(kSequences[0]));

const Sequence *sequences_find(uint16_t song_id) {
    for (uint16_t i = 0; i < kNumSequences; i++) {
        if (kSequences[i].song_id == song_id) {
            return &kSequences[i];
        }
    }
    return NULL;
}
