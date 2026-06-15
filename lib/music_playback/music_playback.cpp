#include "music_playback.h"

#include <Arduino.h>   // millis()
#include <stddef.h>

#include "sequences.h"
#include "led_engine.h"

// ---------------------------------------------------------------------------
// Pause handling timing
// ---------------------------------------------------------------------------
// If no time update arrives for PAUSE_FREEZE_MS, the song clock is assumed
// paused and is frozen at its last position. After a further PAUSE_FADEOUT_MS
// the LEDs fade to black. Normal playback resumes cleanly when updates return.
#define PAUSE_FREEZE_MS   1500UL
#define PAUSE_FADEOUT_MS  1500UL

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
static bool                s_active         = false;
static uint16_t            s_song_id        = 0;
static const Sequence     *s_seq            = NULL;

// Song-clock anchor: at local time s_sync_local_ms the song was at
// s_sync_song_ms. The current position is interpolated from these.
static uint32_t            s_sync_song_ms   = 0;
static uint32_t            s_sync_local_ms  = 0;
static uint32_t            s_last_update_ms = 0;  // local millis() of last update

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
static uint8_t scale_u8(uint8_t value, uint32_t num, uint32_t den) {
    if (den == 0) return value;
    if (num >= den) return value;
    return (uint8_t)(((uint32_t)value * num) / den);
}

// Locate the step covering the given song position, or NULL if none.
static const SequenceStep *find_step(uint32_t song_ms) {
    if (!s_seq) return NULL;
    for (uint16_t i = 0; i < s_seq->step_count; i++) {
        const SequenceStep *st = &s_seq->steps[i];
        if (song_ms >= st->start_ms &&
            song_ms <  (uint32_t)(st->start_ms + st->duration_ms)) {
            return st;
        }
    }
    return NULL;
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
void music_playback_init(void) {
    s_active         = false;
    s_song_id        = 0;
    s_seq            = NULL;
    s_sync_song_ms   = 0;
    s_sync_local_ms  = 0;
    s_last_update_ms = 0;
}

void music_playback_enter(uint16_t song_id) {
    uint32_t now = millis();
    s_song_id = song_id;
    s_seq     = sequences_find(song_id);

    if (s_seq != NULL) {
        s_active         = true;
        s_sync_song_ms   = 0;
        s_sync_local_ms  = now;
        s_last_update_ms = now;
    } else {
        // No sequence for this song: stay in normal animation mode.
        s_active = false;
        led_engine_music_clear();
    }
}

void music_playback_update_time(uint16_t song_id, uint32_t song_ms) {
    if (song_id != s_song_id || s_seq == NULL) {
        music_playback_enter(song_id);
        if (!s_active) return;  // unknown song; nothing to schedule
    }

    uint32_t now = millis();
    s_sync_song_ms   = song_ms;
    s_sync_local_ms  = now;
    s_last_update_ms = now;
    s_active         = true;
}

void music_playback_exit(void) {
    s_active = false;
    s_seq    = NULL;
    led_engine_music_clear();
}

bool music_playback_is_active(void) {
    return s_active;
}

void music_playback_tick(void) {
    if (!s_active || s_seq == NULL) {
        return;
    }

    uint32_t now          = millis();
    uint32_t since_update = now - s_last_update_ms;

    // Determine the current song position and any pause fade.
    uint32_t cur_song_ms;
    uint8_t  pause_scale = 255;  // 255 = full brightness, 0 = faded out

    if (since_update <= PAUSE_FREEZE_MS) {
        // Normal playback: advance the local clock from the last anchor.
        cur_song_ms = s_sync_song_ms + (now - s_sync_local_ms);
    } else {
        // No updates: freeze the clock at the last known position.
        cur_song_ms = s_sync_song_ms + PAUSE_FREEZE_MS;
        uint32_t paused = since_update - PAUSE_FREEZE_MS;
        if (paused >= PAUSE_FADEOUT_MS) {
            pause_scale = 0;
        } else {
            pause_scale = (uint8_t)(255 - (paused * 255UL / PAUSE_FADEOUT_MS));
        }
    }

    const SequenceStep *step = find_step(cur_song_ms);
    if (step == NULL || pause_scale == 0) {
        // Between steps or fully faded: keep the override engaged but dark so
        // normal controls stay suppressed while in music mode.
        led_engine_music_set_override(LED_BASE_RAINBOW, 60, 0, 0, 0, 0);
        return;
    }

    // Brightness envelope: fade in at the start, fade out at the end.
    uint32_t into   = cur_song_ms - step->start_ms;
    uint32_t remain = (uint32_t)(step->start_ms + step->duration_ms) - cur_song_ms;
    uint8_t  bri    = step->brightness;

    if (step->fade_in_ms != 0 && into < step->fade_in_ms) {
        bri = scale_u8(bri, into, step->fade_in_ms);
    }
    if (step->fade_out_ms != 0 && remain < step->fade_out_ms) {
        bri = scale_u8(bri, remain, step->fade_out_ms);
    }

    // Apply pause fade-out if active.
    if (pause_scale != 255) {
        bri = scale_u8(bri, pause_scale, 255);
    }

    led_engine_music_set_override(step->base, step->bpm, bri, step->hue,
                                  step->palette_id, step->direction);
}
