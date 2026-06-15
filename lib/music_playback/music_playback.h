#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Music sequence playback scheduler
// ---------------------------------------------------------------------------
// Drives the LED engine's music override from a compiled-in song sequence,
// aligned to the song clock reported by the phone over BLE.
//
// The phone:
//   * calls music_playback_enter(song_id) to request sequence playback mode,
//   * periodically calls music_playback_update_time(song_id, song_ms) with the
//     current position in the song,
//   * calls music_playback_exit() (or disconnects) to stop.
//
// Between phone updates the scheduler advances a local clock so playback stays
// smooth; each update re-anchors that clock to correct for drift. If updates
// stop (e.g. the phone pauses Spotify) the clock freezes briefly and then the
// LEDs fade out.

// Initialize internal state. Call once at startup.
void music_playback_init(void);

// Enter sequence playback mode for the given song. If a sequence is compiled in
// for song_id, playback becomes active; otherwise the pendant stays in its
// normal animation mode until a known song arrives.
void music_playback_enter(uint16_t song_id);

// Report the current playback position (ms into the song). Re-anchors the local
// clock. If song_id differs from the active song, switches sequences.
void music_playback_update_time(uint16_t song_id, uint32_t song_ms);

// Leave sequence playback mode and release the LED override.
void music_playback_exit(void);

// Returns true while a sequence is actively playing.
bool music_playback_is_active(void);

// Advance playback by one frame and update the LED override. Call every LED
// frame from the LED task.
void music_playback_tick(void);

#ifdef __cplusplus
}
#endif
