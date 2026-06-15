#pragma once

#include <stdint.h>
#include <stdbool.h>

// Brightness limits
#define LED_BRIGHTNESS_MIN   40
#define LED_BRIGHTNESS_MAX   200
#define LED_BRIGHTNESS_WHITE 120   // brightness used in white-light mode
#define LED_BRIGHTNESS_HOLD_MS 300 // hold duration at min/max during long-press ramp
#define LED_BRIGHTNESS_STEP_MS 30  // interval between brightness increments

#ifdef __cplusplus
extern "C" {
#endif

// Animation bases that can be driven by the music sequence override. The values
// are stable identifiers referenced by sequence data (see sequences.h).
typedef enum {
    LED_BASE_RAINBOW  = 0,  // rainbow color sweep (rainbowMap1 family)
    LED_BASE_CONFETTI = 1,  // random sparkle
    LED_BASE_VORTEX   = 2,  // spinning vortex rings
    LED_BASE_PORTAL   = 3,  // pulsing segments
    LED_BASE_WINGS    = 4,  // symmetric sweeping dots
    LED_BASE_SINELON  = 5,  // single dot sweep
    LED_BASE_COUNT          // number of bases
} led_base_t;

void led_engine_setup(void);
void led_engine_loop(void);
uint8_t led_engine_get_num_auto_patterns(void);
uint8_t led_engine_get_num_manual_patterns(void);

/// Enter solid-white mode (overrides auto/manual animations).
void led_engine_set_white_mode(bool enable);

/// Returns true when white mode is active.
bool led_engine_is_white_mode(void);

/// Apply the master's advertised timestamp (followers only) so beat/hue driven
/// animations align to the master's clock. The master never calls this, so its
/// time base stays at zero and animations run on the local clock.
void led_engine_apply_master_time(uint32_t master_time_ms);

/// Apply the master's music analysis (followers only) so music-reactive
/// animations (e.g. mSinelon) use the master's microphone-derived tempo and
/// volume instead of their own. The master ignores this and uses its local mic.
void led_engine_apply_music(uint8_t bpm, uint8_t volume);

// ---------------------------------------------------------------------------
// Music sequence override
// ---------------------------------------------------------------------------
// When active, the override takes top priority over auto/manual/white modes and
// renders a single base animation with externally supplied parameters. The
// music_playback scheduler drives this from the song timeline; clearing it
// returns the engine to its normal behavior.

/// Activate (or update) the music override with the given parameters.
///   base       : animation base (led_base_t)
///   bpm        : tempo for the base's primary motion
///   brightness : output brightness 0..255 (0 = LEDs effectively off)
///   hue        : base color hue 0..255
///   palette_id : palette selector (forward-looking; hue is primary)
///   direction  : 0 = forward, 1 = reverse
void led_engine_music_set_override(uint8_t base, uint8_t bpm, uint8_t brightness,
                                   uint8_t hue, uint8_t palette_id,
                                   uint8_t direction);

/// Deactivate the music override and resume normal animation modes.
void led_engine_music_clear(void);

/// Returns true while the music override is active.
bool led_engine_music_is_active(void);

#ifdef __cplusplus
}
#endif

extern uint8_t g_animation_mode;       // current auto-pattern index (also set by BLE)
extern bool    g_manual_mode_active;   // true = manual single-pattern mode
extern uint8_t g_manual_pattern;       // current manual-pattern index
extern bool    g_output_state;         // GPIO 20 output state (true = HIGH)
extern uint8_t workingBrightness;      // current LED brightness
extern volatile uint32_t g_engine_timebase; // follower clock correction; 0 on master
