/* Ray's previous completed IGI 1 project's touch controls, ported as the
 * sole Android touch-controls implementation in this recomp.
 *
 * The design/logic come from rayishere0/Project-IGI-Android-Port
 * (TouchControls / TouchState / GameHost.TouchControls), adapted to C and
 * to the retail action/mouse sinks this tree exposes. The previous
 * recomp-specific button table, layout file and customiser are deleted:
 * nothing here reads controls_layout.cfg or the old igi.cfg touch keys.
 * Persistence is the old port's touch_layout.json (colon-separated lines
 * despite the name), next to the game data.
 */
#ifndef OLD_TOUCH_CONTROLS_H
#define OLD_TOUCH_CONTROLS_H

#include <stdint.h>
#include "android_touch.h"
struct ButtonsCmd;  /* render_backend.h, included by callers that draw */

typedef enum OldTouchMode {
    OTC_MODE_NONE,
    OTC_MODE_POINTER,
    OTC_MODE_PLAY,
    OTC_MODE_CUTSCENE,
    OTC_MODE_COMPUTER,
    OTC_MODE_CUSTOMIZING
} OldTouchMode;

typedef enum OldTouchElement {
    OTC_FIRE_RIGHT,
    OTC_SCOPE,
    OTC_RELOAD,
    OTC_JUMP,
    OTC_CROUCH,
    OTC_PEEK,
    OTC_ZOOM_IN,
    OTC_ZOOM_OUT,
    OTC_FIRE_LEFT,
    OTC_WEAPON,
    OTC_USE,
    OTC_MENU,
    OTC_MAP,
    OTC_BINOCULARS,
    OTC_STICK,
    OTC_COUNT
} OldTouchElement;

typedef struct OldTouchSpot {
    int id;
    float cx, cy;       /* centre, drawable px */
    float radius;       /* drawable px; text elements use half-height */
    float x, y, w, h;   /* draw/hit rect, drawable px */
    int visible;
    int text_only;      /* Menu/Map: standard text, rectangular hit area */
    int aims;           /* right Fire only */
} OldTouchSpot;

/* Load touch_layout.json from storage_root (or defaults) and log the one
 * startup line proving this implementation and its layout source. A stale
 * controls_layout.cfg beside it is reported in that line and ignored. */
void old_touch_init(const char *storage_root);
void old_touch_note_touch(void);       /* old port InUse latch */
int old_touch_in_use(void);
float old_touch_opacity(void);
float old_touch_sensitivity(void);

/* Lay out the visible elements for a mode. Returns the spot count and
 * fills spots[] in old-port priority order. Stick origin/knob are only
 * used while the floating stick is active. */
int old_touch_layout(OldTouchMode mode, int dw, int dh,
                     int stick_active, float stick_ox, float stick_oy,
                     float stick_kx, float stick_ky,
                     OldTouchSpot *spots, int max_spots);
void old_touch_stick_rest(int dw, int dh, float *cx, float *cy, float *reach);
int old_touch_computer_map_hit(float nx, float ny, int dw, int dh);

/* Build the renderer command for Play/Computer/Customizing, including the
 * customiser chrome. Returns 1 when there is anything to draw. */
int old_touch_build_cmd(OldTouchMode mode, int dw, int dh,
                        int stick_active, float stick_ox, float stick_oy,
                        float stick_kx, float stick_ky,
                        struct ButtonsCmd *cmd);

/* Action driving. TAP actions are held about 70 ms (>2 ticks) so the
 * retail 30 Hz tick sees them (an adaptation: the old clean-room host
 * was level-held into its own input state). Crouch toggles. Both Fires
 * are refcounted. */
void old_touch_set(int id, int down, uint32_t now_ms);
void old_touch_tick(uint32_t now_ms);
void old_touch_release_all(void);

/* Customiser (old-port toolbar/title/tip, plus HIDE). */
int old_touch_customizing(void);
void old_touch_customizer_open(void);
void old_touch_customizer_close(int save);
void old_touch_customizer_poll(const TouchReport *report, int dw, int dh);
void old_touch_reset_layout(void);

#endif
