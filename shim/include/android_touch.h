/* Old completed IGI 1 port touch state/roles, adapted to this recomp.
 *
 * Pure C (no SDL/renderer/guest memory) so the harness can prove it.
 * Modes mirror the old host: None, Pointer, Play, Cutscene, Computer,
 * Customizing. Menu/computer pointer work itself stays in the platform's
 * raw bridge (Ray's device-proven cursor placement); this module owns
 * finger ingestion, Play roles, floating stick and look. A finger's role
 * is assigned once at finger-down and kept by id until it lifts. A mode
 * change ignores every finger already down until it lifts.
 */
#ifndef ANDROID_TOUCH_H
#define ANDROID_TOUCH_H

#include <stdint.h>

#define AT_MAX_FINGERS 8
#define AT_MAX_BUTTONS 24
#define AT_MAX_EVENTS 48

typedef struct {
    int64_t id;
    int x, y;
    int start_x, start_y;
    int dx, dy;       /* accumulated since the last poll */
    int began;
    int ended;        /* lifted; kept for this poll, removed at poll end */
} AtFingerRec;

typedef struct {
    int n;
    AtFingerRec r[AT_MAX_FINGERS];
} TouchReport;

typedef struct {
    int id;
    float cx, cy, radius;
    float x, y, w, h;
    int visible;
    int is_stick;
    int aims;         /* right Fire only */
    int text_only;    /* Menu/Map rectangular hit area */
} AtButton;

typedef enum {
    AT_MODE_NONE,
    AT_MODE_POINTER,
    AT_MODE_PLAY,
    AT_MODE_CUTSCENE,
    AT_MODE_COMPUTER,
    AT_MODE_CUSTOMIZING
} AtMode;

typedef struct {
    int dw, dh;
    AtMode mode;
    float sensitivity;      /* 0.2..3.0, 0 = 1.0 */
    int n_buttons;
    AtButton buttons[AT_MAX_BUTTONS];  /* old-port priority order */
    float stick_cx, stick_cy, stick_reach;
} AtFrame;

typedef enum {
    AT_EV_BUTTON,       /* a=element id, b=down */
    AT_EV_MOUSE_MOVE    /* a=dx, b=dy, retail mouse counts */
} AtEventKind;

typedef struct {
    AtEventKind kind;
    int a, b;
} AtEvent;

typedef struct {
    int n_events;
    AtEvent ev[AT_MAX_EVENTS];
    uint8_t stick_want[4];  /* up/down/left/right */
    float stick_x, stick_y; /* normalised -1..1 */
    float stick_kx, stick_ky;
    float stick_ox, stick_oy;
    int stick_active;
} AtOut;

void at_finger_down(int64_t id, float nx, float ny, int dw, int dh);
void at_finger_move(int64_t id, float nx, float ny, int dw, int dh);
void at_finger_up(int64_t id);
void at_touch_report(TouchReport *t);
void at_reset(void);
void at_poll(const AtFrame *in, AtOut *out);
void at_poll_end(void);
int at_stick_dir_hold(uint8_t *held, float along, float radius, float engage_floor);
float at_computer_counts_per_pixel(void);

#endif
