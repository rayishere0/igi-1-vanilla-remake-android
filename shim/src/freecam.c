/* Free-cam debug mode. See shim/include/freecam.h for the seam rationale.
 *
 * State is host-side only. The one guest-memory write is the camera globals
 * themselves (position + rotation), re-asserted at each consumer entry; the
 * guest renderer setup rewrites them from Jones's camera every frame, so
 * toggling off needs no restore -- the next frame is Jones's view again.
 * Nothing else in guest memory is touched, so AI/aim/scripting never see
 * the free camera (they read Jones's node, not these globals; the globals'
 * readers are the render consumers named in the header).
 *
 * Capture: on the first gameplay-seam apply after toggle-on, the current
 * guest camera (Jones's eye) becomes the free camera's start pose, so the
 * view does not jump. Yaw/pitch come from the rotation's forward row; the
 * right/up row signs are calibrated against the captured rows, so the
 * rebuilt basis matches the guest convention whatever its handedness. The
 * D3D view-matrix convention (row-vector vs transposed) is calibrated the
 * same way against the first guest view matrix seen while captured.
 *
 * Known limits (v1): the terrain patch list is selected guest-side before
 * the terrain pass, around Jones -- flying far from him can leave terrain
 * patches unselected (objects still cull/draw around the free camera).
 * Sound listener, detection and damage stay with Jones. Enable it in the
 * mission (pause -> Cheats); after a mission change, toggle off/on to
 * recapture at the new eye position. Touch input only. */
#include "freecam.h"

#include "runtime.h"
#include "vita_settings.h"

#include <math.h>
#include <string.h>
#include <time.h>

/* Guest camera globals (native_terrain.c / native_mesh.c / native_objcull.c). */
#define G_CAM_POS 0x00BCAB08u   /* double[3] world position */
#define G_CAM_ROT 0x00BCAAE0u   /* float[9] world-to-view rows */

#define FC_SPEED      6.0    /* m/s */
#define FC_SPEED_FAST 18.0   /* m/s, Scope held */
#define FC_LOOK_RAD   0.003  /* radians per mouse count */
#define FC_PITCH_MAX  1.45   /* ~83 degrees */

static int fc_prev_enabled;
static int fc_captured;
static int fc_applied_logged;
static double fc_pos[3];
static double fc_yaw, fc_pitch;
static double fc_right_sign = 1.0, fc_up_sign = 1.0;

/* Input state, written by the touch layer, consumed by fc_step(). */
static float fc_stick_x, fc_stick_y;
static int fc_stick_active;
static int fc_hold_up, fc_hold_down, fc_hold_fast;
static int fc_look_dx, fc_look_dy;

/* D3D view convention: 0 unknown, 1 row-vector, 2 transposed. */
static int fc_view_convention;
static int fc_view_wait_logged;
static double fc_last_step;

static double fc_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

int freecam_enabled(void)
{
    int on = vita_setting_get(VS_CHEAT_FREECAM) != 0;
    if (on != fc_prev_enabled) {
        fc_prev_enabled = on;
        rt_log("freecam: %s", on ? "on" : "off");
        if (!on) {
            fc_captured = 0;
            fc_applied_logged = 0;
            fc_view_convention = 0;
            fc_view_wait_logged = 0;
            fc_stick_active = 0;
            fc_hold_up = fc_hold_down = fc_hold_fast = 0;
            fc_look_dx = fc_look_dy = 0;
            fc_last_step = 0.0;
        }
    }
    return on;
}

void freecam_look(int dx_counts, int dy_counts)
{
    fc_look_dx += dx_counts;
    fc_look_dy += dy_counts;
}

void freecam_stick(float x, float y, int active)
{
    fc_stick_x = x;
    fc_stick_y = y;
    fc_stick_active = active;
}

void freecam_hold(int up, int down, int fast)
{
    fc_hold_up = up;
    fc_hold_down = down;
    fc_hold_fast = fast;
}

static double clampd(double v, double lo, double hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

/* Forward/right/up view axes (world space) from yaw/pitch + calibrated signs.
 * World is Z-up (terrain/mesh space). Forward row of the guest rotation is
 * the view direction; right = sign * normalize(cross(forward, Z)) with the
 * sign chosen at capture so it matches the guest right row, likewise up. */
static void fc_axes(double fwd[3], double right[3], double up[3])
{
    double cp = cos(fc_pitch);
    fwd[0] = cp * cos(fc_yaw);
    fwd[1] = cp * sin(fc_yaw);
    fwd[2] = sin(fc_pitch);
    /* cross(forward, Z) = (fwd.y, -fwd.x, 0); horizontal, unit when pitch=0. */
    double rx = fwd[1], ry = -fwd[0];
    double rl = sqrt(rx * rx + ry * ry);
    if (rl < 1e-6) {          /* looking straight up/down: keep last yaw axis */
        rx = sin(fc_yaw);
        ry = -cos(fc_yaw);
        rl = 1.0;
    }
    right[0] = fc_right_sign * rx / rl;
    right[1] = fc_right_sign * ry / rl;
    right[2] = 0.0;
    /* up = sign * cross(right, forward) */
    up[0] = fc_up_sign * (right[1] * fwd[2] - right[2] * fwd[1]);
    up[1] = fc_up_sign * (right[2] * fwd[0] - right[0] * fwd[2]);
    up[2] = fc_up_sign * (right[0] * fwd[1] - right[1] * fwd[0]);
}

static int fc_capture(void)
{
    double pos[3];
    float rot[9];
    memcpy(pos, g_mem + G_CAM_POS, sizeof(pos));
    memcpy(rot, g_mem + G_CAM_ROT, sizeof(rot));
    for (int i = 0; i < 3; i++)
        if (!isfinite(pos[i]))
            return 0;
    if (pos[0] == 0.0 && pos[1] == 0.0 && pos[2] == 0.0)
        return 0;             /* no camera yet (menus before first mission) */
    for (int r = 0; r < 3; r++) {
        double n = sqrt((double)rot[r * 3] * rot[r * 3] +
                        (double)rot[r * 3 + 1] * rot[r * 3 + 1] +
                        (double)rot[r * 3 + 2] * rot[r * 3 + 2]);
        if (!isfinite(n) || n < 0.9 || n > 1.1)
            return 0;         /* not a camera rotation (stale/identity) */
    }
    memcpy(fc_pos, pos, sizeof(fc_pos));
    double fx = rot[6], fy = rot[7], fz = rot[8];   /* forward row */
    fc_yaw = atan2(fy, fx);
    fc_pitch = clampd(asin(clampd(fz, -1.0, 1.0)), -FC_PITCH_MAX, FC_PITCH_MAX);
    /* Calibrate axis signs against the captured right/up rows. */
    fc_right_sign = 1.0;
    fc_up_sign = 1.0;
    double fwd[3], right[3], up[3];
    fc_axes(fwd, right, up);
    if (right[0] * rot[0] + right[1] * rot[1] + right[2] * rot[2] < 0.0)
        fc_right_sign = -1.0;
    fc_axes(fwd, right, up);
    if (up[0] * rot[3] + up[1] * rot[4] + up[2] * rot[5] < 0.0)
        fc_up_sign = -1.0;
    fc_captured = 1;
    fc_last_step = 0.0;
    fc_look_dx = fc_look_dy = 0;
    rt_log("freecam: captured at %.1f %.1f %.1f yaw %.2f pitch %.2f",
           fc_pos[0], fc_pos[1], fc_pos[2], fc_yaw, fc_pitch);
    return 1;
}

/* Integrate input once per frame (seams fire many times per frame). */
static void fc_step(void)
{
    double now = fc_now();
    if (fc_last_step <= 0.0) {
        fc_last_step = now;
        return;               /* first frame: start the clock */
    }
    double dt = now - fc_last_step;
    if (dt < 0.004)
        return;               /* same frame, another seam */
    fc_last_step = now;
    if (dt > 0.1)
        dt = 0.1;

    if (fc_look_dx || fc_look_dy) {
        /* Mouse counts: right = yaw towards the right axis, up (dy<0) =
         * pitch up. Yaw direction follows the calibrated right sign so a
         * rightward drag always turns the view right. */
        fc_yaw += -fc_right_sign * (double)fc_look_dx * FC_LOOK_RAD;
        fc_pitch = clampd(fc_pitch - (double)fc_look_dy * FC_LOOK_RAD,
                          -FC_PITCH_MAX, FC_PITCH_MAX);
        fc_look_dx = fc_look_dy = 0;
    }

    double fwd[3], right[3], up[3];
    fc_axes(fwd, right, up);
    double speed = (fc_hold_fast ? FC_SPEED_FAST : FC_SPEED) * dt;
    double move_fwd = fc_stick_active ? -(double)fc_stick_y : 0.0;
    double move_right = fc_stick_active ? (double)fc_stick_x : 0.0;
    double move_up = (fc_hold_up ? 1.0 : 0.0) - (fc_hold_down ? 1.0 : 0.0);
    for (int i = 0; i < 3; i++)
        fc_pos[i] += speed * (move_fwd * fwd[i] + move_right * right[i]);
    fc_pos[2] += speed * move_up;   /* Jump/Crouch: world-vertical */
}

static void fc_write_globals(void)
{
    double fwd[3], right[3], up[3];
    fc_axes(fwd, right, up);
    float rot[9] = {
        (float)right[0], (float)right[1], (float)right[2],
        (float)up[0],    (float)up[1],    (float)up[2],
        (float)fwd[0],   (float)fwd[1],   (float)fwd[2],
    };
    memcpy(g_mem + G_CAM_POS, fc_pos, sizeof(fc_pos));
    memcpy(g_mem + G_CAM_ROT, rot, sizeof(rot));
    if (!fc_applied_logged) {
        fc_applied_logged = 1;
        rt_log("freecam: applied pos %.1f %.1f %.1f", fc_pos[0], fc_pos[1], fc_pos[2]);
    }
}

void freecam_apply(int gameplay_seam)
{
    if (!freecam_enabled())
        return;
    if (!fc_captured) {
        if (!gameplay_seam || !fc_capture())
            return;
    }
    fc_step();
    fc_write_globals();
}

/* Build the D3D view matrix for one convention from the free camera.
 * R rows are the view axes; view coords = R * (world - pos). */
static void fc_build_view(int convention, float m[16])
{
    double fwd[3], right[3], up[3];
    fc_axes(fwd, right, up);
    const double *axis[3] = { right, up, fwd };
    double t[3];
    for (int i = 0; i < 3; i++)
        t[i] = -(axis[i][0] * fc_pos[0] + axis[i][1] * fc_pos[1] +
                 axis[i][2] * fc_pos[2]);
    memset(m, 0, 16 * sizeof(float));
    if (convention == 1) {    /* row-vector: v' = v * M */
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                m[i * 4 + j] = (float)axis[j][i];
        for (int j = 0; j < 3; j++)
            m[12 + j] = (float)t[j];
    } else {                  /* transposed storage */
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++)
                m[i * 4 + j] = (float)axis[i][j];
            m[i * 4 + 3] = (float)t[i];
        }
    }
    m[15] = 1.0f;
}

int freecam_view_matrix(const float guest_view[16], float view16[16])
{
    freecam_apply(0);
    if (!fc_captured)
        return 0;
    if (!fc_view_convention) {
        /* Calibrate: the guest matrix at capture pose should match one
         * convention built from (nearly) the same pose. Only the rotation
         * part is compared; translation conventions differ in scale-free
         * ways the rotation already decides. */
        double best = 1e30;
        int best_conv = 0;
        for (int conv = 1; conv <= 2; conv++) {
            float cand[16];
            fc_build_view(conv, cand);
            double err = 0.0;
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++) {
                    double d = (double)cand[i * 4 + j] - guest_view[i * 4 + j];
                    err += d * d;
                }
            if (err < best) {
                best = err;
                best_conv = conv;
            }
        }
        if (best > 0.25) {    /* identity/menu matrix: not the gameplay view */
            if (!fc_view_wait_logged) {
                fc_view_wait_logged = 1;
                rt_log("freecam: guest view matrix not gameplay (err %.3f), "
                       "globals override only", best);
            }
            return 0;
        }
        fc_view_convention = best_conv;
        rt_log("freecam: view matrix convention %d (err %.4f)", best_conv, best);
    }
    fc_build_view(fc_view_convention, view16);
    return 1;
}
