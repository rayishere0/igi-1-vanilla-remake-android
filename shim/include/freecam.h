/* Free-cam debug mode (Cheats screen toggle, igi.cfg cheat_freecam).
 *
 * The guest renderer setup writes the camera into two globals before the
 * terrain pass -- position double[3] at 0x00BCAB08, world-to-view rotation
 * rows float[9] at 0x00BCAAE0 -- and every world consumer reads them from
 * there: terrain (native_terrain.c), object meshes (native_mesh.c) and the
 * object visibility test (native_objcull.c) all transform against those
 * globals, CPU-side, into pre-transformed vertices. The D3D7 view matrix
 * (d3d7.c SetTransform) covers the remaining non-pre-transformed draws.
 *
 * So free cam does not fight the guest camera task: it re-asserts its own
 * position/rotation into those globals at the entry of each consumer (and
 * replaces the D3D view matrix), after the guest setup has written them and
 * before anything reads them. Pass order therefore does not matter. Jones,
 * the AI and the mission keep running untouched; only the view moves.
 *
 * Controls (Android touch, play mode): left stick flies (forward/strafe in
 * the view plane), look drag rotates, Jump/Crouch held = up/down, Scope held
 * = fast. While on, gameplay touch input is consumed here instead of
 * reaching Jones (Menu/Map still pass), so he stands still. */
#ifndef IGI_FREECAM_H
#define IGI_FREECAM_H

/* 1 while the Cheats toggle is on (also logs on/off transitions). */
int freecam_enabled(void);

/* Touch input sinks (platform_android.c, play mode only). */
void freecam_look(int dx_counts, int dy_counts);
void freecam_stick(float x, float y, int active);   /* x right, y down, -1..1 */
void freecam_hold(int up, int down, int fast);      /* held-state snapshot */

/* Re-assert the free camera into the guest camera globals. Call at the
 * entry of every camera consumer. gameplay_seam=1 for the terrain/mesh/
 * cull entries (the only places a fresh capture may start, so a menu
 * background camera is never captured); 0 for BeginScene/Clear/SetTransform
 * re-asserts. Movement integrates at most once per frame however many
 * seams fire. No-op while the toggle is off. */
void freecam_apply(int gameplay_seam);

/* D3D7 SetTransform(VIEW): if free cam is captured, fill view16 with the
 * free camera's view matrix (convention self-calibrated against the guest
 * matrix at capture time) and return 1; else return 0 (guest matrix used).
 * Also re-asserts the globals like freecam_apply(0). */
int freecam_view_matrix(const float guest_view[16], float view16[16]);

#endif
