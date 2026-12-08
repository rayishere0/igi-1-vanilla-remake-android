/* GL backend of the renderer: sets GL state through caches and draws, from the
 * commands render_gl.c sends (render_backend.h). It runs on the render thread
 * (or inline without it) and only ever uses its own copies of the front end's
 * state, so it never reads g_rs. */
#include "platform.h"
#include "runtime.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>   /* sinf/cosf/sqrtf for the Android on-screen button circles/icons */
#include <stdatomic.h>

#if defined(__APPLE__)
#define GL_SILENCE_DEPRECATION
#include <OpenGL/gl.h>
#elif defined(__vita__)
#include <vitaGL.h>
#else
#include <GL/gl.h>
#endif
/* Direct GL calls: this code is what the render thread runs. */
#define RQ_NO_REDIRECT
#include "render_queue.h"
#include "render_backend.h"

extern uint64_t win32_perf_counter(void);   /* microseconds (the game's clock: single thread only) */

static FrameParams B;
static GLuint overlay_font_tex;

/* The fitted menu rect (GL space, y up, like B.vp): the render target's
 * aspect fitted inside the game viewport, centred. Used for pre-transformed
 * (2D) art and for the menu touch transform while a menu is up (B.menu_fit:
 * over gameplay, or on its own on the main menu); recomputed whenever the
 * frame params change. */
static int menu_x, menu_y, menu_w, menu_h;
/* Set when a full-target backdrop/dim draw (or full-target blit) actually
 * covered the viewport this frame; bk_menu_fill consumes and resets it
 * at present. */
static int frame_backdrop_seen;
static GLuint menu_fill_tex;

/* Guest menu art is authored in a 640x480 window. In a wide guest mode
 * (1068x480 on Ray's phone) the guest still submits that art anchored at
 * x=0 and fills the exposed right side with a tiled wall texture, so the
 * logo/panel sit left-of-centre. For a standalone menu, shift the
 * non-full-target menu draws right by half the extra guest width: the
 * 640-wide art window is then centred in the render target. Pause menus
 * are excluded -- their HUD/scene draws share the pre-transformed path
 * and their sides must keep showing the scene. The published touch
 * transform adds the same shift, so taps stay on the drawn items. */
static float menu_art_shift(void)
{
    if (!B.menu_fit || B.menu_over_gameplay || B.rt_w <= 0 || B.rt_h <= 0)
        return 0.0f;
    float art_w = (float)B.rt_h * 640.0f / 480.0f;
    return (float)B.rt_w > art_w ? ((float)B.rt_w - art_w) * 0.5f : 0.0f;
}
static void fit_2d_rect(int vx, int vy, int vw, int vh, int *ox, int *oy, int *ow, int *oh);

/* The menu transform snapshot the touch layer reads. bk_params runs on
 * the render thread; render_backend_menu_transform is called from the
 * game/platform thread. Reading B/menu_* directly there could tear
 * (new menu_fit, old rect) mid-update. bk_params publishes the exact
 * scale/offset it draws with through this sequence lock; the touch
 * inverse is then built from identical numbers, never a torn mix.
 * Identity until the first params, as before. */
static _Atomic unsigned snap_seq;
static float snap_sx = 1.0f, snap_sy = 1.0f, snap_ox, snap_oy;

static void publish_menu_transform(void)
{
    float sx = 1.0f, sy = 1.0f, ox = 0.0f, oy = 0.0f;
    if (B.rt_w > 0 && B.rt_h > 0 && B.vp_w > 0 && B.vp_h > 0) {
        if (B.menu_fit && menu_w > 0 && menu_h > 0) {
            sx = (float)menu_w / (float)B.rt_w;
            sy = (float)menu_h / (float)B.rt_h;
            ox = (float)menu_x + menu_art_shift() * sx;
            oy = (float)(B.fb_h - (menu_y + menu_h));
        } else {
            sx = (float)B.vp_w / (float)B.rt_w;
            sy = (float)B.vp_h / (float)B.rt_h;
            ox = (float)B.vp_x;
            oy = (float)(B.fb_h - (B.vp_y + B.vp_h));
        }
    }
    atomic_fetch_add_explicit(&snap_seq, 1u, memory_order_acq_rel);   /* odd: writing */
    snap_sx = sx;
    snap_sy = sy;
    snap_ox = ox;
    snap_oy = oy;
    atomic_fetch_add_explicit(&snap_seq, 1u, memory_order_acq_rel);   /* even: stable */
}

void bk_params(const void *p)
{
    B = *(const FrameParams *)p;
    fit_2d_rect(B.vp_x, B.vp_y, B.vp_w, B.vp_h, &menu_x, &menu_y, &menu_w, &menu_h);
    publish_menu_transform();
}

/* State setup and draw-call time (single thread with timing on). */
static uint64_t t_state_us, t_gl_us;

static uint64_t bk_now(void)
{
    return B.timing ? win32_perf_counter() : 0u;
}

void bk_take_timing(uint64_t *state_us, uint64_t *gl_us)
{
    *state_us = t_state_us;
    *gl_us = t_gl_us;
    t_state_us = t_gl_us = 0;
}

/* Fit the render target's aspect inside the viewport (vx,vy,vw,vh),
 * centred, into (*ox,*oy,*ow,*oh). The 2D rect: menus and the HUD keep
 * the target's proportions instead of stretching. On a widescreen phone
 * (viewport wider than 4:3) the height limits, so the rect is full height
 * with bars left and right; that is the big-not-stretched menu area. */
static void fit_2d_rect(int vx, int vy, int vw, int vh, int *ox, int *oy, int *ow, int *oh)
{
    int w = vw, h = vh, x = vx, y = vy;
    if (B.rt_w > 0 && B.rt_h > 0 && (int64_t)B.rt_w * vh != (int64_t)B.rt_h * vw) {
        if ((int64_t)vw * B.rt_h > (int64_t)vh * B.rt_w) {
            /* Viewport wider than the target: height limits. */
            w = (int)((int64_t)vh * B.rt_w / B.rt_h);
            x = vx + (vw - w) / 2;
        } else {
            /* Viewport taller than the target: width limits. */
            h = (int)((int64_t)vw * B.rt_h / B.rt_w);
            y = vy + (vh - h) / 2;
        }
    }
    *ox = x;
    *oy = y;
    *ow = w;
    *oh = h;
}

/* The menu transform (see render_backend.h): game coords (y down) to
 * drawable pixels (y down), uniform scale, via the same fitted rect.
 * While a menu is up (B.menu_fit) the menu rect is the fitted near-4:3
 * rect -- the same rect load_screen_ortho draws the menu's 2D art in --
 * so drawing and hit-testing cannot drift apart. Otherwise the menu
 * rect is the whole game viewport, as before. */
void render_backend_menu_transform(float *scale_x, float *scale_y, float *offset_x, float *offset_y)
{
    /* Read the snapshot bk_params published (see above): the same
     * fitted-rect or full-viewport numbers the backend draws with,
     * derived from the actual drawable/viewport/render target on
     * every params change -- never a hardcoded size or a cached scale
     * from a previous resolution. Retry while a publish is in flight
     * so the four values always come from one params set. */
    for (;;) {
        unsigned seq = atomic_load_explicit(&snap_seq, memory_order_acquire);
        if (seq & 1u)
            continue;
        float sx = snap_sx, sy = snap_sy, ox = snap_ox, oy = snap_oy;
        atomic_thread_fence(memory_order_acquire);
        if (atomic_load_explicit(&snap_seq, memory_order_acquire) == seq) {
            *scale_x = sx;
            *scale_y = sy;
            *offset_x = ox;
            *offset_y = oy;
            return;
        }
    }
}


/* ---- GL state cache ------------------------------------------------------
 * D3D state is re-applied before every draw. Forwarding redundant calls is
 * cheap on desktop GL but on vitaGL most of them invalidate the generated
 * fixed-function shaders, so only real changes reach GL.
 */
#define CACHE_SLOTS 128
typedef struct CacheSlot {
    uint32_t key;
    int valid;
    uint32_t w[4];   /* the float values' bits */
} CacheSlot;
static CacheSlot cache[CACHE_SLOTS];
static GLenum cur_unit = GL_TEXTURE0, cur_client_unit = GL_TEXTURE0;

/* Changes of the state apply_states sets (capabilities other than texturing,
 * blend/depth/alpha/cull/shading/polygon settings, fog): apply_states is skipped
 * while its inputs and this count are what they were after its last run. */
static uint32_t rs_changes;

static inline int rs_key(uint32_t key)
{
    uint32_t fam = key >> 28;
    return (fam == 1u && (key & 0xFFFFu) != GL_TEXTURE_2D) || fam == 3u || fam == 5u;
}

/* Returns 1 if the value changed (and records it). Called dozens of times per
 * draw with a constant n: inlined, and the values compare as words. */
static inline __attribute__((always_inline)) int cache_set(uint32_t key, const float *v, int n)
{
    uint32_t w[4];
    memcpy(w, v, (size_t)n * sizeof(float));
    uint32_t h = (key * 2654435761u) >> 25;   /* 7 bits */
    for (uint32_t i = 0; i < CACHE_SLOTS; i++) {
        CacheSlot *s = &cache[(h + i) % CACHE_SLOTS];
        if (s->valid && s->key == key) {
            int same = 1;
            for (int k = 0; k < n; k++)
                same &= s->w[k] == w[k];
            if (same)
                return 0;
            for (int k = 0; k < n; k++)
                s->w[k] = w[k];
            rs_changes += (uint32_t)rs_key(key);
            return 1;
        }
        if (!s->valid) {
            s->valid = 1;
            s->key = key;
            for (int k = 0; k < 4; k++)
                s->w[k] = k < n ? w[k] : 0u;
            rs_changes += (uint32_t)rs_key(key);
            return 1;
        }
    }
    rs_changes++;
    return 1;   /* table full: never skip */
}

static uint32_t unit_key(GLenum cap)
{
    /* Per-unit capabilities carry the unit in the high bits. */
    if (cap == GL_TEXTURE_2D)
        return cap | ((uint32_t)(cur_unit - GL_TEXTURE0) << 24);
    if (cap == GL_TEXTURE_COORD_ARRAY)
        return cap | ((uint32_t)(cur_client_unit - GL_TEXTURE0) << 24);
    return cap;
}

/* The capabilities and client arrays set for every draw have their own slots
 * (0 unknown, 1 off, 2 on): no hashing on the way. Others use the cache. */
static uint8_t enable_slots[11], client_slots[6];

static int enable_slot(GLenum cap)
{
    switch (cap) {
    case GL_DEPTH_TEST: return 0;
    case GL_BLEND: return 1;
    case GL_ALPHA_TEST: return 2;
    case GL_CULL_FACE: return 3;
    case GL_FOG: return 4;
    case GL_LIGHTING: return 5;
    case GL_COLOR_MATERIAL: return 6;
    case GL_NORMALIZE: return 7;
    case GL_SCISSOR_TEST: return 8;
    case GL_TEXTURE_2D: return cur_unit == GL_TEXTURE0 ? 9 : cur_unit == GL_TEXTURE1 ? 10 : -1;
    default: return -1;
    }
}

static int client_slot(GLenum cap)
{
    switch (cap) {
    case GL_VERTEX_ARRAY: return 0;
    case GL_NORMAL_ARRAY: return 1;
    case GL_COLOR_ARRAY: return 2;
#if defined(GL_FOG_COORDINATE_ARRAY)
    case GL_FOG_COORDINATE_ARRAY: return 3;
#endif
    case GL_TEXTURE_COORD_ARRAY:
        return cur_client_unit == GL_TEXTURE0 ? 4 : cur_client_unit == GL_TEXTURE1 ? 5 : -1;
    default: return -1;
    }
}

static void c_enable(GLenum cap, int on)
{
    const int slot = enable_slot(cap);
    if (slot >= 0) {
        const uint8_t want = on ? 2u : 1u;
        if (enable_slots[slot] == want)
            return;
        enable_slots[slot] = want;
        rs_changes += cap != GL_TEXTURE_2D;
    } else {
        float v = (float)on;
        if (!cache_set(0x10000000u ^ unit_key(cap), &v, 1))
            return;
    }
    if (on)
        (glEnable)(cap);
    else
        (glDisable)(cap);
}

static void c_client(GLenum cap, int on)
{
    const int slot = client_slot(cap);
    if (slot >= 0) {
        const uint8_t want = on ? 2u : 1u;
        if (client_slots[slot] == want)
            return;
        client_slots[slot] = want;
    } else {
        float v = (float)on;
        if (!cache_set(0x20000000u ^ unit_key(cap), &v, 1))
            return;
    }
    if (on)
        (glEnableClientState)(cap);
    else
        (glDisableClientState)(cap);
}

static void c_blend(GLenum s, GLenum d)
{
    float v[2] = { (float)s, (float)d };
    if (cache_set(0x30000001u, v, 2))
        (glBlendFunc)(s, d);
}

static void c_depthfunc(GLenum f)
{
    float v = (float)f;
    if (cache_set(0x30000002u, &v, 1))
        (glDepthFunc)(f);
}

static void c_depthmask(GLboolean m)
{
    float v = (float)m;
    if (cache_set(0x30000003u, &v, 1))
        (glDepthMask)(m);
}

static void c_alphafunc(GLenum f, GLfloat ref)
{
    float v[2] = { (float)f, ref };
    if (cache_set(0x30000004u, v, 2)) {
        (glAlphaFunc)(f, ref);
#if defined(__vita__)
        /* Audit experiment (diagnostic mode 8): refresh fragment uniforms through
         * glUseProgram(0). Off by default: together with modes 9 and 10 it turned
         * the terrain and sky white. */
        if (B.diag == DIAG_USEPROGRAM)
            glUseProgram(0);
#endif
    }
}

static void c_cullface(GLenum m)
{
    float v = (float)m;
    if (cache_set(0x30000005u, &v, 1))
        (glCullFace)(m);
}

static void c_frontface(GLenum m)
{
    float v = (float)m;
    if (cache_set(0x30000006u, &v, 1))
        (glFrontFace)(m);
}

static void c_shademodel(GLenum m)
{
    float v = (float)m;
    if (cache_set(0x30000007u, &v, 1))
        (glShadeModel)(m);
}

static void c_polygonmode(GLenum face, GLenum m)
{
    float v = (float)m;
    (void)face;
    if (cache_set(0x30000008u, &v, 1))
        (glPolygonMode)(GL_FRONT_AND_BACK, m);
}

static void c_activetexture(GLenum u)
{
    if (u != cur_unit) {
        cur_unit = u;
        (glActiveTexture)(u);
    }
}

static void c_clientactivetexture(GLenum u)
{
    if (u != cur_client_unit) {
        cur_client_unit = u;
        (glClientActiveTexture)(u);
    }
}

/* Combiner setup last sent to each texture unit by apply_stages (see there). */
static struct {
    int valid;
    uint32_t colorop, colorarg1, colorarg2, alphaop, alphaarg1, alphaarg2, factor;
} stage_env[MAX_STAGES];
static int in_stage_env;   /* apply_stages is sending a combiner setup */

static void stage_env_touched(void)
{
    uint32_t u = (uint32_t)(cur_unit - GL_TEXTURE0);
    if (!in_stage_env && u < MAX_STAGES)
        stage_env[u].valid = 0;
}

static void c_texenvi(GLenum target, GLenum pname, GLint value)
{
    stage_env_touched();
    float v = (float)value;
    if (cache_set(0x40000000u ^ ((uint32_t)(cur_unit - GL_TEXTURE0) << 20) ^ pname, &v, 1))
        (glTexEnvi)(target, pname, value);
}

static void c_texenvfv(GLenum target, GLenum pname, const GLfloat *value)
{
    stage_env_touched();
    if (cache_set(0x40000000u ^ ((uint32_t)(cur_unit - GL_TEXTURE0) << 20) ^ pname, value, 4)) {
        GLfloat v[4];   /* vitaGL takes a non-const pointer */
        memcpy(v, value, sizeof(v));
        (glTexEnvfv)(target, pname, v);
#if defined(__vita__)
        if (B.diag == DIAG_USEPROGRAM)
            glUseProgram(0);   /* refresh fragment uniforms (combiner scale/color) */
#endif
    }
}

static void c_fogi(GLenum pname, GLint value)
{
    float v = (float)value;
    if (cache_set(0x50000000u ^ pname, &v, 1))
        (glFogi)(pname, value);
}

static void c_fogf(GLenum pname, GLfloat value)
{
    if (cache_set(0x50000000u ^ pname, &value, 1))
        (glFogf)(pname, value);
}

static void c_fogfv(GLenum pname, const GLfloat *value)
{
    if (cache_set(0x50000000u ^ pname, value, 4))
        (glFogfv)(pname, value);
}

#define glEnable(c) c_enable(c, 1)
#define glDisable(c) c_enable(c, 0)
#define glEnableClientState(c) c_client(c, 1)
#define glDisableClientState(c) c_client(c, 0)
#define glBlendFunc c_blend
#define glDepthFunc c_depthfunc
#define glDepthMask c_depthmask
#define glAlphaFunc c_alphafunc
#define glCullFace c_cullface
#define glFrontFace c_frontface
#define glShadeModel c_shademodel
#define glPolygonMode c_polygonmode
#define glActiveTexture c_activetexture
#define glClientActiveTexture c_clientactivetexture
#define glTexEnvi c_texenvi
#define glTexEnvfv c_texenvfv
#define glFogi c_fogi
#define glFogf c_fogf
#define glFogfv c_fogfv

/* Viewport, depth range and matrices: vitaGL recomputes the MVP (and the normal
 * matrix when lighting) and re-uploads the vertex uniforms after every load, so
 * identical reloads between draws are skipped. All matrix loads must go
 * through c_load_matrix (no glLoadIdentity/glOrtho/glMultMatrix elsewhere). */
static struct {
    int vp_valid, dr_valid, proj_valid, mv_valid, mode_valid;
    GLint vp[4];
    float dr[2];
    float proj[16], mv[16];
    GLenum mode;
} mcache;

static void c_viewport(GLint x, GLint y, GLsizei w, GLsizei h)
{
    if (mcache.vp_valid && mcache.vp[0] == x && mcache.vp[1] == y && mcache.vp[2] == w && mcache.vp[3] == h)
        return;
    mcache.vp_valid = 1;
    mcache.vp[0] = x;
    mcache.vp[1] = y;
    mcache.vp[2] = w;
    mcache.vp[3] = h;
    (glViewport)(x, y, w, h);
}

static void c_depthrange(float n, float f)
{
    if (mcache.dr_valid && mcache.dr[0] == n && mcache.dr[1] == f)
        return;
    mcache.dr_valid = 1;
    mcache.dr[0] = n;
    mcache.dr[1] = f;
    (glDepthRange)(n, f);
}

/* 4x4 matrices copied and compared inline: on the Vita memcpy and memset are
 * calls into SceLibKernel, several per draw otherwise. */
typedef struct Mat4 {
    float m[16];
} Mat4;

static inline void mat_copy(float *d, const float *s)
{
    *(Mat4 *)d = *(const Mat4 *)s;
}

static inline int mat_equal(const float *a, const float *b)
{
    const uint32_t *x = (const uint32_t *)a, *y = (const uint32_t *)b;
    uint32_t diff = 0;
    for (int i = 0; i < 16; i++)
        diff |= x[i] ^ y[i];
    return diff == 0;
}

static void mat_mul(const float *a, const float *b, float *out)
{
    float r[16];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            r[i * 4 + j] = a[i * 4 + 0] * b[0 * 4 + j] + a[i * 4 + 1] * b[1 * 4 + j] +
                           a[i * 4 + 2] * b[2 * 4 + j] + a[i * 4 + 3] * b[3 * 4 + j];
    mat_copy(out, r);
}

/* Loads `m` into the projection or modelview matrix; leaves that matrix mode current. */
static void c_load_matrix(GLenum mode, const float *m)
{
    int proj = mode == GL_PROJECTION;
    float *slot = proj ? mcache.proj : mcache.mv;
    int *valid = proj ? &mcache.proj_valid : &mcache.mv_valid;
    if (!mcache.mode_valid || mcache.mode != mode) {
        mcache.mode_valid = 1;
        mcache.mode = mode;
        glMatrixMode(mode);
    }
    if (*valid && mat_equal(slot, m))
        return;
    mat_copy(slot, m);
    *valid = 1;
    glLoadMatrixf(m);
}

/* Column-major glOrtho matrix (computed in double like the GL call). */
static void ortho_matrix(double l, double r, double b, double t, double n, double f, float *m)
{
    memset(m, 0, 16 * sizeof(float));
    m[0] = (float)(2.0 / (r - l));
    m[5] = (float)(2.0 / (t - b));
    m[10] = (float)(-2.0 / (f - n));
    m[12] = (float)(-(r + l) / (r - l));
    m[13] = (float)(-(t + b) / (t - b));
    m[14] = (float)(-(f + n) / (f - n));
    m[15] = 1.0f;
}

static const float identity_matrix[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };

/* Current color (vitaGL re-uploads fragment uniforms on every change). GL leaves
 * the current color undefined after a draw with a color array, so such draws
 * reset the cache (color_cache_valid = 0). */
static float color_cache[4];
static int color_cache_valid;

static void c_color(float r, float g, float b, float a)
{
    if (color_cache_valid && color_cache[0] == r && color_cache[1] == g && color_cache[2] == b && color_cache[3] == a)
        return;
    color_cache_valid = 1;
    color_cache[0] = r;
    color_cache[1] = g;
    color_cache[2] = b;
    color_cache[3] = a;
    (glColor4f)(r, g, b, a);
}
#define glColor4f c_color

/* Paint the area outside the game image black (glClear alone is not reliable
 * outside the viewport on vitaGL). */
void bk_bars(const void *unused)
{
    (void)unused;
    if (B.vp_w == B.fb_w && B.vp_h == B.fb_h)
        return;
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glActiveTexture(GL_TEXTURE1);
    glDisable(GL_TEXTURE_2D);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_TEXTURE_2D);
    c_viewport(0, 0, B.fb_w, B.fb_h);
    float m[16];
    ortho_matrix(0, B.fb_w, 0, B.fb_h, -1, 1, m);
    c_load_matrix(GL_PROJECTION, m);
    c_load_matrix(GL_MODELVIEW, identity_matrix);
    c_color(0, 0, 0, 1);
    float x0 = (float)B.vp_x, x1 = (float)(B.vp_x + B.vp_w), y0 = (float)B.vp_y, y1 = (float)(B.vp_y + B.vp_h);
    float w = (float)B.fb_w, h = (float)B.fb_h;
    const float quads[4][4] = { { 0, 0, x0, h }, { x1, 0, w, h }, { 0, 0, w, y0 }, { 0, y1, w, h } };
    glBegin(GL_QUADS);
    for (int i = 0; i < 4; i++) {
        glVertex2f(quads[i][0], quads[i][1]);
        glVertex2f(quads[i][2], quads[i][1]);
        glVertex2f(quads[i][2], quads[i][3]);
        glVertex2f(quads[i][0], quads[i][3]);
    }
    glEnd();
}

/* Menu side fill, the guarantee behind the two-layer menu: if no
 * full-target backdrop covered the viewport this frame, extend the
 * 640x480 menu art's edge strips over the sides as a blurred ambient
 * extension instead of leaving the clear showing. Covers both
 * shapes: a 4:3 guest mode fitted in a wide viewport, and a wide guest
 * mode with the 640x480 art centred in it. Pause menus keep the 3D
 * scene at their sides (menu_over_gameplay) and the map computer never
 * sets menu_fit, so neither is touched. Touch is untouched: the UI
 * still draws in its rect and the published transform is unchanged.
 * Queued once per present from render_present, which is also the reset
 * point for frame_backdrop_seen.
 *
 * In a wide guest mode the sides hold the guest's tiled wall texture
 * (non-uniform, so the uniform-side test alone would leave the grid):
 * left/right are therefore always covered on a standalone wide menu,
 * unless a lone opaque backdrop already filled the viewport. The
 * ambient extension replaces the tiling with a smooth continuation
 * of the centred art. Two failure modes from the first version are
 * handled here:
 *  - glCopyTexImage2D of an NPOT strip under gl4es/GLES2 silently left
 *    an incomplete texture, which sampled as pure white bands. The
 *    strip now goes through glReadPixels + glTexImage2D (the upload
 *    path blits and the overlay font already prove), downsampled to a
 *    power-of-two size.
 *  - A side the guest already drew into (wide-mode background/logo
 *    extending past the centred art window) must not be painted over:
 *    each side is sampled first and only a uniform (clear-colour) side
 *    is filled.
 *
 * The first fill stretched one 64px edge strip across the whole side
 * (~481px on Ray's phone): a 7.5x horizontal stretch, so both sides
 * read as smeared streaks with a visible seam where the texture
 * character changed, and any foreground inside the strip (the green
 * OK/Cancel text sits within 64px of the Select Mission art's right
 * edge) was mirrored to the far screen edge as a bright green glitch.
 * Stretching the guest's background draw instead is not clean either:
 * the background is a full-target tiled wall (already full-viewport;
 * un-repeating its UVs would blow the grain up ~10x), and the art
 * window's background is baked into the composed picture with the
 * logo/panel, so it cannot be stretched separately. Cover-fitting the
 * whole art blurred would drag panel/logo colours to the seam.
 *
 * The second fill continued the art at natural scale, mirroring a
 * cleaned 128px strip segment by segment. On device that still read
 * as a kaleidoscope: every 128px segment join is a visible vertical
 * seam, the wall motifs repeat symmetrically on both sides, and the
 * cursor's black outline/shadow -- neither bright nor saturated, so
 * the foreground cleaning missed it -- repeated as black cursor-shaped
 * blobs. Any repeated copy of the strip has all three failure modes,
 * so the fill no longer repeats anything.
 *
 * The fill is now an ambient extension: the 128px edge strip is
 * reduced on the CPU to a 32 (distance from the art edge) x 128
 * (along the edge) texture of per-cell medians with foreground pixels
 * excluded outright (bright, saturated, or near-black: cursor body,
 * outline and shadow, text, panel, logo), empty cells diffused in
 * from their neighbours, outliers clamped toward a blurred reference,
 * then blurred hard in both axes. One quad per side stretches that
 * texture across the side -- no segments, so no joins; no repeats,
 * so no symmetry or repeated motifs; foreground never enters the
 * average, so no cursor/text ghosts. Colour at the seam is the
 * blurred edge column (full brightness, per-row vertical profile
 * preserved), fading with distance toward the strip's per-row ambient
 * average, darkening to 70% and desaturating toward the screen edge,
 * so the sides read as a soft vignette continuation of the menu
 * background rather than a pattern. bk_menu_fill runs at present,
 * after the guest cursor sprite is already in the framebuffer, so
 * there is no pre-cursor sample to take; exclusion plus median plus
 * blur is what keeps the cursor out. */
static void ptr_cache_reset(void);
static unsigned char *fill_src, *fill_dst;
static size_t fill_src_cap, fill_dst_cap;

static int fill_reserve(unsigned char **buf, size_t *cap, size_t need)
{
    if (*cap >= need)
        return 1;
    unsigned char *p = realloc(*buf, need);
    if (!p)
        return 0;
    *buf = p;
    *cap = need;
    return 1;
}

/* 1 when the rect already holds varied guest content (not a uniform
 * clear): samples three lines across it and looks at luminance range. */
static int fill_side_has_content(int x0, int y0, int x1, int y1, int vertical)
{
    int w = x1 - x0, h = y1 - y0;
    if (w <= 0 || h <= 0)
        return 0;
    int lines = vertical ? h : w;
    if (!fill_reserve(&fill_src, &fill_src_cap, (size_t)lines * 4u))
        return 0;
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    for (int i = 0; i < 3; i++) {
        int lo = 255, hi = 0;
        if (vertical) {
            int x = x0 + (w - 1) * i / 2;
            glReadPixels(x, y0, 1, h, GL_RGBA, GL_UNSIGNED_BYTE, fill_src);
        } else {
            int y = y0 + (h - 1) * i / 2;
            glReadPixels(x0, y, w, 1, GL_RGBA, GL_UNSIGNED_BYTE, fill_src);
        }
        for (int j = 0; j < lines; j++) {
            const unsigned char *p = fill_src + (size_t)j * 4u;
            int lum = (p[0] * 3 + p[1] * 6 + p[2]) / 10;
            if (lum < lo) lo = lum;
            if (lum > hi) hi = lum;
        }
        if (hi - lo > 32)
            return 1;
    }
    return 0;
}

/* 1 when a strip pixel is foreground, not menu background, and must
 * never enter the ambient average: bright (cursor body, logo, white
 * text), saturated (green panel/text, amber text), or near-black
 * (cursor outline/shadow -- the pixels the old cleaning missed, which
 * then repeated as black blobs). The wall background is dark,
 * desaturated and mid-luminance, so it passes all three tests. */
static int fill_pixel_foreground(const unsigned char *p)
{
    int r = p[0], g = p[1], b = p[2];
    int lum = (r * 3 + g * 6 + b) / 10;
    int hi = r > g ? (r > b ? r : b) : (g > b ? g : b);
    int lo = r < g ? (r < b ? r : b) : (g < b ? g : b);
    return lum > 165 || lum < 16 || (hi - lo > 80 && lum > 50);
}

/* Ambient texture geometry: 32 texels of distance from the art edge,
 * 128 along it (both powers of two for gl4es/GLES2). Stretched over a
 * ~481x1080 side that is one texel per ~15x8 display pixels -- far
 * below the blur scale, so bilinear sampling stays smooth. */
#define FILL_DIST 32
#define FILL_ALONG 128
static float fill_grid[FILL_ALONG][FILL_DIST][3];
static float fill_tmp[FILL_ALONG][FILL_DIST][3];
static unsigned char fill_valid[FILL_ALONG][FILL_DIST];

static unsigned char fill_median(unsigned char *v, int n)
{
    for (int i = 1; i < n; i++) {
        unsigned char x = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > x) {
            v[j + 1] = v[j];
            j--;
        }
        v[j + 1] = x;
    }
    return v[n / 2];
}

/* Separable box blur of fill_grid into fill_tmp (edge-clamped), radius
 * rd along the distance axis and ra along the edge. */
static void fill_blur(int rd, int ra)
{
    static float row[FILL_ALONG][FILL_DIST][3];
    for (int a = 0; a < FILL_ALONG; a++)
        for (int d = 0; d < FILL_DIST; d++)
            for (int c = 0; c < 3; c++) {
                float sum = 0.0f;
                for (int k = -rd; k <= rd; k++) {
                    int dd = d + k;
                    if (dd < 0) dd = 0;
                    if (dd >= FILL_DIST) dd = FILL_DIST - 1;
                    sum += fill_grid[a][dd][c];
                }
                row[a][d][c] = sum / (float)(2 * rd + 1);
            }
    for (int a = 0; a < FILL_ALONG; a++)
        for (int d = 0; d < FILL_DIST; d++)
            for (int c = 0; c < 3; c++) {
                float sum = 0.0f;
                for (int k = -ra; k <= ra; k++) {
                    int aa = a + k;
                    if (aa < 0) aa = 0;
                    if (aa >= FILL_ALONG) aa = FILL_ALONG - 1;
                    sum += row[aa][d][c];
                }
                fill_tmp[a][d][c] = sum / (float)(2 * ra + 1);
            }
}

/* Read the edge strip back and upload it as the ambient texture (see
 * the bk_menu_fill comment). The strip rect is (sx, sy, sw, sh) in
 * framebuffer pixels; vertical says the distance axis runs along x
 * (left/right sides, distance into the art from its edge column) as
 * opposed to y (bottom/top sides); edge_high says the art edge is at
 * the high end of that axis (right/top). The uploaded texture always
 * has u = distance from the edge (0 at the seam) and v = position
 * along the edge (0 at the bottom for left/right, at the left for
 * bottom/top), so each side is one quad with permuted UVs.
 * Returns 0 on allocation failure. */
static int fill_upload_ambient(int sx, int sy, int sw, int sh,
                               int vertical, int edge_high)
{
    if (!fill_reserve(&fill_src, &fill_src_cap, (size_t)sw * (size_t)sh * 4u) ||
        !fill_reserve(&fill_dst, &fill_dst_cap,
                      (size_t)FILL_DIST * (size_t)FILL_ALONG * 4u))
        return 0;
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(sx, sy, sw, sh, GL_RGBA, GL_UNSIGNED_BYTE, fill_src);
    int dist_len = vertical ? sw : sh;
    int along_len = vertical ? sh : sw;
    /* Safety: on a hypothetical bright/saturated backdrop almost
     * every pixel would count as foreground and the ambient would
     * collapse to black. If the strip is nearly all foreground, it
     * IS the background: sample it unfiltered instead. */
    int fg = 0, sampled = 0;
    for (int y = 0; y < sh; y += 7)
        for (int x = 0; x < sw; x += 7) {
            fg += fill_pixel_foreground(
                fill_src + ((size_t)y * (size_t)sw + (size_t)x) * 4u);
            sampled++;
        }
    int exclude_fg = sampled == 0 || fg * 10 < sampled * 9;
    /* Per-cell median of the background pixels only. A median (not a
     * mean) so a cursor covering part of a cell cannot tint it, and
     * foreground exclusion so its outline/shadow cannot either. */
    for (int a = 0; a < FILL_ALONG; a++) {
        int a0 = a * along_len / FILL_ALONG;
        int a1 = (a + 1) * along_len / FILL_ALONG;
        if (a1 <= a0) a1 = a0 + 1;
        int astep = (a1 - a0 + 7) / 8;
        for (int d = 0; d < FILL_DIST; d++) {
            int d0 = d * dist_len / FILL_DIST;
            int d1 = (d + 1) * dist_len / FILL_DIST;
            if (d1 <= d0) d1 = d0 + 1;
            int dstep = (d1 - d0 + 7) / 8;
            unsigned char rs[64], gs[64], bs[64];
            int n = 0;
            for (int sa = a0; sa < a1 && n < 64; sa += astep)
                for (int sd = d0; sd < d1 && n < 64; sd += dstep) {
                    int ld = edge_high ? dist_len - 1 - sd : sd;
                    int x = vertical ? ld : sa;
                    int y = vertical ? sa : ld;
                    const unsigned char *p =
                        fill_src + ((size_t)y * (size_t)sw + (size_t)x) * 4u;
                    if (exclude_fg && fill_pixel_foreground(p))
                        continue;
                    rs[n] = p[0];
                    gs[n] = p[1];
                    bs[n] = p[2];
                    n++;
                }
            fill_valid[a][d] = n > 0;
            if (n > 0) {
                fill_grid[a][d][0] = (float)fill_median(rs, n);
                fill_grid[a][d][1] = (float)fill_median(gs, n);
                fill_grid[a][d][2] = (float)fill_median(bs, n);
            }
        }
    }
    /* Cells that were all foreground (cursor body, a text glyph)
     * diffuse in from their neighbours: background interpolation, no
     * hole and no shape left behind. */
    for (int iter = 0; iter < FILL_ALONG; iter++) {
        int filled = 0, remaining = 0;
        for (int a = 0; a < FILL_ALONG; a++)
            for (int d = 0; d < FILL_DIST; d++) {
                if (fill_valid[a][d])
                    continue;
                float sum[3] = { 0.0f, 0.0f, 0.0f };
                int cnt = 0;
                const int da[4] = { -1, 1, 0, 0 };
                const int dd[4] = { 0, 0, -1, 1 };
                for (int k = 0; k < 4; k++) {
                    int aa = a + da[k], ddd = d + dd[k];
                    if (aa < 0 || aa >= FILL_ALONG || ddd < 0 || ddd >= FILL_DIST)
                        continue;
                    if (!fill_valid[aa][ddd])
                        continue;
                    for (int c = 0; c < 3; c++)
                        sum[c] += fill_grid[aa][ddd][c];
                    cnt++;
                }
                if (cnt > 0) {
                    for (int c = 0; c < 3; c++)
                        fill_grid[a][d][c] = sum[c] / (float)cnt;
                    fill_valid[a][d] = 2;   /* usable, but not a source yet */
                    filled++;
                } else {
                    remaining++;
                }
            }
        for (int a = 0; a < FILL_ALONG; a++)
            for (int d = 0; d < FILL_DIST; d++)
                if (fill_valid[a][d] == 2)
                    fill_valid[a][d] = 1;
        if (!remaining || !filled)
            break;
    }
    /* Clamp outliers (a cursor shadow grey enough to pass as
     * background, a wireframe line, a dark wall spot) toward a blurred
     * reference, then blur hard twice. What survives is only the
     * strip's slow colour variation. */
    fill_blur(3, 5);
    for (int a = 0; a < FILL_ALONG; a++)
        for (int d = 0; d < FILL_DIST; d++)
            for (int c = 0; c < 3; c++) {
                float ref = fill_tmp[a][d][c];
                float v = fill_grid[a][d][c];
                if (v > ref + 26.0f) v = ref + 26.0f;
                if (v < ref - 26.0f) v = ref - 26.0f;
                fill_grid[a][d][c] = v;
            }
    fill_blur(3, 5);
    memcpy(fill_grid, fill_tmp, sizeof fill_grid);
    fill_blur(3, 5);
    memcpy(fill_grid, fill_tmp, sizeof fill_grid);
    /* Bake the distance falloff: at the seam the blurred edge colour
     * at full brightness; toward the screen edge, fade to the strip's
     * per-row ambient average (vertical profile kept, pattern gone),
     * darken to 65% and desaturate, so the side reads as vignette. */
    for (int a = 0; a < FILL_ALONG; a++) {
        float avg[3] = { 0.0f, 0.0f, 0.0f };
        for (int d = 0; d < FILL_DIST; d++)
            for (int c = 0; c < 3; c++)
                avg[c] += fill_grid[a][d][c] / (float)FILL_DIST;
        for (int d = 0; d < FILL_DIST; d++) {
            float t = ((float)d + 0.5f) / (float)FILL_DIST;
            float ease = t * t * (3.0f - 2.0f * t);
            float fade = 0.75f * ease;
            float dark = 1.0f - 0.30f * ease;
            float col[3];
            for (int c = 0; c < 3; c++)
                col[c] = fill_grid[a][d][c] * (1.0f - fade) + avg[c] * fade;
            float lum = (col[0] * 3.0f + col[1] * 6.0f + col[2]) / 10.0f;
            unsigned char *dst = fill_dst +
                ((size_t)a * (size_t)FILL_DIST + (size_t)d) * 4u;
            for (int c = 0; c < 3; c++) {
                float v = (col[c] + (lum - col[c]) * 0.25f * t) * dark;
                if (v < 0.0f) v = 0.0f;
                if (v > 255.0f) v = 255.0f;
                dst[c] = (unsigned char)(v + 0.5f);
            }
            dst[3] = 255;
        }
    }
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, FILL_DIST, FILL_ALONG, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, fill_dst);
    return 1;
}

/* One side quad with explicit corner UVs (u = distance from the art
 * edge, v = along it; see fill_upload_ambient). The falloff is baked
 * into the texture, so the vertex colour is plain white. */
static void fill_quad_uv(float x0, float y0, float x1, float y1,
                         const float uv[4][2])
{
    glColor4f(1, 1, 1, 1);
    glBegin(GL_QUADS);
    glTexCoord2f(uv[0][0], uv[0][1]); glVertex2f(x0, y0);
    glTexCoord2f(uv[1][0], uv[1][1]); glVertex2f(x1, y0);
    glTexCoord2f(uv[2][0], uv[2][1]); glVertex2f(x1, y1);
    glTexCoord2f(uv[3][0], uv[3][1]); glVertex2f(x0, y1);
    glEnd();
}

void bk_menu_fill(const void *unused)
{
    (void)unused;
    int seen = frame_backdrop_seen;
    frame_backdrop_seen = 0;
#if defined(__vita__)
    (void)seen;   /* vitaGL framebuffer-copy support unverified: keep old look */
    return;
#else
    if (!B.menu_fit || B.menu_over_gameplay || seen)
        return;
    if (B.fb_w <= 0 || B.fb_h <= 0 || B.vp_w <= 0 || B.vp_h <= 0)
        return;
    /* The 640x480 menu art fitted inside the viewport (GL coords, y up). */
    int art_x, art_y, art_w, art_h;
    if ((int64_t)B.vp_w * 480 > (int64_t)B.vp_h * 640) {
        art_h = B.vp_h;
        art_w = (int)((int64_t)B.vp_h * 640 / 480);
        art_x = B.vp_x + (B.vp_w - art_w) / 2;
        art_y = B.vp_y;
    } else {
        art_w = B.vp_w;
        art_h = (int)((int64_t)B.vp_w * 480 / 640);
        art_x = B.vp_x;
        art_y = B.vp_y + (B.vp_h - art_h) / 2;
    }
    int left_w = art_x - B.vp_x;
    int right_w = (B.vp_x + B.vp_w) - (art_x + art_w);
    int bottom_h = art_y - B.vp_y;
    int top_h = (B.vp_y + B.vp_h) - (art_y + art_h);
    if (left_w <= 0 && right_w <= 0 && bottom_h <= 0 && top_h <= 0)
        return;
    /* Wide standalone menus: the sides are the guest's tiled wall
     * repeat, so cover them even though they are non-uniform. Narrower
     * targets keep the old rule -- only uniform sides are filled, and
     * guest content already there stays. */
    int wide_menu = (int64_t)B.rt_w * 480 > (int64_t)B.rt_h * 640;
    int fill_left = left_w > 0 &&
        (wide_menu ||
         !fill_side_has_content(B.vp_x, B.vp_y, art_x, B.vp_y + B.vp_h, 1));
    int fill_right = right_w > 0 &&
        (wide_menu ||
         !fill_side_has_content(art_x + art_w, B.vp_y, B.vp_x + B.vp_w,
                                B.vp_y + B.vp_h, 1));
    int fill_bottom = bottom_h > 0 &&
        !fill_side_has_content(art_x, B.vp_y, art_x + art_w, art_y, 0);
    int fill_top = top_h > 0 &&
        !fill_side_has_content(art_x, art_y + art_h, art_x + art_w,
                               B.vp_y + B.vp_h, 0);
    static int logged_key;
    int key = (B.fb_w << 8) ^ B.fb_h ^ (art_x << 4) ^ art_w ^
              (fill_left << 1) ^ (fill_right << 2) ^
              (fill_bottom << 3) ^ (fill_top << 4) ^ (wide_menu << 5);
    if (key != logged_key) {
        logged_key = key;
        rt_log("menu fill: fb=%dx%d vp=%d,%d %dx%d art=%d,%d %dx%d "
               "fill L%d R%d B%d T%d wide=%d shift=%.1f mode=ambient32x128 glerr=%u",
               B.fb_w, B.fb_h, B.vp_x, B.vp_y, B.vp_w, B.vp_h,
               art_x, art_y, art_w, art_h,
               fill_left, fill_right, fill_bottom, fill_top,
               wide_menu, (double)menu_art_shift(),
               (unsigned)glGetError());
    }
    if (!fill_left && !fill_right && !fill_bottom && !fill_top)
        return;
    if (!menu_fill_tex)
        glGenTextures(1, &menu_fill_tex);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glActiveTexture(GL_TEXTURE1);
    glDisable(GL_TEXTURE_2D);
    glActiveTexture(GL_TEXTURE0);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, menu_fill_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    /* MODULATE with white vertices: the distance falloff is baked
     * into the ambient texture. RGB/alpha scales stay 1 so no
     * combiner state leaks in. */
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
#if defined(GL_RGB_SCALE)
    glTexEnvi(GL_TEXTURE_ENV, GL_RGB_SCALE, 1);
#endif
#if defined(GL_ALPHA_SCALE)
    glTexEnvi(GL_TEXTURE_ENV, GL_ALPHA_SCALE, 1);
#endif
    glDisableClientState(GL_COLOR_ARRAY);
    glDisableClientState(GL_NORMAL_ARRAY);
    glDisableClientState(GL_TEXTURE_COORD_ARRAY);
    glDisableClientState(GL_VERTEX_ARRAY);
    ptr_cache_reset();
    c_viewport(0, 0, B.fb_w, B.fb_h);
    float m[16];
    ortho_matrix(0, B.fb_w, 0, B.fb_h, -1, 1, m);
    c_load_matrix(GL_PROJECTION, m);
    c_load_matrix(GL_MODELVIEW, identity_matrix);
    c_color(1, 1, 1, 1);
    /* Each side: read a 128px strip from the art edge, reduce it to
     * the ambient texture and stretch that across the side in one
     * quad (see fill_upload_ambient). The quad overlaps the art by a
     * pixel so no clear-colour hairline can open at the seam; the
     * texel there is the full-brightness blurred edge column. */
    const int strip = 128;
    if (fill_left) {
        int sw = strip;
        if (sw > art_w / 2) sw = art_w / 2;
        if (art_x + sw > B.fb_w) sw = B.fb_w - art_x;
        static const float uv[4][2] = { { 1, 0 }, { 0, 0 }, { 0, 1 }, { 1, 1 } };
        if (sw > 0 && fill_upload_ambient(art_x, art_y, sw, art_h, 1, 0))
            fill_quad_uv((float)B.vp_x, (float)B.vp_y,
                         (float)(art_x + 1), (float)(B.vp_y + B.vp_h), uv);
    }
    if (fill_right) {
        int sw = strip;
        if (sw > art_w / 2) sw = art_w / 2;
        int sx = art_x + art_w - sw;
        if (sx < 0) { sw += sx; sx = 0; }
        static const float uv[4][2] = { { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, 1 } };
        if (sw > 0 && fill_upload_ambient(sx, art_y, sw, art_h, 1, 1))
            fill_quad_uv((float)(art_x + art_w - 1), (float)B.vp_y,
                         (float)(B.vp_x + B.vp_w), (float)(B.vp_y + B.vp_h), uv);
    }
    if (fill_bottom) {
        int sh = strip;
        if (sh > art_h / 2) sh = art_h / 2;
        if (art_y + sh > B.fb_h) sh = B.fb_h - art_y;
        static const float uv[4][2] = { { 1, 0 }, { 1, 1 }, { 0, 1 }, { 0, 0 } };
        if (sh > 0 && fill_upload_ambient(art_x, art_y, art_w, sh, 0, 0))
            fill_quad_uv((float)art_x, (float)B.vp_y,
                         (float)(art_x + art_w), (float)(art_y + 1), uv);
    }
    if (fill_top) {
        int sh = strip;
        if (sh > art_h / 2) sh = art_h / 2;
        int sy = art_y + art_h - sh;
        if (sy < 0) { sh += sy; sy = 0; }
        static const float uv[4][2] = { { 0, 0 }, { 0, 1 }, { 1, 1 }, { 1, 0 } };
        if (sh > 0 && fill_upload_ambient(art_x, sy, art_w, sh, 0, 1))
            fill_quad_uv((float)art_x, (float)(art_y + art_h - 1),
                         (float)(art_x + art_w), (float)(B.vp_y + B.vp_h), uv);
    }
#endif
}

void bk_init(const void *unused)
{
    (void)unused;
    overlay_font_tex = 0;  /* GL context may have been recreated */
    menu_fill_tex = 0;
    frame_backdrop_seen = 0;
    c_viewport(0, 0, B.fb_w, B.fb_h);
    glClearColor(0, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

/* Game pixel rectangle -> GL window rectangle (y up). Every 3D draw asks for the
 * same rectangle: the last result is kept (the 64-bit divisions are library
 * calls on the Vita). */
static void to_fb(int32_t x, int32_t y, int32_t w, int32_t h, GLint *ox, GLint *oy, GLsizei *ow, GLsizei *oh)
{
    static int32_t key[10], out[4];
    static int valid;
    const int32_t k[10] = { x, y, w, h, B.vp_x, B.vp_y, B.vp_w, B.vp_h, B.rt_w, B.rt_h };
    int same = valid;
    for (int i = 0; i < 10; i++)
        same &= k[i] == key[i];
    if (same) {
        *ox = out[0];
        *oy = out[1];
        *ow = out[2];
        *oh = out[3];
        return;
    }
    int32_t x0 = (int32_t)((int64_t)x * B.vp_w / B.rt_w);
    int32_t x1 = (int32_t)((int64_t)(x + w) * B.vp_w / B.rt_w);
    int32_t y0 = (int32_t)((int64_t)y * B.vp_h / B.rt_h);
    int32_t y1 = (int32_t)((int64_t)(y + h) * B.vp_h / B.rt_h);
    *ox = B.vp_x + x0;
    *oy = B.vp_y + B.vp_h - y1;
    *ow = x1 - x0;
    *oh = y1 - y0;
    for (int i = 0; i < 10; i++)
        key[i] = k[i];
    out[0] = *ox;
    out[1] = *oy;
    out[2] = *ow;
    out[3] = *oh;
    valid = 1;
}

static int use_z_remap(void)
{
    return B.z_remap != (B.diag == DIAG_FLIP_ZREMAP);
}

/* Depth range for clip z in D3D form ([0,w]): GL maps NDC [-1,1] to [n,f], so
 * NDC [0,1] lands on [minz,maxz] with n = 2 minz - maxz. */
static void d3d_depth_range(float minz, float maxz)
{
    c_depthrange(2.0f * minz - maxz, maxz);
}

/* Does this pre-transformed draw cover (approximately) the whole render
 * target, as one quad? That is the menu backdrop / full-screen 2D image: it
 * is drawn stretched to fill the screen, while the UI box keeps the fitted
 * rect. The vertex positions are pre-transformed (x/w, y/w, z/w, 1/w), so the
 * screen point is p[0]/p[3], p[1]/p[3]. Every vertex must sit on a corner of
 * the bounds: a batch that merged the backdrop with smaller UI quads has
 * interior vertices and stays fitted (its UI keeps its proportions); only a
 * lone full-target quad -- the backdrop, or a full-screen dim -- goes
 * full-viewport. On Android the arrays are client memory (A.vbo == 0); a
 * buffer-object draw cannot be read here and is never a backdrop (on the
 * Vita it stays in the fitted rect). */
static int draw_is_full_target(const DrawCmd *d)
{
    if (!d->L.pretransformed || d->L.pos_size != 4 || d->nv == 0 || !d->A.pos)
        return 0;
    if (B.rt_w <= 0 || B.rt_h <= 0)
        return 0;
    float min_x = 1e9f, max_x = -1e9f, min_y = 1e9f, max_y = -1e9f;
    int stride = d->A.stride > 0 ? d->A.stride : (int)(4 * sizeof(float));
    const char *base = (const char *)d->A.pos;
    for (uint32_t i = 0; i < d->nv; i++) {
        const float *p = (const float *)(base + (size_t)i * (size_t)stride);
        float w = p[3];
        if (w == 0.0f)
            continue;
        float x = p[0] / w, y = p[1] / w;
        if (x < min_x)
            min_x = x;
        if (x > max_x)
            max_x = x;
        if (y < min_y)
            min_y = y;
        if (y > max_y)
            max_y = y;
    }
    if (min_x > max_x)
        return 0;
    /* Within a couple of game pixels of every edge, and every vertex a corner. */
    if (min_x > 2.0f || max_x < (float)B.rt_w - 2.0f || min_y > 2.0f || max_y < (float)B.rt_h - 2.0f)
        return 0;
    for (uint32_t i = 0; i < d->nv; i++) {
        const float *p = (const float *)(base + (size_t)i * (size_t)stride);
        float w = p[3];
        if (w == 0.0f)
            continue;
        float x = p[0] / w, y = p[1] / w;
        if ((x > min_x + 2.0f && x < max_x - 2.0f) || (y > min_y + 2.0f && y < max_y - 2.0f))
            return 0;
    }
    return 1;
}

/* 1 when a draw's stage-0 UVs span more than one texture repeat: a
 * single full-target quad can still be the guest's tiled wall (UVs
 * running past 1), not a composed backdrop image. Client arrays only;
 * buffer-object draws keep the old behaviour. */
static int draw_uv_repeats(const DrawCmd *d)
{
    if (!d->A.uv[0] || d->A.vbo || d->nv == 0)
        return 0;
    int stride = d->A.stride > 0 ? d->A.stride : 8;
    const char *base = (const char *)d->A.uv[0];
    float min_u = 1e9f, max_u = -1e9f, min_v = 1e9f, max_v = -1e9f;
    for (uint32_t i = 0; i < d->nv; i++) {
        const float *uv = (const float *)(base + (size_t)i * (size_t)stride);
        if (uv[0] < min_u) min_u = uv[0];
        if (uv[0] > max_u) max_u = uv[0];
        if (uv[1] < min_v) min_v = uv[1];
        if (uv[1] > max_v) max_v = uv[1];
    }
    return max_u - min_u > 1.02f || max_v - min_v > 1.02f;
}

/* Orthographic projection over the whole render target in D3D pixel coordinates.
 * D3D samples pixel centers at integer coordinates, GL at +0.5, so the image is
 * moved by half a pixel. When the game image is scaled up, though, every window
 * pixel samples the texture, not just the game pixel's center: a point-sampled
 * texture mapped one texel per pixel (font glyphs) then shows half a texel of the
 * neighbouring glyph along the edges. Such draws (texel_snap) skip the offset, so
 * each game pixel covers exactly one texel; they end up half a game pixel lower
 * and to the right. */
static void load_screen_ortho_mode(int texel_snap, int full)
{
    /* Two layers while a menu is up: a full-target draw (the menu backdrop)
     * fills the whole viewport, everything else goes into the fitted menu
     * rect -- the menu (green panel, text, cursor) sits centred at near-4:3
     * while the background behind it still fills the screen. The ortho stays
     * over the whole render target in both cases, so only the viewport
     * changes. 3D draws never come through here. */
    int ew = B.vp_w, eh = B.vp_h;
    if (B.menu_fit && !full && menu_w > 0 && menu_h > 0) {
        c_viewport(menu_x, menu_y, menu_w, menu_h);
        ew = menu_w;
        eh = menu_h;
    } else {
        c_viewport(B.vp_x, B.vp_y, B.vp_w, B.vp_h);
    }
    /* The half-pixel offset is in guest pixels: at a scaled viewport it
     * shifts pre-transformed draws right/down by more than a window
     * pixel (0.5 x 2.25 = 1.13), leaving the clear colour showing as a
     * pale line along the top and left edges. Only exact 1:1 keeps it;
     * scaled draws (texel_snap or not) use no offset, matching the
     * blit/overlay paths and the published touch transform. */
    (void)texel_snap;
    double off = (ew != B.rt_w || eh != B.rt_h) ? 0.0 : 0.5;
    /* Standalone wide menu: centre the 640-authored art window (see
     * menu_art_shift). Full-target backdrop/dim draws stay unshifted
     * and fill the viewport; bk_menu_fill covers tiled sides. */
    double shift = full ? 0.0 : (double)menu_art_shift();
    static int logged_off_key;
    int off_key = (B.rt_w << 16) ^ B.rt_h ^ (ew << 4) ^ eh ^ (off != 0.0) ^
                  ((int)shift << 8) ^ (full << 1);
    if (off_key != logged_off_key) {
        logged_off_key = off_key;
        rt_log("ortho: rt=%dx%d effvp=%dx%d off=%.3f shift=%.1f menu_fit=%d full=%d",
               B.rt_w, B.rt_h, ew, eh, off, shift, B.menu_fit, full);
    }
    float m[16];
    ortho_matrix(-shift - off, B.rt_w - shift - off, B.rt_h - off, -off, 0.0, -1.0, m);
    if (use_z_remap()) {
        c_depthrange(0.0f, 1.0f);
    } else {
        m[10] = 1.0f;   /* clip z = screen z */
        m[14] = 0.0f;
        d3d_depth_range(0.0f, 1.0f);
    }
    c_load_matrix(GL_PROJECTION, m);
    c_load_matrix(GL_MODELVIEW, identity_matrix);
}

/* 2D in the fitted menu rect (the UI box, text) unless it is a full-target
 * draw; blits call this and then force the full viewport themselves. */
static void load_screen_ortho(int texel_snap)
{
    load_screen_ortho_mode(texel_snap, 0);
}

void bk_clear(const void *p)
{
    const ClearCmd *c = p;
    if (c->mask & GL_COLOR_BUFFER_BIT) {
        glClearColor(c->color[0], c->color[1], c->color[2], c->color[3]);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    }
    if (c->mask & GL_DEPTH_BUFFER_BIT) {
        glClearDepth(c->z);
        glDepthMask(GL_TRUE);
    }
    /* vitaGL emulates the scissor by drawing a full-screen quad that obeys the
     * current depth state, so scissoring must never happen with depth writes on
     * unless depth is being cleared anyway, and is skipped for full clears. */
    for (uint32_t i = 0; i < c->n; i++) {
        if (c->r[i].full) {
            glDisable(GL_SCISSOR_TEST);
            glClear(c->mask);
            continue;
        }
        if (c->restore_mask)
            glDepthMask(GL_FALSE);
        glEnable(GL_SCISSOR_TEST);
        glScissor(c->r[i].x, c->r[i].y, c->r[i].w, c->r[i].h);
        glClear(c->mask);
        glDisable(GL_SCISSOR_TEST);
    }
    /* Depth mask is re-applied from the render state on the next draw. */
}

/* ---- 2D ----------------------------------------------------------------- */

static int blit_tex_w, blit_tex_h;

void bk_quad(const void *p)
{
    const QuadCmd *q = p;
    const int w = q->w, h = q->h;
    if (B.menu_fit && !q->blend && q->dr.l <= 2 && q->dr.t <= 2 &&
        q->dr.r >= B.rt_w - 2 && q->dr.b >= B.rt_h - 2)
        frame_backdrop_seen = 1;   /* opaque full-target blit already fills */
    glBindTexture(GL_TEXTURE_2D, rq_tex_name(q->tex));
#if defined(__vita__)
    /* vitaGL's glTexSubImage2D writes in place while earlier draws of this frame are
     * still queued on the GPU; a full glTexImage2D gets fresh storage. */
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, q->px);
    blit_tex_w = w;
    blit_tex_h = h;
#else
    if (w != blit_tex_w || h != blit_tex_h) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, q->px);
        blit_tex_w = w;
        blit_tex_h = h;
    } else {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, q->px);
    }
#endif
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    glActiveTexture(GL_TEXTURE1);
    glDisable(GL_TEXTURE_2D);
    glActiveTexture(GL_TEXTURE0);
    glEnable(GL_TEXTURE_2D);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glDisable(GL_SCISSOR_TEST);
    if (q->blend) {
        glEnable(GL_ALPHA_TEST);
        glAlphaFunc(GL_GREATER, 0.0f);
    } else {
        glDisable(GL_ALPHA_TEST);
    }
    glDisable(GL_BLEND);
    load_screen_ortho(0);
    /* A whole-target blit (loading screens, video) never uses the fitted
     * menu rect. A blit inside the 640-authored menu art window is menu
     * art, though: keep load_screen_ortho's centred transform so it moves
     * with the panel/text instead of staying anchored left. */
    float art_w = B.rt_h > 0 ? (float)B.rt_h * 640.0f / 480.0f : 0.0f;
    int menu_art_blit = menu_art_shift() > 0.0f && q->dr.l >= -2 &&
                        (float)q->dr.r <= art_w + 2.0f && q->dr.t >= -2 &&
                        q->dr.b <= B.rt_h + 2;
    if (!menu_art_blit) {
        c_viewport(B.vp_x, B.vp_y, B.vp_w, B.vp_h);
        float m[16];
        ortho_matrix(0, B.rt_w, B.rt_h, 0, -1, 1, m);
        c_load_matrix(GL_PROJECTION, m);
    }
    const Rect *sr = &q->sr, *dr = &q->dr;
    float u0 = (float)sr->l / (float)w, u1 = (float)sr->r / (float)w;
    float v0 = (float)sr->t / (float)h, v1 = (float)sr->b / (float)h;
    glBegin(GL_QUADS);
    glTexCoord2f(u0, v0);
    glVertex2f((float)dr->l, (float)dr->t);
    glTexCoord2f(u1, v0);
    glVertex2f((float)dr->r, (float)dr->t);
    glTexCoord2f(u1, v1);
    glVertex2f((float)dr->r, (float)dr->b);
    glTexCoord2f(u0, v1);
    glVertex2f((float)dr->l, (float)dr->b);
    glEnd();
}

/* ---- 3D state ----------------------------------------------------------- */

static GLenum gl_blend(uint32_t b)
{
    switch (b) {
    case 1: return GL_ZERO;
    case 2: return GL_ONE;
    case 3: return GL_SRC_COLOR;
    case 4: return GL_ONE_MINUS_SRC_COLOR;
    case 5: return GL_SRC_ALPHA;
    case 6: return GL_ONE_MINUS_SRC_ALPHA;
    case 7: return GL_DST_ALPHA;
    case 8: return GL_ONE_MINUS_DST_ALPHA;
    case 9: return GL_DST_COLOR;
    case 10: return GL_ONE_MINUS_DST_COLOR;
    case 11: return GL_SRC_ALPHA_SATURATE;
    default: return GL_ONE;
    }
}

static GLenum gl_cmp(uint32_t f)
{
    switch (f) {
    case 1: return GL_NEVER;
    case 2: return GL_LESS;
    case 3: return GL_EQUAL;
    case 4: return GL_LEQUAL;
    case 5: return GL_GREATER;
    case 6: return GL_NOTEQUAL;
    case 7: return GL_GEQUAL;
    default: return GL_ALWAYS;
    }
}

static void color4(uint32_t argb, float *out)
{
    out[0] = ((argb >> 16) & 0xFFu) / 255.0f;
    out[1] = ((argb >> 8) & 0xFFu) / 255.0f;
    out[2] = (argb & 0xFFu) / 255.0f;
    out[3] = (argb >> 24) / 255.0f;
}

/* D3DTA_* -> GL combiner source/operand. */
static void ta_to_gl(uint32_t ta, int alpha, GLenum *src, GLenum *op)
{
    switch (ta & 0xFu) {
    case 0: *src = GL_PRIMARY_COLOR; break;
    case 1: *src = GL_PREVIOUS; break;
    case 2: *src = GL_TEXTURE; break;
    case 3: *src = GL_CONSTANT; break;
    default: *src = GL_PRIMARY_COLOR; break;   /* SPECULAR: not supported as a combiner input */
    }
    int comp = (ta & 0x10u) != 0;
    int rep = (ta & 0x20u) != 0 || alpha;
    if (rep)
        *op = comp ? GL_ONE_MINUS_SRC_ALPHA : GL_SRC_ALPHA;
    else
        *op = comp ? GL_ONE_MINUS_SRC_COLOR : GL_SRC_COLOR;
}

static void setup_combiner(int alpha, uint32_t op, uint32_t a1, uint32_t a2)
{
    GLenum combine = alpha ? GL_COMBINE_ALPHA : GL_COMBINE_RGB;
    GLenum src0 = alpha ? GL_SRC0_ALPHA : GL_SRC0_RGB, src1 = alpha ? GL_SRC1_ALPHA : GL_SRC1_RGB;
    GLenum src2 = alpha ? GL_SRC2_ALPHA : GL_SRC2_RGB;
    GLenum op0 = alpha ? GL_OPERAND0_ALPHA : GL_OPERAND0_RGB, op1 = alpha ? GL_OPERAND1_ALPHA : GL_OPERAND1_RGB;
    GLenum op2 = alpha ? GL_OPERAND2_ALPHA : GL_OPERAND2_RGB;
    GLenum scale = alpha ? GL_ALPHA_SCALE : GL_RGB_SCALE;
    GLenum s, o;
    GLenum mode = GL_MODULATE;
    float sc = 1.0f;
    uint32_t first = a1, second = a2;
    switch (op) {
    case 2: mode = GL_REPLACE; break;
    case 3: mode = GL_REPLACE; first = a2; break;
    case 4: mode = GL_MODULATE; break;
    case 5: mode = GL_MODULATE; sc = 2.0f; break;
    case 6: mode = GL_MODULATE; sc = 4.0f; break;
    case 7: mode = GL_ADD; break;
    case 8: mode = GL_ADD_SIGNED; break;
    case 9: mode = GL_ADD_SIGNED; sc = 2.0f; break;
    case 10: mode = GL_SUBTRACT; break;
    case 12: case 13: case 14: case 16:
        mode = GL_INTERPOLATE;
        break;
    default: mode = GL_MODULATE; break;
    }
    glTexEnvi(GL_TEXTURE_ENV, combine, (GLint)mode);
    ta_to_gl(first, alpha, &s, &o);
    glTexEnvi(GL_TEXTURE_ENV, src0, (GLint)s);
    glTexEnvi(GL_TEXTURE_ENV, op0, (GLint)o);
    ta_to_gl(second, alpha, &s, &o);
    glTexEnvi(GL_TEXTURE_ENV, src1, (GLint)s);
    glTexEnvi(GL_TEXTURE_ENV, op1, (GLint)o);
    if (mode == GL_INTERPOLATE) {
        GLenum is = op == 12 ? GL_PRIMARY_COLOR : op == 13 ? GL_TEXTURE : op == 14 ? GL_CONSTANT : GL_PREVIOUS;
        glTexEnvi(GL_TEXTURE_ENV, src2, (GLint)is);
        glTexEnvi(GL_TEXTURE_ENV, op2, GL_SRC_ALPHA);
    }
    /* glTexEnvfv: vitaGL only marks the scale uniform dirty through the vector form. */
    if (B.diag == DIAG_USEPROGRAM) {
        const GLfloat scv[4] = { sc, sc, sc, sc };
        glTexEnvfv(GL_TEXTURE_ENV, scale, scv);
    } else {
        glTexEnvf(GL_TEXTURE_ENV, scale, sc);
    }
}

/* Returns the number of active texture stages. */
static int apply_stages(const DrawCmd *d)
{
    int active = 0;
    float tf[4];
    color4(d->tfactor, tf);
    for (int i = 0; i < MAX_STAGES; i++) {
        const DrawStage *st = &d->stage[i];
        glActiveTexture(GL_TEXTURE0 + (GLenum)i);
        glClientActiveTexture(GL_TEXTURE0 + (GLenum)i);
        /* A stage without a texture passes the previous result through, as in D3D
         * (the front end leaves tex 0 for every stage that is off). */
        if (!st->tex) {
            glDisable(GL_TEXTURE_2D);
            glDisableClientState(GL_TEXTURE_COORD_ARRAY);
            continue;
        }
        active++;
        glEnable(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D, rq_tex_name(st->tex));
        /* Sampler state lives in the texture object: only changes are sent. */
        if (st->sampler) {
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, st->minf);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, st->magf);
#if !defined(__vita__)
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, st->max_level);
#endif
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, st->wrap_s);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, st->wrap_t);
        }
        /* The combiner setup is a dozen texenv calls: skipped while this unit's
         * inputs are the ones it was last sent with. */
        if (!stage_env[i].valid || stage_env[i].colorop != st->colorop || stage_env[i].colorarg1 != st->colorarg1 ||
            stage_env[i].colorarg2 != st->colorarg2 || stage_env[i].alphaop != st->alphaop ||
            stage_env[i].alphaarg1 != st->alphaarg1 || stage_env[i].alphaarg2 != st->alphaarg2 ||
            stage_env[i].factor != d->tfactor) {
            in_stage_env = 1;
            glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_COMBINE);
            glTexEnvfv(GL_TEXTURE_ENV, GL_TEXTURE_ENV_COLOR, tf);
            setup_combiner(0, st->colorop, st->colorarg1, st->colorarg2);
            setup_combiner(1, st->alphaop == 1u ? 3u : st->alphaop, st->alphaarg1,
                           st->alphaop == 1u ? 1u : st->alphaarg2);
            in_stage_env = 0;
            stage_env[i].valid = 1;
            stage_env[i].colorop = st->colorop;
            stage_env[i].colorarg1 = st->colorarg1;
            stage_env[i].colorarg2 = st->colorarg2;
            stage_env[i].alphaop = st->alphaop;
            stage_env[i].alphaarg1 = st->alphaarg1;
            stage_env[i].alphaarg2 = st->alphaarg2;
            stage_env[i].factor = d->tfactor;
        }
    }
    glActiveTexture(GL_TEXTURE0);
    glClientActiveTexture(GL_TEXTURE0);
    return active;
}

void bk_sampler(const void *draw_stage)
{
    const DrawStage *st = draw_stage;
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, rq_tex_name(st->tex));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, st->minf);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, st->magf);
#if !defined(__vita__)
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, st->max_level);
#endif
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, st->wrap_s);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, st->wrap_t);
}

/* Lighting inputs: the latest from the front end, and what was last sent to GL.
 * vitaGL re-uploads its uniforms (and transforms light positions) on every
 * glLight/glMaterial call, so the whole setup is skipped while they match. */
static LightSnapshot light_in, light_snap;
static int light_in_new, light_snap_valid;

void bk_lights(const void *p)
{
    light_in = *(const LightSnapshot *)p;
    light_in_new = 1;
}

static void apply_lights(void)
{
    if (!light_in_new)
        return;
    light_in_new = 0;
    const LightSnapshot *cur = &light_in;
    if (light_snap_valid && !memcmp(cur, &light_snap, sizeof(*cur)))
        return;
    light_snap = *cur;
    light_snap_valid = 1;

    float amb[4];
    color4(cur->ambient, amb);
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, amb);
    glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, cur->mat);
    glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, cur->mat + 4);
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, cur->mat + 8);
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, cur->mat + 12);
    glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, cur->mat[16] > 128.0f ? 128.0f : cur->mat[16]);
    if (cur->color_material)
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    if (cur->normalize)
        glEnable(GL_NORMALIZE);
    else
        glDisable(GL_NORMALIZE);
    /* Light positions are transformed by the modelview matrix current at glLight time. */
    c_load_matrix(GL_MODELVIEW, cur->view);
#if defined(__vita__)
    /* Lighting with no light still gives emissive + ambient * material in D3D and GL;
     * vitaGL then skips lighting altogether (the vertex color shows instead, often
     * white). A black directional light keeps its lighting path on. */
    int any = 0;
    for (int i = 0; i < MAX_LIGHTS; i++)
        any |= cur->lights[i].enabled;
    static const Light black_light = { .type = 3u, .dir = { 0.0f, 0.0f, 1.0f }, .enabled = 1 };
#endif
    for (int i = 0; i < MAX_LIGHTS; i++) {
        const Light *l = &cur->lights[i];
        GLenum gl = GL_LIGHT0 + (GLenum)i;
#if defined(__vita__)
        if (!any && i == 0)
            l = &black_light;
#endif
        if (!l->enabled) {
            glDisable(gl);
            continue;
        }
        glEnable(gl);
        glLightfv(gl, GL_DIFFUSE, l->diffuse);
        glLightfv(gl, GL_SPECULAR, l->specular);
        glLightfv(gl, GL_AMBIENT, l->ambient);
        float p[4];
        if (l->type == 3u) {
            p[0] = -l->dir[0];
            p[1] = -l->dir[1];
            p[2] = -l->dir[2];
            p[3] = 0.0f;
        } else {
            p[0] = l->pos[0];
            p[1] = l->pos[1];
            p[2] = l->pos[2];
            p[3] = 1.0f;
        }
        glLightfv(gl, GL_POSITION, p);
#if defined(__vita__)
        /* vitaGL takes attenuation only through glLightfv; it has no spot lights. */
        /* Directional lights (and degenerate all-zero factors) get no attenuation;
         * the slot may still hold a previous point light's factors. */
        int unatt = l->type == 3u || (l->att0 == 0.0f && l->att1 == 0.0f && l->att2 == 0.0f);
        GLfloat a0[4] = { unatt ? 1.0f : l->att0, 0, 0, 0 };
        GLfloat a1[4] = { unatt ? 0.0f : l->att1, 0, 0, 0 };
        GLfloat a2[4] = { unatt ? 0.0f : l->att2, 0, 0, 0 };
        glLightfv(gl, GL_CONSTANT_ATTENUATION, a0);
        glLightfv(gl, GL_LINEAR_ATTENUATION, a1);
        glLightfv(gl, GL_QUADRATIC_ATTENUATION, a2);
#else
        glLightf(gl, GL_CONSTANT_ATTENUATION, l->att0);
        glLightf(gl, GL_LINEAR_ATTENUATION, l->att1);
        glLightf(gl, GL_QUADRATIC_ATTENUATION, l->att2);
        if (l->type == 2u) {
            glLightfv(gl, GL_SPOT_DIRECTION, l->dir);
            glLightf(gl, GL_SPOT_CUTOFF, l->phi * 0.5f * 57.29578f);
            glLightf(gl, GL_SPOT_EXPONENT, l->falloff);
        } else {
            glLightf(gl, GL_SPOT_CUTOFF, 180.0f);
        }
#endif
    }
}

static void apply_states_now(const DrawCmd *d);

/* Consecutive draws mostly differ in texture or transforms only: the render
 * states are applied again only when an input differs from the last run or a
 * cached setting changed since (rs_changes). */
static void apply_states(const DrawCmd *d)
{
    /* Two key buffers used in turn: the new key is written where the one before
     * the last was (a copy of the key would be a SceLibc memcpy call). */
    enum { N = 26 };
    static uint32_t keys[2][N], changes_after;
    static int last, valid;
    uint32_t *k = keys[last ^ 1];
    const uint32_t *o = keys[last];
    k[0] = d->zenable;
    k[1] = d->fillmode;
    k[2] = d->shademode;
    k[3] = d->zwrite;
    k[4] = d->alphatest;
    k[5] = d->srcblend;
    k[6] = d->destblend;
    k[7] = d->cullmode;
    k[8] = d->zfunc;
    k[9] = d->alpharef;
    k[10] = d->alphafunc;
    k[11] = d->blend;
    k[12] = d->fog;
    k[13] = d->fogcolor;
    k[14] = d->fogtablemode;
    k[15] = d->fogstart;
    k[16] = d->fogend;
    k[17] = d->fogdensity;
    k[18] = d->colorkey;
    k[19] = d->lighting;
    k[20] = d->fogvertexmode;
    k[21] = (uint32_t)d->L.pretransformed;
    k[22] = (uint32_t)d->L.has_normal << 1 | (uint32_t)d->L.has_color;
    k[23] = (uint32_t)d->L.use_fog;
    k[24] = (uint32_t)B.diag;
    k[25] = (uint32_t)B.cull_override;
    const int lit = !d->L.pretransformed && d->lighting && d->L.has_normal;
    uint32_t diff = !valid || changes_after != rs_changes || (lit && light_in_new);
    for (int i = 0; i < N; i++)
        diff |= k[i] ^ o[i];
    if (!diff)
        return;
    apply_states_now(d);
    last ^= 1;
    changes_after = rs_changes;
    valid = 1;
}

static void apply_states_now(const DrawCmd *d)
{
    const int pretransformed = d->L.pretransformed;
    if (B.diag == DIAG_DEPTH_LEQUAL && !pretransformed) {
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LEQUAL);
    } else if (d->zenable) {
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(gl_cmp(d->zfunc));
    } else {
        glDisable(GL_DEPTH_TEST);
    }
    glDepthMask(d->zwrite ? GL_TRUE : GL_FALSE);
    if (d->blend) {
        glEnable(GL_BLEND);
        uint32_t sb = d->srcblend, db = d->destblend;
        if (sb == 12u) {          /* BOTHSRCALPHA */
            sb = 5;
            db = 6;
        } else if (sb == 13u) {   /* BOTHINVSRCALPHA */
            sb = 6;
            db = 5;
        }
        glBlendFunc(gl_blend(sb), gl_blend(db));
    } else {
        glDisable(GL_BLEND);
    }
    if (d->alphatest) {
        glEnable(GL_ALPHA_TEST);
        glAlphaFunc(gl_cmp(d->alphafunc), (d->alpharef & 0xFFu) / 255.0f);
    } else if (d->colorkey) {
        /* Color-keyed texels were uploaded with alpha 0. */
        glEnable(GL_ALPHA_TEST);
        glAlphaFunc(GL_GREATER, 0.0f);
    } else {
        glDisable(GL_ALPHA_TEST);
    }
    if (d->cullmode == 1u || pretransformed || B.cull_override == 1 || B.diag == DIAG_NO_CULL) {
        glDisable(GL_CULL_FACE);
    } else {
        glEnable(GL_CULL_FACE);
        glCullFace(GL_BACK);
        glFrontFace((d->cullmode == 3u) != (B.cull_override == 2) ? GL_CW : GL_CCW);
    }
    glShadeModel(d->shademode == 1u ? GL_FLAT : GL_SMOOTH);
    glPolygonMode(GL_FRONT_AND_BACK, d->fillmode == 2u ? GL_LINE : d->fillmode == 1u ? GL_POINT : GL_FILL);

    if (d->fog) {
        glEnable(GL_FOG);
        float fc[4];
        color4(d->fogcolor, fc);
        glFogfv(GL_FOG_COLOR, fc);
        uint32_t mode = d->fogtablemode ? d->fogtablemode : d->fogvertexmode;
        float start, end, dens;
        memcpy(&start, &d->fogstart, 4);
        memcpy(&end, &d->fogend, 4);
        memcpy(&dens, &d->fogdensity, 4);
        if (pretransformed || !mode) {
#if defined(__vita__) && !defined(GL_FOG_COORDINATE_SOURCE)
            /* The SDK's vitaGL has no fog coordinates: game-computed vertex fog is not drawn. */
            glDisable(GL_FOG);
#else
            /* Vertex fog computed by the game: the factor is in the specular alpha
             * (no factor in the vertices: no fog, like a factor of 1). */
            if (d->L.use_fog) {
                glFogi(GL_FOG_COORDINATE_SOURCE, GL_FOG_COORDINATE);
#if !defined(__vita__)
                glFogi(GL_FOG_MODE, GL_LINEAR);
                glFogf(GL_FOG_START, 1.0f);
                glFogf(GL_FOG_END, 0.0f);
#endif
                /* The private vitaGL uses the coordinate as the fog factor whatever
                 * the mode and range (tools/vitagl), which then stay as they are. */
            } else {
#if defined(__vita__)
                glDisable(GL_FOG);
#else
                glFogi(GL_FOG_COORDINATE_SOURCE, GL_FOG_COORDINATE);
                glFogi(GL_FOG_MODE, GL_LINEAR);
                glFogf(GL_FOG_START, 1.0f);
                glFogf(GL_FOG_END, 0.0f);
#endif
            }
#endif
        } else {
#if defined(GL_FOG_COORDINATE_SOURCE)
            glFogi(GL_FOG_COORDINATE_SOURCE, GL_FRAGMENT_DEPTH);
#endif
            glFogi(GL_FOG_MODE, mode == 1u ? GL_EXP : mode == 2u ? GL_EXP2 : GL_LINEAR);
            glFogf(GL_FOG_START, start);
            glFogf(GL_FOG_END, end);
            glFogf(GL_FOG_DENSITY, dens);
        }
    } else {
        glDisable(GL_FOG);
    }

    if (!pretransformed && d->lighting && d->L.has_normal) {
        glEnable(GL_LIGHTING);
        apply_lights();
        /* D3D takes the material color from the vertex only when the vertex has
         * one; otherwise the material's own colors apply. (vitaGL's color
         * material without a color array came out black.) */
        static int color_material = -1;
        int want = light_snap.color_material && d->L.has_color;
        if (want != color_material) {
            color_material = want;
            if (want)
                glEnable(GL_COLOR_MATERIAL);
            else
                glDisable(GL_COLOR_MATERIAL);
        }
    } else {
        glDisable(GL_LIGHTING);
    }
}

static void apply_transforms(const DrawCmd *d)
{
    if (d->L.pretransformed) {
        /* Front-end classification first; the lone-quad heuristic stays
         * as a fallback for paths that do not classify (dynvb). */
        int full = d->L.full_target || draw_is_full_target(d);
        /* Only a lone opaque textured backdrop counts as covering the
         * sides: a transparent dim, an untextured quad, or the guest's
         * tiled wall background (full bounds, interior vertices) must
         * not suppress the side fill that replaces the tiling. */
        if (B.menu_fit && full && d->stage[0].tex && !d->blend &&
            !frame_backdrop_seen && draw_is_full_target(d) &&
            !draw_uv_repeats(d))
            frame_backdrop_seen = 1;
        load_screen_ortho_mode(d->stage[0].tex && d->stage[0].magf == GL_NEAREST, full);
        return;
    }
    GLint x, y;
    GLsizei w, h;
    to_fb(d->vp_x, d->vp_y, d->vp_w, d->vp_h, &x, &y, &w, &h);
    c_viewport(x, y, w, h);
    /* D3D clip-space z is [0, w]; GL wants [-w, w]: z' = 2z - w. */
    float p[16];
    mat_copy(p, d->proj);
    int remap = use_z_remap();
    if (remap)
        c_depthrange(d->vp_minz, d->vp_maxz);
    else
        d3d_depth_range(d->vp_minz, d->vp_maxz);
    if (remap)
        for (int r = 0; r < 4; r++)
            p[r * 4 + 2] = 2.0f * d->proj[r * 4 + 2] - d->proj[r * 4 + 3];
    c_load_matrix(GL_PROJECTION, p);
    /* Consecutive draws often differ in texture only: the product is kept with its factors. */
    static float last_w[16], last_v[16], wv[16];
    static int wv_valid;
    if (!wv_valid || !mat_equal(last_w, d->world) || !mat_equal(last_v, d->view)) {
        mat_copy(last_w, d->world);
        mat_copy(last_v, d->view);
        mat_mul(d->world, d->view, wv);
        wv_valid = 1;
    }
    c_load_matrix(GL_MODELVIEW, wv);
}

static GLenum gl_prim(int prim)
{
    switch (prim) {
    case PRIM_POINTS: return GL_POINTS;
    case PRIM_LINES: return GL_LINES;
    case PRIM_LINE_STRIP: return GL_LINE_STRIP;
    case PRIM_TRIANGLE_STRIP: return GL_TRIANGLE_STRIP;
    case PRIM_TRIANGLE_FAN: return GL_TRIANGLE_FAN;
    default: return GL_TRIANGLES;
    }
}

/* Client array pointers: re-sent only when they change (GL reads them at draw
 * time). The key includes the buffer object the pointer is an offset into. */
enum { PTR_VERTEX, PTR_COLOR, PTR_NORMAL, PTR_FOG, PTR_TEX0, PTR_COUNT = PTR_TEX0 + MAX_STAGES };
static struct {
    const void *p;
    GLuint vbo;
    int size, stride;
} ptr_cache[PTR_COUNT];

/* Forgets every cached pointer (after pointer calls made elsewhere). */
static void ptr_cache_reset(void)
{
    for (int i = 0; i < PTR_COUNT; i++)
        ptr_cache[i].size = -1;
}

static int ptr_changed(int slot, GLuint vbo, const void *p, int size, int stride)
{
    if (ptr_cache[slot].p == p && ptr_cache[slot].vbo == vbo && ptr_cache[slot].size == size &&
        ptr_cache[slot].stride == stride)
        return 0;
    ptr_cache[slot].p = p;
    ptr_cache[slot].vbo = vbo;
    ptr_cache[slot].size = size;
    ptr_cache[slot].stride = stride;
    return 1;
}

void bk_draw(const void *cmd)
{
    const DrawCmd *d = cmd;
    const Layout *L = &d->L;
    const DrawArrays *A = &d->A;
    const uint32_t nv = d->nv, ni = d->ni;
    uint64_t t0 = bk_now();
#if defined(__vita__)
    /* The arena buffer objects point at this draw's data (no copy in vitaGL). */
    if (A->vbo_data) {
        glBindBuffer(GL_ARRAY_BUFFER, rq_buf_name(A->vbo));
        vglBufferData(GL_ARRAY_BUFFER, A->vbo_data);
    }
    if (A->ibo_data) {
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, rq_buf_name(A->ibo));
        vglBufferData(GL_ELEMENT_ARRAY_BUFFER, A->ibo_data);
    }
#endif
    apply_states(d);
    int stages = apply_stages(d);
    apply_transforms(d);

    /* Pointers are offsets into A->vbo while it is bound (vitaGL and GL record
     * the binding with each pointer). */
    const GLuint vbo = A->vbo;
    const int st = A->stride;
    if (vbo)
        glBindBuffer(GL_ARRAY_BUFFER, rq_buf_name(vbo));
    glEnableClientState(GL_VERTEX_ARRAY);
    if (ptr_changed(PTR_VERTEX, vbo, A->pos, L->pos_size, st))
        glVertexPointer(L->pos_size, GL_FLOAT, st, A->pos);
    if (L->use_color) {
        glEnableClientState(GL_COLOR_ARRAY);
        if (ptr_changed(PTR_COLOR, vbo, A->col, 4, st))
            glColorPointer(4, GL_UNSIGNED_BYTE, st, A->col);
    } else {
        glDisableClientState(GL_COLOR_ARRAY);
        glColor4f(1, 1, 1, 1);
    }
    if (L->has_normal) {
        glEnableClientState(GL_NORMAL_ARRAY);
        if (ptr_changed(PTR_NORMAL, vbo, A->nrm, 3, st))
            glNormalPointer(GL_FLOAT, st, A->nrm);
    } else {
        glDisableClientState(GL_NORMAL_ARRAY);
    }
#if !defined(__vita__)
    if (L->use_fog) {
        glEnableClientState(GL_FOG_COORDINATE_ARRAY);
        if (ptr_changed(PTR_FOG, vbo, A->fog, 1, st))
            glFogCoordPointer(GL_FLOAT, st, A->fog);
    } else {
        glDisableClientState(GL_FOG_COORDINATE_ARRAY);
        glFogCoordf(1.0f);
    }
#endif
    for (int s = 0; s < stages; s++) {
        glClientActiveTexture(GL_TEXTURE0 + (GLenum)s);
        if (s < L->stages && L->uv_src[s] >= 0) {
            glEnableClientState(GL_TEXTURE_COORD_ARRAY);
#if defined(__vita__)
            /* The fog coordinate rides along as uv0's third component (layout_init). */
            const int uv_size = s == 0 && L->use_fog ? 3 : 2;
#else
            const int uv_size = 2;
#endif
            if (ptr_changed(PTR_TEX0 + s, vbo, A->uv[s], uv_size, st))
                glTexCoordPointer(uv_size, GL_FLOAT, st, A->uv[s]);
        } else {
#if defined(__vita__)
            /* Audit experiment (diagnostic mode 9): zero texcoord array on units
             * without texture coordinates. Off by default. */
            if (B.diag != DIAG_ZERO_UV) {
                glDisableClientState(GL_TEXTURE_COORD_ARRAY);
                ptr_cache[PTR_TEX0 + s].size = -1;
            } else {
                static float *zero_uv;
                static uint32_t zero_uv_cap;
                if (nv > zero_uv_cap) {
                    zero_uv_cap = nv + 1024u;
                    free(zero_uv);
                    zero_uv = calloc(zero_uv_cap, 8u);
                }
                if (vbo)
                    glBindBuffer(GL_ARRAY_BUFFER, 0);
                glEnableClientState(GL_TEXTURE_COORD_ARRAY);
                glTexCoordPointer(2, GL_FLOAT, 0, zero_uv);
                ptr_cache[PTR_TEX0 + s].size = -1;
                if (vbo)
                    glBindBuffer(GL_ARRAY_BUFFER, rq_buf_name(vbo));
            }
#else
            glDisableClientState(GL_TEXTURE_COORD_ARRAY);
            glMultiTexCoord2f(GL_TEXTURE0 + (GLenum)s, 0, 0);
#endif
        }
    }
    glClientActiveTexture(GL_TEXTURE0);
    if (vbo)
        glBindBuffer(GL_ARRAY_BUFFER, 0);
    uint64_t t1 = bk_now();
    t_state_us += t1 - t0;

    if (!rq_on)
        PROF_HOST(PROF_H_GLDRAW);
    /* The index range is known: glDrawRangeElements spares vitaGL a scan of the
     * indices for the highest one before copying the vertex arrays. */
    if (A->ibo) {
        if (!A->ibo_data)
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, rq_buf_name(A->ibo));
        glDrawRangeElements(gl_prim(d->prim), 0, nv - 1u, (GLsizei)ni, GL_UNSIGNED_SHORT, (const void *)0);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    } else if (d->idx) {
        glDrawRangeElements(gl_prim(d->prim), 0, nv - 1u, (GLsizei)ni, GL_UNSIGNED_SHORT, d->idx);
    } else {
        glDrawArrays(gl_prim(d->prim), 0, (GLsizei)nv);
    }
    if (L->use_color)
        color_cache_valid = 0;   /* GL leaves the current color undefined after a color array */
    t_gl_us += bk_now() - t1;
}

/* ---- standard overlay text (Oswald, SIL OFL) ------------------------------
 * Every overlay word uses this real font atlas: performance overlay,
 * rotate prompt, Vita labels, old-port Menu/Map, customiser chrome and
 * HOLD TO SKIP. The deleted 3x5 pixel glyph renderer is gone. Icons are
 * still vector shapes below; words are never drawn as pixel art. */
#include "overlay_font.h"

static int overlay_font_ensure(void)
{
    if (overlay_font_tex)
        return 1;
    static unsigned char *rgba;
    if (!rgba) {
        rgba = malloc((size_t)OVERLAY_FONT_ATLAS_W * OVERLAY_FONT_ATLAS_H * 4u);
        if (!rgba)
            return 0;
        size_t out = 0;
        size_t total = (size_t)OVERLAY_FONT_ATLAS_W * OVERLAY_FONT_ATLAS_H;
        for (size_t i = 0; i + 1 < sizeof(overlay_font_rle) && out < total; i += 2) {
            int count = overlay_font_rle[i] + 1;
            unsigned char a = overlay_font_rle[i + 1];
            for (int k = 0; k < count && out < total; k++, out++) {
                rgba[out * 4 + 0] = 255;
                rgba[out * 4 + 1] = 255;
                rgba[out * 4 + 2] = 255;
                rgba[out * 4 + 3] = a;
            }
        }
    }
    glGenTextures(1, &overlay_font_tex);
    if (!overlay_font_tex)
        return 0;
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, overlay_font_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, OVERLAY_FONT_ATLAS_W,
                 OVERLAY_FONT_ATLAS_H, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    return 1;
}

static float overlay_text_width(const char *s, float size)
{
    if (!s || size <= 0.0f)
        return 0.0f;
    float scale = size / (float)OVERLAY_FONT_SIZE;
    float w = 0.0f;
    for (; *s; s++) {
        unsigned char ch = (unsigned char)*s;
        if (ch < OVERLAY_FONT_FIRST ||
            ch >= OVERLAY_FONT_FIRST + OVERLAY_FONT_COUNT)
            ch = '?';
        w += overlay_glyphs[ch - OVERLAY_FONT_FIRST].advance * scale;
    }
    return w;
}

#define TEXT_MAX_VERTS 8192
static float text_verts[TEXT_MAX_VERTS * 4];  /* x, y, u, v */
static int text_count;

static void text_quad(float x0, float y0, float x1, float y1,
                      float u0, float v0, float u1, float v1)
{
    if (text_count + 6 > TEXT_MAX_VERTS)
        return;
    float *v = &text_verts[text_count * 4];
    v[0]=x0; v[1]=y0; v[2]=u0; v[3]=v0;
    v[4]=x1; v[5]=y0; v[6]=u1; v[7]=v0;
    v[8]=x1; v[9]=y1; v[10]=u1; v[11]=v1;
    v[12]=x0; v[13]=y0; v[14]=u0; v[15]=v0;
    v[16]=x1; v[17]=y1; v[18]=u1; v[19]=v1;
    v[20]=x0; v[21]=y1; v[22]=u0; v[23]=v1;
    text_count += 6;
}

/* Draw standard text with its baseline at (x, baseline). align:
 * 0 = x is centre, 1 = x is left, 2 = x is right. Caller sets the
 * ortho projection/viewport; this sets texture/blend state. */
static void draw_standard_text(const char *s, float x, float baseline,
                               float size, int align,
                               float r, float g, float b, float a)
{
    if (!s || !*s || size <= 0.0f || a <= 0.0f || !overlay_font_ensure())
        return;
    float scale = size / (float)OVERLAY_FONT_SIZE;
    float width = overlay_text_width(s, size);
    float pen = align == 1 ? x : align == 2 ? x - width : x - width * 0.5f;
    text_count = 0;
    for (const char *p = s; *p; p++) {
        unsigned char ch = (unsigned char)*p;
        if (ch < OVERLAY_FONT_FIRST ||
            ch >= OVERLAY_FONT_FIRST + OVERLAY_FONT_COUNT)
            ch = '?';
        const OverlayGlyph *gl = &overlay_glyphs[ch - OVERLAY_FONT_FIRST];
        if (gl->w > 0 && gl->h > 0) {
            float x0 = pen + (float)gl->bx * scale;
            float y0 = baseline + (float)gl->by * scale;
            float x1 = x0 + (float)gl->w * scale;
            float y1 = y0 + (float)gl->h * scale;
            text_quad(x0, y0, x1, y1,
                      (float)gl->x / (float)OVERLAY_FONT_ATLAS_W,
                      (float)gl->y / (float)OVERLAY_FONT_ATLAS_H,
                      (float)(gl->x + gl->w) / (float)OVERLAY_FONT_ATLAS_W,
                      (float)(gl->y + gl->h) / (float)OVERLAY_FONT_ATLAS_H);
        }
        pen += gl->advance * scale;
    }
    if (!text_count)
        return;
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glActiveTexture(GL_TEXTURE1);
    glDisable(GL_TEXTURE_2D);
    glActiveTexture(GL_TEXTURE0);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, overlay_font_tex);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
#if defined(GL_RGB_SCALE)
    glTexEnvi(GL_TEXTURE_ENV, GL_RGB_SCALE, 1);
#endif
#if defined(GL_ALPHA_SCALE)
    glTexEnvi(GL_TEXTURE_ENV, GL_ALPHA_SCALE, 1);
#endif
    glClientActiveTexture(GL_TEXTURE0);
    glDisableClientState(GL_COLOR_ARRAY);
    glDisableClientState(GL_NORMAL_ARRAY);
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_TEXTURE_COORD_ARRAY);
    glVertexPointer(2, GL_FLOAT, 4 * (GLsizei)sizeof(float), text_verts);
    glTexCoordPointer(2, GL_FLOAT, 4 * (GLsizei)sizeof(float), &text_verts[2]);
    ptr_cache_reset();
    glColor4f(r, g, b, a);
    glDrawArrays(GL_TRIANGLES, 0, text_count);
    glDisableClientState(GL_TEXTURE_COORD_ARRAY);
    glDisable(GL_TEXTURE_2D);
    glColor4f(1, 1, 1, 1);
}

static void overlay_state(void)
{
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glActiveTexture(GL_TEXTURE1);
    glDisable(GL_TEXTURE_2D);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_TEXTURE_2D);
    glDisableClientState(GL_COLOR_ARRAY);
    glDisableClientState(GL_NORMAL_ARRAY);
    glDisableClientState(GL_TEXTURE_COORD_ARRAY);
    c_viewport(0, 0, B.fb_w, B.fb_h);
    float m[16];
    ortho_matrix(0, B.fb_w, B.fb_h, 0, -1, 1, m);
    c_load_matrix(GL_PROJECTION, m);
    c_load_matrix(GL_MODELVIEW, identity_matrix);
}

/* ---- shape helpers (icons/panels/discs) --------------------------------- */
#define BTN_MAX_VERTS 32768
static float btn_verts[BTN_MAX_VERTS * 2];
static int btn_count;

static void btn_tri(float ax, float ay, float bx, float by, float cx, float cy)
{
    if (btn_count + 3 > BTN_MAX_VERTS)
        return;
    float *v = &btn_verts[btn_count * 2];
    v[0]=ax; v[1]=ay; v[2]=bx; v[3]=by; v[4]=cx; v[5]=cy;
    btn_count += 3;
}
static void btn_quad(float x0, float y0, float x1, float y1)
{
    btn_tri(x0,y0,x1,y0,x1,y1);
    btn_tri(x0,y0,x1,y1,x0,y1);
}
static void btn_quad4(float x0,float y0,float x1,float y1,
                      float x2,float y2,float x3,float y3)
{
    btn_tri(x0,y0,x1,y1,x2,y2);
    btn_tri(x0,y0,x2,y2,x3,y3);
}
static void btn_line(float x0,float y0,float x1,float y1,float t)
{
    float dx=x1-x0, dy=y1-y0;
    float len=sqrtf(dx*dx+dy*dy);
    if (len < 0.001f || t <= 0.0f)
        return;
    float nx=-dy/len*t*0.5f, ny=dx/len*t*0.5f;
    btn_quad4(x0+nx,y0+ny,x1+nx,y1+ny,x1-nx,y1-ny,x0-nx,y0-ny);
}
static void btn_circle_outline(float cx,float cy,float r,float t)
{
    if (r<=0.0f||t<=0.0f) return;
    const int N=40;
    float ri=r-t; if (ri<0.0f) ri=0.0f;
    for (int i=0;i<N;i++) {
        float a0=(float)i/(float)N*6.283185307f;
        float a1=(float)(i+1)/(float)N*6.283185307f;
        btn_quad4(cx+cosf(a0)*r,cy+sinf(a0)*r,cx+cosf(a1)*r,cy+sinf(a1)*r,
                  cx+cosf(a1)*ri,cy+sinf(a1)*ri,cx+cosf(a0)*ri,cy+sinf(a0)*ri);
    }
}
static void btn_arc_outline(float cx,float cy,float r,float t,float a0,float a1)
{
    if (r<=0.0f||t<=0.0f) return;
    const int N=48;
    float ri=r-t; if (ri<0.0f) ri=0.0f;
    for (int i=0;i<N;i++) {
        float f0=(float)i/(float)N, f1=(float)(i+1)/(float)N;
        float g0=a0+(a1-a0)*f0, g1=a0+(a1-a0)*f1;
        btn_quad4(cx+cosf(g0)*r,cy+sinf(g0)*r,cx+cosf(g1)*r,cy+sinf(g1)*r,
                  cx+cosf(g1)*ri,cy+sinf(g1)*ri,cx+cosf(g0)*ri,cy+sinf(g0)*ri);
    }
}
static void btn_arrowhead(float ex,float ey,float tx,float ty,float len,float wid)
{
    float px=-ty, py=tx;
    btn_tri(ex+tx*len,ey+ty*len,
            ex-tx*len*0.3f+px*wid*0.5f,ey-ty*len*0.3f+py*wid*0.5f,
            ex-tx*len*0.3f-px*wid*0.5f,ey-ty*len*0.3f-py*wid*0.5f);
}
static void btn_circle_fill(float cx,float cy,float r)
{
    if (r<=0.0f) return;
    const int N=36;
    for (int i=0;i<N;i++) {
        float a0=(float)i/(float)N*6.283185307f;
        float a1=(float)(i+1)/(float)N*6.283185307f;
        btn_tri(cx,cy,cx+cosf(a0)*r,cy+sinf(a0)*r,
                cx+cosf(a1)*r,cy+sinf(a1)*r);
    }
}
static void btn_flush(int first,float r,float g,float b,float a)
{
    int n=btn_count-first;
    if (n<=0||a<=0.0f) return;
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_TEXTURE_2D);
    glDisableClientState(GL_COLOR_ARRAY);
    glDisableClientState(GL_NORMAL_ARRAY);
    glDisableClientState(GL_TEXTURE_COORD_ARRAY);
    glEnableClientState(GL_VERTEX_ARRAY);
    glVertexPointer(2,GL_FLOAT,0,&btn_verts[first*2]);
    ptr_cache_reset();
    glColor4f(r,g,b,a);
    glDrawArrays(GL_TRIANGLES,0,n);
    glColor4f(1,1,1,1);
}

/* ---- performance overlay / rotate prompt -------------------------------- */
void bk_overlay(const void *p)
{
    const OverlayCmd *o=p;
    if (B.fb_w<=0||B.fb_h<=0) return;
    overlay_state();
    float size=(float)B.fb_h/36.0f;
    if (size<12.0f) size=12.0f;
    float line_h=size*1.25f, pad=size*0.45f, width=0.0f;
    for (int i=0;i<OVERLAY_LINES;i++) {
        float w=overlay_text_width(o->lines[i],size);
        if (w>width) width=w;
    }
    btn_count=0;
    int v0=btn_count;
    btn_quad(0,0,width+pad*2.0f,line_h*(float)OVERLAY_LINES+pad*1.4f);
    btn_flush(v0,0,0,0,0.82f);
    for (int i=0;i<OVERLAY_LINES;i++)
        draw_standard_text(o->lines[i],pad,pad+size*0.82f+line_h*(float)i,
                           size,1,1.0f,0.92f,0.25f,1.0f);
}

void bk_rotate_prompt(const void *unused)
{
    (void)unused;
    if (B.fb_w<=0||B.fb_h<=0) return;
    overlay_state();
    btn_count=0;
    int v0=btn_count;
    btn_quad(0,0,(float)B.fb_w,(float)B.fb_h);
    btn_flush(v0,0,0,0,1.0f);
    float size=(float)B.fb_w/11.0f;
    float max_size=(float)B.fb_h/18.0f;
    if (size>max_size) size=max_size;
    float cy=(float)B.fb_h*0.5f;
    draw_standard_text("TURN YOUR DEVICE",(float)B.fb_w*0.5f,cy-size*0.15f,
                       size,0,1,1,1,1);
    draw_standard_text("SIDEWAYS TO PLAY",(float)B.fb_w*0.5f,cy+size*1.05f,
                       size,0,1,1,1,1);
}

/* ---- old-port Android icons ---------------------------------------------- */
static void old_icon(uint8_t icon,float cx,float cy,float diameter)
{
    float r=diameter*0.5f;
    float u=diameter/100.0f;
    float t=r*0.10f;
    if (t<2.0f) t=2.0f;
    switch (icon) {
    case AND_ICON_BULLET:
        btn_line(cx-16*u,cy+16*u,cx+5*u,cy-5*u,13*u);
        btn_circle_fill(cx-17*u,cy+17*u,6.5f*u);
        btn_tri(cx+9*u,cy-1*u,cx+1*u,cy-9*u,cx+25*u,cy-25*u);
        break;
    case AND_ICON_OLD_SCOPE:
        btn_circle_outline(cx,cy,r*0.58f,t);
        btn_circle_fill(cx,cy,r*0.09f);
        btn_line(cx-r*0.82f,cy,cx-r*0.30f,cy,t);
        btn_line(cx+r*0.30f,cy,cx+r*0.82f,cy,t);
        btn_line(cx,cy-r*0.82f,cx,cy-r*0.30f,t);
        btn_line(cx,cy+r*0.30f,cx,cy+r*0.82f,t);
        break;
    case AND_ICON_OLD_RELOAD:
        btn_arc_outline(cx,cy,r*0.66f,t*1.15f,0.45f,5.35f);
        btn_arrowhead(cx+cosf(5.35f)*r*0.66f,cy+sinf(5.35f)*r*0.66f,
                      -sinf(5.35f),cosf(5.35f),13*u,11*u);
        btn_quad(cx-7*u,cy-3*u,cx+7*u,cy+17*u);
        btn_tri(cx-7*u,cy-5*u,cx+7*u,cy-5*u,cx,cy-20*u);
        break;
    case AND_ICON_OLD_JUMP:
        btn_line(cx-24*u,cy+8*u,cx,cy-16*u,t*1.25f);
        btn_line(cx,cy-16*u,cx+24*u,cy+8*u,t*1.25f);
        btn_line(cx-24*u,cy+28*u,cx,cy+4*u,t*1.25f);
        btn_line(cx,cy+4*u,cx+24*u,cy+28*u,t*1.25f);
        break;
    case AND_ICON_OLD_CROUCH:  /* no figure: down chevron over a base line */
        btn_line(cx-24*u,cy-18*u,cx,cy+6*u,t*1.25f);
        btn_line(cx,cy+6*u,cx+24*u,cy-18*u,t*1.25f);
        btn_line(cx-26*u,cy+24*u,cx+26*u,cy+24*u,t*1.1f);
        break;
    case AND_ICON_OLD_PEEK:    /* wall edge + chevron, no figure */
        btn_line(cx+20*u,cy-32*u,cx+20*u,cy+32*u,t*1.15f);
        btn_line(cx+4*u,cy-22*u,cx-22*u,cy,t*1.25f);
        btn_line(cx-22*u,cy,cx+4*u,cy+22*u,t*1.25f);
        break;
    case AND_ICON_OLD_PLUS:
        btn_line(cx-24*u,cy,cx+24*u,cy,t*1.35f);
        btn_line(cx,cy-24*u,cx,cy+24*u,t*1.35f);
        break;
    case AND_ICON_OLD_MINUS:
        btn_line(cx-24*u,cy,cx+24*u,cy,t*1.35f);
        break;
    case AND_ICON_OLD_WEAPON:
        btn_line(cx-22*u,cy-13*u,cx+15*u,cy-13*u,t*1.15f);
        btn_arrowhead(cx+22*u,cy-13*u,1,0,13*u,12*u);
        btn_line(cx+22*u,cy+13*u,cx-15*u,cy+13*u,t*1.15f);
        btn_arrowhead(cx-22*u,cy+13*u,-1,0,13*u,12*u);
        break;
    case AND_ICON_OLD_USE:
        btn_circle_outline(cx,cy,r*0.52f,t*1.15f);
        btn_circle_fill(cx,cy,r*0.14f);
        break;
    case AND_ICON_OLD_BINOCULARS:
        btn_circle_outline(cx-17*u,cy-3*u,15*u,t);
        btn_circle_outline(cx+17*u,cy-3*u,15*u,t);
        btn_circle_fill(cx-17*u,cy-3*u,4*u);
        btn_circle_fill(cx+17*u,cy-3*u,4*u);
        btn_line(cx-4*u,cy-12*u,cx+4*u,cy-12*u,t);
        btn_line(cx-17*u,cy+12*u,cx-24*u,cy+25*u,t);
        btn_line(cx+17*u,cy+12*u,cx+24*u,cy+25*u,t);
        break;
    case AND_ICON_OLD_CLOSE:
        btn_line(cx-20*u,cy-20*u,cx+20*u,cy+20*u,t*1.25f);
        btn_line(cx+20*u,cy-20*u,cx-20*u,cy+20*u,t*1.25f);
        break;
    default:
        break;
    }
}

static void draw_button_text(const OnscreenButton *b,float alpha)
{
    if (!b->text[0]) return;
    float size=b->text_size>0.0f?b->text_size:(float)B.fb_h/36.0f;
    float x=b->text_align==1?b->x:(b->text_align==2?b->x+b->w:b->x+b->w*0.5f);
    float baseline=b->y+b->h*0.5f+size*0.36f;
    float r=(float)b->text_r/255.0f;
    float g=(float)b->text_g/255.0f;
    float bl=(float)b->text_b/255.0f;
    if (r==0.0f&&g==0.0f&&bl==0.0f) r=g=bl=1.0f;
    /* Subtle shadow keeps plain Menu/Map legible over bright scenes. */
    if (b->icon==AND_ICON_OLD_TEXT)
        draw_standard_text(b->text,x+1.5f,baseline+1.5f,size,b->text_align,
                           0,0,0,alpha*0.65f);
    draw_standard_text(b->text,x,baseline,size,b->text_align,r,g,bl,alpha);
}

static void selected_brackets(const OnscreenButton *b,float alpha)
{
    float pad=b->w*0.08f+4.0f;
    float x0=b->x-pad,y0=b->y-pad,x1=b->x+b->w+pad,y1=b->y+b->h+pad;
    float len=(x1-x0)*0.22f;
    float t=3.0f;
    int v0=btn_count;
    btn_line(x0,y0,x0+len,y0,t); btn_line(x0,y0,x0,y0+len,t);
    btn_line(x1-len,y0,x1,y0,t); btn_line(x1,y0,x1,y0+len,t);
    btn_line(x0,y1-len,x0,y1,t); btn_line(x0,y1,x0+len,y1,t);
    btn_line(x1,y1-len,x1,y1,t); btn_line(x1-len,y1,x1,y1,t);
    btn_flush(v0,125.0f/255.0f,1.0f,155.0f/255.0f,alpha);
}

void bk_buttons(const void *p)
{
    const ButtonsCmd *c=p;
    if (!c||c->n<=0||B.fb_w<=0||B.fb_h<=0) return;
    overlay_state();
    btn_count=0;

    /* Vita style 0: rects/frames, with standard text for its letters. */
    for (int i=0;i<c->n;i++) {
        const OnscreenButton *b=&c->b[i];
        if (b->style) continue;
        int v0=btn_count;
        btn_quad(b->x,b->y,b->x+b->w,b->y+b->h);
        btn_flush(v0,0.05f,0.08f,0.04f,0.55f);
        float bw=2.0f;
        v0=btn_count;
        btn_quad(b->x,b->y,b->x+b->w,b->y+bw);
        btn_quad(b->x,b->y+b->h-bw,b->x+b->w,b->y+b->h);
        btn_quad(b->x,b->y,b->x+bw,b->y+b->h);
        btn_quad(b->x+b->w-bw,b->y,b->x+b->w,b->y+b->h);
        if (b->pressed)
            btn_flush(v0,190.0f/255.0f,205.0f/255.0f,140.0f/255.0f,0.95f);
        else
            btn_flush(v0,158.0f/255.0f,176.0f/255.0f,118.0f/255.0f,0.80f);
        if (b->label) {
            char s[2]={(char)b->label,0};
            float size=b->h*0.52f;
            draw_standard_text(s,b->x+b->w*0.5f,
                               b->y+b->h*0.5f+size*0.36f,size,0,
                               238.0f/255.0f,242.0f/255.0f,224.0f/255.0f,1.0f);
        }
    }

    /* Android style 2: old completed port controls. */
    for (int i=0;i<c->n;i++) {
        const OnscreenButton *b=&c->b[i];
        if (b->style!=2) continue;
        float alpha=b->alpha;
        if (alpha<0.0f) alpha=0.0f;
        if (alpha>1.0f) alpha=1.0f;
        float cx=b->x+b->w*0.5f, cy=b->y+b->h*0.5f;

        if (b->icon==AND_ICON_SKIP_RING) {
            float thickness=b->w*0.075f;
            float radius=b->w*0.5f-thickness;
            float progress=b->progress<0.0f?0.0f:(b->progress>1.0f?1.0f:b->progress);
            int v0=btn_count;
            btn_circle_fill(cx,cy,radius+thickness);
            btn_flush(v0,0,0,0,(160.0f/255.0f)*alpha);
            v0=btn_count;
            btn_circle_outline(cx,cy,radius,thickness);
            btn_flush(v0,236.0f/255.0f,235.0f/255.0f,230.0f/255.0f,
                      (70.0f/255.0f)*alpha);
            if (progress>0.0f) {
                v0=btn_count;
                btn_arc_outline(cx,cy,radius,thickness,-1.5707963f,
                                -1.5707963f+6.2831853f*progress);
                btn_flush(v0,236.0f/255.0f,235.0f/255.0f,230.0f/255.0f,alpha);
            }
            if (b->text[0]) {
                float size=b->text_size>0.0f?b->text_size:30.0f;
                float tx=cx-radius-size*0.55f;
                float baseline=cy+size*0.36f;
                draw_standard_text(b->text,tx+1.5f,baseline+1.5f,size,2,
                                   0,0,0,alpha*0.65f);
                draw_standard_text(b->text,tx,baseline,size,2,
                                   236.0f/255.0f,235.0f/255.0f,230.0f/255.0f,alpha);
            }
            continue;
        }

        if (b->icon==AND_ICON_OLD_PANEL) {
            int v0=btn_count;
            btn_quad(b->x,b->y,b->x+b->w,b->y+b->h);
            if (b->pill) {
                if (b->pressed)
                    btn_flush(v0,78.0f/255.0f,255.0f/255.0f,120.0f/255.0f,alpha);
                else
                    btn_flush(v0,22.0f/255.0f,28.0f/255.0f,16.0f/255.0f,alpha*0.88f);
                float t=2.0f;
                v0=btn_count;
                btn_quad(b->x,b->y,b->x+b->w,b->y+t);
                btn_quad(b->x,b->y+b->h-t,b->x+b->w,b->y+b->h);
                btn_quad(b->x,b->y,b->x+t,b->y+b->h);
                btn_quad(b->x+b->w-t,b->y,b->x+b->w,b->y+b->h);
                btn_flush(v0,158.0f/255.0f,176.0f/255.0f,118.0f/255.0f,alpha*0.85f);
            } else if (b->pressed) {
                /* Customiser top strip. */
                btn_flush(v0,6.0f/255.0f,14.0f/255.0f,8.0f/255.0f,alpha);
                v0=btn_count;
                btn_quad(b->x,b->y+b->h-2.0f,b->x+b->w,b->y+b->h);
                btn_flush(v0,78.0f/255.0f,255.0f/255.0f,120.0f/255.0f,
                          alpha*(90.0f/255.0f));
            } else {
                btn_flush(v0,0,0,0,alpha);  /* customiser dim */
            }
            draw_button_text(b,alpha);
            continue;
        }

        if (b->icon==AND_ICON_STICK) {
            float reach=b->w*0.5f;
            float ring_t=reach*0.045f; if (ring_t<2.5f) ring_t=2.5f;
            int v0=btn_count;
            btn_circle_fill(cx,cy,reach);
            btn_flush(v0,0.0f,0.20f,0.0f,alpha*0.14f);
            v0=btn_count;
            btn_circle_outline(cx,cy,reach,ring_t);
            btn_flush(v0,0.10f,0.85f,0.25f,alpha*0.75f);  /* green ring */
            float knob=reach*0.40f;
            v0=btn_count;
            btn_circle_fill(cx+b->kx,cy+b->ky,knob);
            btn_flush(v0,0.55f,0.55f,0.55f,alpha*0.78f);  /* grey knob */
            v0=btn_count;
            btn_circle_outline(cx+b->kx,cy+b->ky,knob,ring_t*0.8f);
            btn_flush(v0,0.75f,0.75f,0.75f,alpha*0.85f);
            if (b->selected) selected_brackets(b,alpha);
            continue;
        }

        if (b->ring) {
            float radius=b->w*0.5f;
            int active=b->pressed||b->lit;
            int v0=btn_count;
            btn_circle_outline(cx,cy,radius+2.0f,2.0f);
            btn_flush(v0,0,0,0,alpha*0.35f);  /* shadow ring */
            v0=btn_count;
            btn_circle_fill(cx,cy,radius);
            if (active)
                btn_flush(v0,38.0f/255.0f,48.0f/255.0f,26.0f/255.0f,
                          alpha*(215.0f/255.0f));
            else
                btn_flush(v0,22.0f/255.0f,28.0f/255.0f,16.0f/255.0f,
                          alpha*(135.0f/255.0f));
            float rim=radius*0.045f; if (rim<2.0f) rim=2.0f;
            if (active) rim*=1.6f;
            v0=btn_count;
            btn_circle_outline(cx,cy,radius,rim);
            if (active)
                btn_flush(v0,190.0f/255.0f,205.0f/255.0f,140.0f/255.0f,alpha);
            else
                btn_flush(v0,158.0f/255.0f,176.0f/255.0f,118.0f/255.0f,
                          alpha*(200.0f/255.0f));
            v0=btn_count;
            old_icon(b->icon,cx,cy,b->w*0.92f);
            btn_flush(v0,238.0f/255.0f,242.0f/255.0f,224.0f/255.0f,alpha);
        }
        if (b->selected) selected_brackets(b,alpha);
        draw_button_text(b,alpha);
    }
    glDisable(GL_BLEND);
    glColor4f(1,1,1,1);
}
