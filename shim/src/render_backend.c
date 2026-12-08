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

/* The fitted menu rect (GL space, y up, like B.vp): the render target's
 * aspect fitted inside the game viewport, centred. Used for pre-transformed
 * (2D) art and for the menu touch transform while a menu is up (B.menu_fit:
 * over gameplay, or on its own on the main menu); recomputed whenever the
 * frame params change. */
static int menu_x, menu_y, menu_w, menu_h;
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
            ox = (float)menu_x;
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

void bk_init(const void *unused)
{
    (void)unused;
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
    if (B.menu_fit && !full && menu_w > 0 && menu_h > 0)
        c_viewport(menu_x, menu_y, menu_w, menu_h);
    else
        c_viewport(B.vp_x, B.vp_y, B.vp_w, B.vp_h);
    double off = texel_snap && (B.vp_w != B.rt_w || B.vp_h != B.rt_h) ? 0.0 : 0.5;
    float m[16];
    ortho_matrix(-off, B.rt_w - off, B.rt_h - off, -off, 0.0, -1.0, m);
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
    /* A blit covers the whole render target (loading screens, video): never
     * the fitted menu rect, even if one happened to be live. */
    c_viewport(B.vp_x, B.vp_y, B.vp_w, B.vp_h);
    float m[16];
    ortho_matrix(0, B.rt_w, B.rt_h, 0, -1, 1, m);
    c_load_matrix(GL_PROJECTION, m);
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
        load_screen_ortho_mode(d->stage[0].tex && d->stage[0].magf == GL_NEAREST, draw_is_full_target(d));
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

/* ---- on-screen performance overlay ---------------------------------------- */

/* 3x5 pixel glyphs, one bit per pixel (4 = left column), rows top to bottom. */
static const uint16_t *glyph(char ch)
{
    static const uint16_t digits[10][5] = {
        { 7, 5, 5, 5, 7 }, { 2, 6, 2, 2, 7 }, { 7, 1, 7, 4, 7 }, { 7, 1, 7, 1, 7 }, { 5, 5, 7, 1, 1 },
        { 7, 4, 7, 1, 7 }, { 7, 4, 7, 5, 7 }, { 7, 1, 1, 1, 1 }, { 7, 5, 7, 5, 7 }, { 7, 5, 7, 1, 7 },
    };
    static const uint16_t letters[26][5] = {
        { 2, 5, 7, 5, 5 }, { 6, 5, 6, 5, 6 }, { 3, 4, 4, 4, 3 }, { 6, 5, 5, 5, 6 }, { 7, 4, 6, 4, 7 },   /* A-E */
        { 7, 4, 6, 4, 4 }, { 7, 4, 5, 5, 7 }, { 5, 5, 7, 5, 5 }, { 7, 2, 2, 2, 7 }, { 1, 1, 1, 5, 2 },   /* F-J */
        { 5, 5, 6, 5, 5 }, { 4, 4, 4, 4, 7 }, { 5, 7, 7, 5, 5 }, { 5, 7, 7, 7, 5 }, { 2, 5, 5, 5, 2 },   /* K-O */
        { 6, 5, 6, 4, 4 }, { 2, 5, 5, 6, 3 }, { 6, 5, 6, 5, 5 }, { 7, 4, 7, 1, 7 }, { 7, 2, 2, 2, 2 },   /* P-T */
        { 5, 5, 5, 5, 7 }, { 5, 5, 5, 5, 2 }, { 5, 5, 7, 7, 5 }, { 5, 5, 2, 5, 5 }, { 5, 5, 2, 2, 2 },   /* U-Y */
        { 7, 1, 2, 4, 7 },                                                                             /* Z */
    };
    static const uint16_t dot[5] = { 0, 0, 0, 0, 2 };
    static const uint16_t plus[5] = { 0, 2, 7, 2, 0 };
    static const uint16_t minus[5] = { 0, 0, 7, 0, 0 };
    static const uint16_t amp[5] = { 2, 5, 2, 5, 3 };
    static const uint16_t slash[5] = { 1, 1, 2, 4, 4 };
    if (ch >= '0' && ch <= '9')
        return digits[ch - '0'];
    if (ch >= 'A' && ch <= 'Z')
        return letters[ch - 'A'];
    if (ch >= 'a' && ch <= 'z')   /* plain-text buttons: "Menu", "Map" */
        return letters[ch - 'a'];
    if (ch == '.')
        return dot;
    if (ch == '+')
        return plus;
    if (ch == '-')
        return minus;
    if (ch == '&')
        return amp;
    if (ch == '/')
        return slash;
    return NULL;
}

/* Overlay quads as a vertex array (immediate mode is a call per vertex in vitaGL),
 * rebuilt only when the text changes. Each quad is two triangles: GL_TRIANGLES is
 * a native sceGxm primitive, unlike the emulated GL_QUADS (see bk_buttons). */
#define OVERLAY_MAX_VERTS 49152
static float ov_verts[OVERLAY_MAX_VERTS * 2];
static int ov_count;

static void ov_quad(float x0, float y0, float x1, float y1)
{
    if (ov_count + 6 > OVERLAY_MAX_VERTS)
        return;
    float *v = &ov_verts[ov_count * 2];
    v[0] = x0; v[1] = y0; v[2] = x1; v[3] = y0; v[4] = x1; v[5] = y1;   /* tri 1 */
    v[6] = x0; v[7] = y0; v[8] = x1; v[9] = y1; v[10] = x0; v[11] = y1; /* tri 2 */
    ov_count += 6;
}

static void overlay_text(float x, float y, float px, const char *s)
{
    for (; *s; s++, x += 4.0f * px) {
        const uint16_t *g = glyph(*s);
        if (!g)
            continue;
        for (int row = 0; row < 5; row++)
            for (int col = 0; col < 3; col++)
                if (g[row] & (4u >> col)) {
                    float x0 = x + (float)col * px, y0 = y + (float)row * px;
                    ov_quad(x0, y0, x0 + px, y0 + px);
                }
    }
}

void bk_overlay(const void *p)
{
    const OverlayCmd *o = p;
    size_t width = 0;
    for (int i = 0; i < OVERLAY_LINES; i++) {
        size_t l = strlen(o->lines[i]);
        width = l > width ? l : width;
    }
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
    glDisableClientState(GL_COLOR_ARRAY);
    glDisableClientState(GL_NORMAL_ARRAY);
    glDisableClientState(GL_TEXTURE_COORD_ARRAY);
    c_viewport(0, 0, B.fb_w, B.fb_h);
    float m[16];
    ortho_matrix(0, B.fb_w, B.fb_h, 0, -1, 1, m);
    c_load_matrix(GL_PROJECTION, m);
    c_load_matrix(GL_MODELVIEW, identity_matrix);
    float px = (float)B.fb_h / 181.0f;   /* ~3 px per font pixel at 544 lines */
    float bw = px * (float)(width * 4u + 2u), bh = px * (float)(OVERLAY_LINES * 6 + 1);
    static char prev[OVERLAY_LINES][40];
    static float prev_px;
    if (memcmp(prev, o->lines, sizeof(prev)) || prev_px != px) {
        memcpy(prev, o->lines, sizeof(prev));
        prev_px = px;
        ov_count = 0;
        ov_quad(0, 0, bw, bh);   /* background: first quad */
        for (int i = 0; i < OVERLAY_LINES; i++)
            overlay_text(px, px * (1.0f + 6.0f * (float)i), px, o->lines[i]);
    }
    /* Background (first quad = 6 verts) in black, then the glyphs in yellow, each
     * group from the start of its own vertex pointer (first = 0). */
    glEnableClientState(GL_VERTEX_ARRAY);
    glVertexPointer(2, GL_FLOAT, 0, ov_verts);
    ptr_cache_reset();
    glColor4f(0, 0, 0, 1);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glColor4f(1, 1, 0, 1);
    if (ov_count > 6) {
        glVertexPointer(2, GL_FLOAT, 0, &ov_verts[6 * 2]);
        ptr_cache_reset();
        glDrawArrays(GL_TRIANGLES, 0, ov_count - 6);
    }
    glColor4f(1, 1, 1, 1);
}

/* ---- portrait refuse prompt ---------------------------------------------- */

/* The prompt's own vertex buffer: bk_overlay's ov_verts carries that
 * overlay's cached geometry, so the prompt must not write into it. Two
 * lines of glyphs are ~300 quads worst case, plus the cover quad. */
#define RP_MAX_VERTS 4096
static float rp_verts[RP_MAX_VERTS * 2];
static int rp_count;

static void rp_quad(float x0, float y0, float x1, float y1)
{
    if (rp_count + 6 > RP_MAX_VERTS)
        return;
    float *v = &rp_verts[rp_count * 2];
    v[0] = x0; v[1] = y0; v[2] = x1; v[3] = y0; v[4] = x1; v[5] = y1;   /* tri 1 */
    v[6] = x0; v[7] = y0; v[8] = x1; v[9] = y1; v[10] = x0; v[11] = y1; /* tri 2 */
    rp_count += 6;
}

static void rp_text(float x, float y, float px, const char *s)
{
    for (; *s; s++, x += 4.0f * px) {
        const uint16_t *g = glyph(*s);
        if (!g)
            continue;
        for (int row = 0; row < 5; row++)
            for (int col = 0; col < 3; col++)
                if (g[row] & (4u >> col)) {
                    float x0 = x + (float)col * px, y0 = y + (float)row * px;
                    rp_quad(x0, y0, x0 + px, y0 + px);
                }
    }
}

/* Portrait: cover the whole drawable black and show "TURN YOUR DEVICE /
 * SIDEWAYS TO PLAY", centred, in the overlay's 3x5 glyphs (capitals only,
 * same scale as the overlay). Drawn after the frame and the touch buttons,
 * so it paints last; the game underneath is untouched -- pausing it is the
 * platform layer's job. The geometry is rebuilt every call (a few hundred
 * quads, portrait only), so there is no cache to go stale on rotation. */
void bk_rotate_prompt(const void *unused)
{
    (void)unused;
    if (B.fb_w <= 0 || B.fb_h <= 0)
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
    glDisableClientState(GL_COLOR_ARRAY);
    glDisableClientState(GL_NORMAL_ARRAY);
    glDisableClientState(GL_TEXTURE_COORD_ARRAY);
    c_viewport(0, 0, B.fb_w, B.fb_h);
    float m[16];
    ortho_matrix(0, B.fb_w, B.fb_h, 0, -1, 1, m);
    c_load_matrix(GL_PROJECTION, m);
    c_load_matrix(GL_MODELVIEW, identity_matrix);
    static const char *const line1 = "TURN YOUR DEVICE";
    static const char *const line2 = "SIDEWAYS TO PLAY";
    float px = (float)B.fb_h / 181.0f;   /* same glyph scale as the overlay */
    float w1 = (float)strlen(line1) * 4.0f * px, w2 = (float)strlen(line2) * 4.0f * px;
    float line_h = 6.0f * px, block_h = 2.0f * line_h;
    float y0 = ((float)B.fb_h - block_h) * 0.5f;
    rp_count = 0;
    rp_quad(0, 0, (float)B.fb_w, (float)B.fb_h);   /* cover: first quad, black */
    rp_text(((float)B.fb_w - w1) * 0.5f, y0, px, line1);
    rp_text(((float)B.fb_w - w2) * 0.5f, y0 + line_h, px, line2);
    /* Cover (first quad = 6 verts) in black, then the glyphs in white, each
     * group from the start of its own vertex pointer (first = 0). */
    glEnableClientState(GL_VERTEX_ARRAY);
    glVertexPointer(2, GL_FLOAT, 0, rp_verts);
    ptr_cache_reset();
    glColor4f(0, 0, 0, 1);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glColor4f(1, 1, 1, 1);
    if (rp_count > 6) {
        glVertexPointer(2, GL_FLOAT, 0, &rp_verts[6 * 2]);
        ptr_cache_reset();
        glDrawArrays(GL_TRIANGLES, 0, rp_count - 6);
    }
    glColor4f(1, 1, 1, 1);
}

/* ---- on-screen touch buttons ---------------------------------------------- */

/* The buttons are untextured, blended quads over the HUD (semi-transparent), in
 * three groups each drawn with one glDrawArrays: bodies (filled, dark), a thin
 * border per button, and labels (bright glyphs). A separate vertex buffer keeps
 * the overlay's cached geometry intact.
 *
 * Each rectangle is two triangles (GL_TRIANGLES): unlike GL_QUADS, which vitaGL
 * emulates as a non-native primitive drawn through a shared, zero-based index
 * buffer (the `first` offset only shifts the vertex stream), GL_TRIANGLES maps
 * straight to a native sceGxm draw. On the real Vita the GL_QUADS path closed the
 * game when the buttons were enabled; the native triangle path draws them fine. */
#define BTN_MAX_VERTS 32768  /* Android discs+rings+solid icons need more than the Vita rects:
                              * a ring button is ~60 (disc) + ~168 (ring) + ~250 (solid icon)
                              * vertices worst case, x12 buttons; 8192 was too close. */
static float btn_verts[BTN_MAX_VERTS * 2];
static int btn_count;

static void btn_quad(float x0, float y0, float x1, float y1)
{
    if (btn_count + 6 > BTN_MAX_VERTS)
        return;
    float *v = &btn_verts[btn_count * 2];
    v[0] = x0; v[1] = y0; v[2] = x1; v[3] = y0; v[4] = x1; v[5] = y1;   /* tri 1 */
    v[6] = x0; v[7] = y0; v[8] = x1; v[9] = y1; v[10] = x0; v[11] = y1; /* tri 2 */
    btn_count += 6;
}

/* A label glyph centred in the button (px = font-pixel size). */
static void btn_label(char ch, float cx, float cy, float px)
{
    const uint16_t *g = glyph(ch);
    if (!g)
        return;
    float x = cx - 1.5f * px, y = cy - 2.5f * px;   /* 3x5 glyph centred */
    for (int row = 0; row < 5; row++)
        for (int col = 0; col < 3; col++)
            if (g[row] & (4u >> col)) {
                float x0 = x + (float)col * px, y0 = y + (float)row * px;
                btn_quad(x0, y0, x0 + px, y0 + px);
            }
}

/* ---- Android on-screen buttons (style 1) ----------------------------------
 * Ray's 1:1 reference (image-a6076f75.png): a dark translucent disc, a thin
 * light circle outline, and a SOLID white filled icon inside. Everything is
 * built from triangles into btn_verts like the Vita path (gl4es/GLES has no
 * reliable line width), so a "line" is a thin quad and a circle is a ring of
 * quads. Coordinates are drawable pixels, y down. "Solid" here means thick
 * strokes (limbs ~7-8u wide, u = s/100) plus filled heads / tips, which read
 * as a filled silhouette at button scale; the disc and the ring are drawn by
 * bk_buttons, not here. The joystick (AND_ICON_STICK) is NOT drawn here at
 * all: bk_buttons draws it in two colour groups (green ring, grey knob),
 * because btn_icon's group is single-colour white. */

static void btn_tri(float ax, float ay, float bx, float by, float cx, float cy)
{
    if (btn_count + 3 > BTN_MAX_VERTS)
        return;
    float *v = &btn_verts[btn_count * 2];
    v[0] = ax; v[1] = ay; v[2] = bx; v[3] = by; v[4] = cx; v[5] = cy;
    btn_count += 3;
}

static void btn_quad4(float x0, float y0, float x1, float y1, float x2, float y2, float x3, float y3)
{
    btn_tri(x0, y0, x1, y1, x2, y2);
    btn_tri(x0, y0, x2, y2, x3, y3);
}

/* A thick line segment (x0,y0)-(x1,y1), thickness t, as one quad. */
static void btn_line(float x0, float y0, float x1, float y1, float t)
{
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    if (len < 0.001f)
        return;
    float nx = -dy / len * t * 0.5f, ny = dx / len * t * 0.5f;
    btn_quad4(x0 + nx, y0 + ny, x1 + nx, y1 + ny, x1 - nx, y1 - ny, x0 - nx, y0 - ny);
}

/* A circle outline (ring) of radius r and thickness t, as quads. */
static void btn_circle_outline(float cx, float cy, float r, float t)
{
    if (r <= 0.0f || t <= 0.0f)
        return;
    const int N = 28;
    float ri = r - t;
    if (ri < 0.0f)
        ri = 0.0f;
    for (int i = 0; i < N; i++) {
        float a0 = (float)i / (float)N * 6.283185307f, a1 = (float)(i + 1) / (float)N * 6.283185307f;
        float c0 = cosf(a0), s0 = sinf(a0), c1 = cosf(a1), s1 = sinf(a1);
        btn_quad4(cx + c0 * r, cy + s0 * r, cx + c1 * r, cy + s1 * r,
                  cx + c1 * ri, cy + s1 * ri, cx + c0 * ri, cy + s0 * ri);
    }
}

/* A ring arc from angle a0 to a1 (radians, y down: 0 = right, PI/2 = down),
 * radius r, thickness t, as quads -- for the reload circular arrows, which
 * are two arcs, not a full ring. */
static void btn_arc_outline(float cx, float cy, float r, float t, float a0, float a1)
{
    if (r <= 0.0f || t <= 0.0f)
        return;
    const int N = 48;
    float ri = r - t;
    if (ri < 0.0f)
        ri = 0.0f;
    for (int i = 0; i < N; i++) {
        float f0 = (float)i / (float)N, f1 = (float)(i + 1) / (float)N;
        float ang0 = a0 + (a1 - a0) * f0, ang1 = a0 + (a1 - a0) * f1;
        float c0 = cosf(ang0), s0 = sinf(ang0), c1 = cosf(ang1), s1 = sinf(ang1);
        btn_quad4(cx + c0 * r, cy + s0 * r, cx + c1 * r, cy + s1 * r,
                  cx + c1 * ri, cy + s1 * ri, cx + c0 * ri, cy + s0 * ri);
    }
}

/* A filled arrowhead triangle at (ex, ey), pointing along the unit tangent
 * (tx, ty): tip `len` ahead, base `wid` wide, centred `len * 0.3` behind. */
static void btn_arrowhead(float ex, float ey, float tx, float ty, float len, float wid)
{
    float px = -ty, py = tx;   /* perpendicular */
    btn_tri(ex + tx * len, ey + ty * len,
            ex - tx * len * 0.3f + px * wid * 0.5f, ey - ty * len * 0.3f + py * wid * 0.5f,
            ex - tx * len * 0.3f - px * wid * 0.5f, ey - ty * len * 0.3f - py * wid * 0.5f);
}

/* A filled circle of radius r (triangle fan). */
static void btn_circle_fill(float cx, float cy, float r)
{
    if (r <= 0.0f)
        return;
    const int N = 20;
    for (int i = 0; i < N; i++) {
        float a0 = (float)i / (float)N * 6.283185307f, a1 = (float)(i + 1) / (float)N * 6.283185307f;
        btn_tri(cx, cy, cx + cosf(a0) * r, cy + sinf(a0) * r, cx + cosf(a1) * r, cy + sinf(a1) * r);
    }
}

/* Multi-character text (the 3x5 glyphs, same scale as the overlay); x,y is the
 * top-left of the first glyph, px the font-pixel size. */
static void btn_text(const char *s, float x, float y, float px)
{
    if (!s)
        return;
    for (; *s; s++, x += 4.0f * px) {
        const uint16_t *g = glyph(*s);
        if (!g)
            continue;
        for (int row = 0; row < 5; row++)
            for (int col = 0; col < 3; col++)
                if (g[row] & (4u >> col)) {
                    float x0 = x + (float)col * px, y0 = y + (float)row * px;
                    btn_quad(x0, y0, x0 + px, y0 + px);
                }
    }
}

/* Width of a text string at font-pixel size px (for centring / hit rects). */
static float btn_text_w(const char *s, float px)
{
    if (!s || !*s)
        return 0.0f;
    return (float)strlen(s) * 4.0f * px - px;
}

/* One Android icon, centred at (cx,cy) in a button of diameter s; px is the
 * font-pixel size. kx,ky is the joystick knob offset (only AND_ICON_STICK
 * uses it, and that icon is drawn by bk_buttons, not here). All icons are
 * SOLID white filled shapes. u = s/100 is the icon unit. */
static void btn_icon(uint8_t icon, float cx, float cy, float s, float px, float kx, float ky)
{
    float r = s * 0.5f, t = px * 0.5f;   /* button radius, line thickness (half a glyph pixel, as in the reference) */
    float u = s / 100.0f;         /* icon unit: 1/100 of the button diameter */
    switch (icon) {
    case AND_ICON_BULLET:        /* fire: a SOLID diagonal rifle bullet (thick body + pointed tip, up-right) */
        btn_line(cx - 16 * u, cy + 16 * u, cx + 6 * u, cy - 6 * u, 14 * u);      /* body */
        btn_circle_fill(cx - 17 * u, cy + 17 * u, 7 * u);                       /* rounded base */
        btn_tri(cx + 10 * u, cy - 2 * u, cx + 2 * u, cy - 10 * u, cx + 26 * u, cy - 26 * u);  /* tip */
        break;
    case AND_ICON_CROSSHAIR:     /* aim: ring + four thick ticks + centre dot, solid white */
        btn_circle_outline(cx, cy, r * 0.60f, t * 2.0f);
        btn_circle_fill(cx, cy, r * 0.11f);
        btn_line(cx - r * 0.80f, cy, cx - r * 0.30f, cy, t * 2.0f);
        btn_line(cx + r * 0.30f, cy, cx + r * 0.80f, cy, t * 2.0f);
        btn_line(cx, cy - r * 0.80f, cx, cy - r * 0.30f, t * 2.0f);
        btn_line(cx, cy + r * 0.30f, cx, cy + r * 0.80f, t * 2.0f);
        break;
    case AND_ICON_RUN:           /* sprint: a solid running figure, mid-stride */
        btn_circle_fill(cx + 2 * u, cy - 30 * u, 6.5f * u);                     /* head */
        btn_line(cx + 2 * u, cy - 22 * u, cx, cy + 4 * u, 8 * u);               /* torso, upright */
        btn_line(cx + 2 * u, cy - 16 * u, cx + 20 * u, cy, 7 * u);              /* arm front, swinging forward */
        btn_line(cx + 2 * u, cy - 16 * u, cx - 16 * u, cy - 2 * u, 7 * u);      /* arm back, swinging back */
        btn_line(cx, cy + 4 * u, cx + 22 * u, cy + 28 * u, 8 * u);              /* leg front, stride forward */
        btn_line(cx, cy + 4 * u, cx - 20 * u, cy + 28 * u, 8 * u);              /* leg back, stride back */
        break;
    case AND_ICON_JUMP:          /* jump: a solid leaping figure, mid-stride */
        btn_circle_fill(cx + 10 * u, cy - 32 * u, 6.5f * u);                    /* head */
        btn_line(cx + 8 * u, cy - 24 * u, cx - 2 * u, cy + 4 * u, 8 * u);        /* torso, leaning forward */
        btn_line(cx + 6 * u, cy - 16 * u, cx + 24 * u, cy - 6 * u, 7 * u);       /* arm front */
        btn_line(cx + 6 * u, cy - 16 * u, cx - 14 * u, cy, 7 * u);               /* arm back */
        btn_line(cx - 2 * u, cy + 4 * u, cx + 18 * u, cy + 28 * u, 8 * u);       /* leg front, extended */
        btn_line(cx - 2 * u, cy + 4 * u, cx - 20 * u, cy + 30 * u, 8 * u);       /* leg back */
        break;
    case AND_ICON_HAMBURGER:     /* menu: three lines */
        btn_line(cx - 20 * u, cy - 16 * u, cx + 20 * u, cy - 16 * u, t);
        btn_line(cx - 20 * u, cy, cx + 20 * u, cy, t);
        btn_line(cx - 20 * u, cy + 16 * u, cx + 20 * u, cy + 16 * u, t);
        break;
    case AND_ICON_GOGGLES:       /* goggles/binoculars: two lens rings + bridge */
        btn_circle_outline(cx - 15 * u, cy - 4 * u, 13 * u, t);               /* lens L */
        btn_circle_outline(cx + 15 * u, cy - 4 * u, 13 * u, t);               /* lens R */
        btn_line(cx - 2 * u, cy - 10 * u, cx + 2 * u, cy - 10 * u, t);        /* bridge */
        btn_line(cx - 15 * u, cy + 9 * u, cx - 22 * u, cy + 22 * u, t);       /* barrel L */
        btn_line(cx + 15 * u, cy + 9 * u, cx + 22 * u, cy + 22 * u, t);       /* barrel R */
        break;
    case AND_ICON_RELOAD:        /* reload: circular arc + arrow + small upright bullet (PlayIGI) */
        btn_arc_outline(cx, cy, r * 0.62f, t * 2.4f, 0.35f, 5.45f);
        btn_arrowhead(cx + cosf(5.45f) * r * 0.62f, cy + sinf(5.45f) * r * 0.62f,
                      -sinf(5.45f), cosf(5.45f), 11 * u, 10 * u);
        btn_quad(cx - 7 * u, cy - 2 * u, cx + 7 * u, cy + 16 * u);
        btn_tri(cx - 7 * u, cy - 4 * u, cx + 7 * u, cy - 4 * u, cx, cy - 19 * u);
        break;
    case AND_ICON_USE:           /* use: a solid hand (palm + four fingers + thumb) */
        btn_line(cx - 13 * u, cy - 4 * u, cx - 13 * u, cy - 20 * u, 6 * u);     /* fingers */
        btn_line(cx - 5 * u, cy - 6 * u, cx - 5 * u, cy - 24 * u, 6 * u);
        btn_line(cx + 3 * u, cy - 6 * u, cx + 3 * u, cy - 24 * u, 6 * u);
        btn_line(cx + 11 * u, cy - 4 * u, cx + 11 * u, cy - 18 * u, 6 * u);
        btn_quad4(cx - 16 * u, cy - 2 * u, cx + 16 * u, cy - 2 * u,
                  cx + 14 * u, cy + 22 * u, cx - 14 * u, cy + 22 * u);          /* palm */
        btn_line(cx + 14 * u, cy + 6 * u, cx + 26 * u, cy - 8 * u, 7 * u);      /* thumb */
        break;
    case AND_ICON_WEAPON:        /* next weapon: two solid opposing arrows */
        btn_line(cx - 20 * u, cy - 10 * u, cx + 14 * u, cy - 10 * u, t * 2.5f);
        btn_line(cx + 20 * u, cy - 10 * u, cx + 8 * u, cy - 18 * u, t * 2.5f);
        btn_line(cx + 20 * u, cy - 10 * u, cx + 8 * u, cy - 2 * u, t * 2.5f);
        btn_line(cx + 20 * u, cy + 10 * u, cx - 14 * u, cy + 10 * u, t * 2.5f);
        btn_line(cx - 20 * u, cy + 10 * u, cx - 8 * u, cy + 2 * u, t * 2.5f);
        btn_line(cx - 20 * u, cy + 10 * u, cx - 8 * u, cy + 18 * u, t * 2.5f);
        break;
    case AND_ICON_CROUCH:        /* crouch: a solid crouching person, facing right */
        btn_circle_fill(cx - 8 * u, cy - 28 * u, 7 * u);                        /* head */
        btn_line(cx - 6 * u, cy - 20 * u, cx + 4 * u, cy + 2 * u, 8 * u);        /* torso, leaning forward */
        btn_line(cx - 4 * u, cy - 14 * u, cx + 16 * u, cy + 6 * u, 7 * u);       /* arm, reaching to the knee */
        btn_line(cx + 4 * u, cy + 2 * u, cx + 24 * u, cy + 12 * u, 8 * u);       /* front thigh */
        btn_line(cx + 24 * u, cy + 12 * u, cx + 20 * u, cy + 30 * u, 7 * u);     /* front shin */
        btn_line(cx + 4 * u, cy + 2 * u, cx - 14 * u, cy + 14 * u, 8 * u);       /* back thigh */
        btn_line(cx - 14 * u, cy + 14 * u, cx - 20 * u, cy + 30 * u, 7 * u);     /* back shin */
        break;
    case AND_ICON_GRENADE:       /* alt: grenade silhouette (PlayIGI) */
        btn_quad(cx - 10 * u, cy - 24 * u, cx + 10 * u, cy - 14 * u);           /* fuse cap */
        btn_line(cx + 10 * u, cy - 20 * u, cx + 22 * u, cy - 26 * u, 4 * u);    /* spoon/pin */
        btn_circle_fill(cx, cy + 6 * u, 20 * u);                                /* body */
        break;
    case AND_ICON_PREV:          /* '<' chevron */
        btn_line(cx + 10 * u, cy - 22 * u, cx - 12 * u, cy, 7 * u);
        btn_line(cx - 12 * u, cy, cx + 10 * u, cy + 22 * u, 7 * u);
        break;
    case AND_ICON_NEXT:          /* '>' chevron */
        btn_line(cx - 10 * u, cy - 22 * u, cx + 12 * u, cy, 7 * u);
        btn_line(cx + 12 * u, cy, cx - 10 * u, cy + 22 * u, 7 * u);
        break;
    case AND_ICON_MAP:           /* map computer folded map icon (PlayIGI) */
        btn_line(cx - 26 * u, cy - 18 * u, cx - 9 * u, cy - 26 * u, 5 * u);
        btn_line(cx - 9 * u, cy - 26 * u, cx + 9 * u, cy - 18 * u, 5 * u);
        btn_line(cx + 9 * u, cy - 18 * u, cx + 26 * u, cy - 26 * u, 5 * u);
        btn_line(cx - 26 * u, cy + 22 * u, cx - 9 * u, cy + 14 * u, 5 * u);
        btn_line(cx - 9 * u, cy + 14 * u, cx + 9 * u, cy + 22 * u, 5 * u);
        btn_line(cx + 9 * u, cy + 22 * u, cx + 26 * u, cy + 14 * u, 5 * u);
        btn_line(cx - 26 * u, cy - 18 * u, cx - 26 * u, cy + 22 * u, 5 * u);
        btn_line(cx - 9 * u, cy - 26 * u, cx - 9 * u, cy + 14 * u, 5 * u);
        btn_line(cx + 9 * u, cy - 18 * u, cx + 9 * u, cy + 22 * u, 5 * u);
        btn_line(cx + 26 * u, cy - 26 * u, cx + 26 * u, cy + 14 * u, 5 * u);
        break;
    case AND_ICON_PAUSE:         /* '||' pause bars (PlayIGI) */
        btn_quad(cx - 18 * u, cy - 22 * u, cx - 5 * u, cy + 22 * u);
        btn_quad(cx + 5 * u, cy - 22 * u, cx + 18 * u, cy + 22 * u);
        break;
    case AND_ICON_PEEK:          /* peek/lean: a head + shoulder leaning out past a wall edge */
        btn_line(cx + 18 * u, cy - 30 * u, cx + 18 * u, cy + 30 * u, 6 * u);   /* wall edge */
        btn_circle_fill(cx - 2 * u, cy - 18 * u, 10 * u);                      /* head */
        btn_line(cx - 4 * u, cy - 8 * u, cx - 14 * u, cy + 22 * u, 9 * u);     /* torso, leaning */
        btn_line(cx - 8 * u, cy + 2 * u, cx + 10 * u, cy + 14 * u, 7 * u);     /* arm to the wall */
        break;
    case AND_ICON_ZOOM_IN:       /* optic zoom in: magnifier + plus */
        btn_circle_outline(cx - 6 * u, cy - 6 * u, 20 * u, t * 2.0f);
        btn_line(cx + 8 * u, cy + 8 * u, cx + 26 * u, cy + 26 * u, 8 * u);     /* handle */
        btn_line(cx - 16 * u, cy - 6 * u, cx + 4 * u, cy - 6 * u, 6 * u);
        btn_line(cx - 6 * u, cy - 16 * u, cx - 6 * u, cy + 4 * u, 6 * u);
        break;
    case AND_ICON_ZOOM_OUT:      /* optic zoom out: magnifier + minus */
        btn_circle_outline(cx - 6 * u, cy - 6 * u, 20 * u, t * 2.0f);
        btn_line(cx + 8 * u, cy + 8 * u, cx + 26 * u, cy + 26 * u, 8 * u);     /* handle */
        btn_line(cx - 16 * u, cy - 6 * u, cx + 4 * u, cy - 6 * u, 6 * u);
        break;
    case AND_ICON_STICK:         /* joystick: drawn by bk_buttons in its own green groups */
        (void)kx; (void)ky; (void)r;
        break;
    default:
        break;
    }
}

void bk_buttons(const void *p)
{
    const ButtonsCmd *c = p;
    if (c->n <= 0)
        return;
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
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
    float px = (float)B.fb_h / 181.0f;   /* same glyph scale as the overlay */
    float bw = px;                        /* border thickness */
    float abw = (float)B.fb_h * 0.0045f;  /* PlayIGI ~2px green ring thickness */
    if (abw < 1.5f) abw = 1.5f;

    /* State bucket per Android button: 0 idle, 1 lit (USE nearby), 2 pressed. */
    btn_count = 0;
    /* Group 1: filled bodies (Vita only). */
    int g1_first = btn_count;
    for (int i = 0; i < c->n; i++) {
        const OnscreenButton *b = &c->b[i];
        if (b->style)
            continue;
        btn_quad(b->x, b->y, b->x + b->w, b->y + b->h);
    }
    int g1_n = btn_count - g1_first;
    /* Groups 2a/2b: Vita frames. */
    int g2_first[2], g2_n[2];
    for (int pass = 0; pass < 2; pass++) {
        g2_first[pass] = btn_count;
        for (int i = 0; i < c->n; i++) {
            const OnscreenButton *b = &c->b[i];
            if (b->style || (int)b->pressed != pass)
                continue;
            float x0 = b->x, y0 = b->y, x1 = b->x + b->w, y1 = b->y + b->h;
            btn_quad(x0, y0, x1, y0 + bw);
            btn_quad(x0, y1 - bw, x1, y1);
            btn_quad(x0, y0, x0 + bw, y1);
            btn_quad(x1 - bw, y0, x1, y1);
        }
        g2_n[pass] = btn_count - g2_first[pass];
    }
    /* Group 3: Vita labels. */
    int g3_first = btn_count;
    for (int i = 0; i < c->n; i++) {
        const OnscreenButton *b = &c->b[i];
        if (!b->style && b->label)
            btn_label(b->label, b->x + b->w * 0.5f, b->y + b->h * 0.5f, px);
    }
    int g3_n = btn_count - g3_first;

    /* Android buttons (style 1) */
    for (int i = 0; i < c->n; i++) {
        const OnscreenButton *b = &c->b[i];
        if (!b->style)
            continue;
        float cx = b->x + b->w * 0.5f, cy = b->y + b->h * 0.5f;
        if (b->icon == AND_ICON_SKIP_RING) {
            /* Old-port prompt: off-white HOLD TO SKIP left of a bottom-right
             * ring. The rect is the ring plus its dark backing disc; alpha is
             * the prompt fade and progress fills clockwise from the top. */
            float opacity = b->alpha < 0.0f ? 0.0f : (b->alpha > 1.0f ? 1.0f : b->alpha);
            float progress = b->progress < 0.0f ? 0.0f : (b->progress > 1.0f ? 1.0f : b->progress);
            float thickness = b->w * 0.075f;       /* 6 of the 80-unit outer diameter */
            float radius = b->w * 0.5f - thickness;
            int v0 = btn_count;
            btn_circle_fill(cx, cy, radius + thickness);
            int vn = btn_count - v0;
            if (vn > 0) {
                glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                ptr_cache_reset();
                glColor4f(0.0f, 0.0f, 0.0f, (160.0f / 255.0f) * opacity);
                glDrawArrays(GL_TRIANGLES, 0, vn);
            }
            v0 = btn_count;
            btn_circle_outline(cx, cy, radius, thickness);
            vn = btn_count - v0;
            if (vn > 0) {
                glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                ptr_cache_reset();
                glColor4f(236.0f / 255.0f, 235.0f / 255.0f, 230.0f / 255.0f,
                          (70.0f / 255.0f) * opacity);
                glDrawArrays(GL_TRIANGLES, 0, vn);
            }
            if (progress > 0.0f) {
                v0 = btn_count;
                btn_arc_outline(cx, cy, radius, thickness, -1.5707963f,
                                -1.5707963f + 6.2831853f * progress);
                vn = btn_count - v0;
                if (vn > 0) {
                    glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                    ptr_cache_reset();
                    glColor4f(236.0f / 255.0f, 235.0f / 255.0f, 230.0f / 255.0f, opacity);
                    glDrawArrays(GL_TRIANGLES, 0, vn);
                }
            }
            if (b->text[0]) {
                float tw = btn_text_w(b->text, px);
                float tx = cx - radius - px * 4.0f - tw;
                float ty = cy - 2.5f * px;
                v0 = btn_count;
                btn_text(b->text, tx, ty + px * 0.34f, px);
                vn = btn_count - v0;
                if (vn > 0) {
                    glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                    ptr_cache_reset();
                    glColor4f(0.0f, 0.0f, 0.0f, (160.0f / 255.0f) * opacity);
                    glDrawArrays(GL_TRIANGLES, 0, vn);
                }
                v0 = btn_count;
                btn_text(b->text, tx, ty, px);
                vn = btn_count - v0;
                if (vn > 0) {
                    glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                    ptr_cache_reset();
                    glColor4f(236.0f / 255.0f, 235.0f / 255.0f, 230.0f / 255.0f, opacity);
                    glDrawArrays(GL_TRIANGLES, 0, vn);
                }
            }
            continue;
        }
        float ba = (b->alpha > 0.05f) ? b->alpha : 1.0f;
        int st = b->pressed ? 2 : (b->lit ? 1 : 0);

        /* Disc */
        if (b->ring && b->icon != AND_ICON_NONE && b->icon != AND_ICON_STICK) {
            int v0 = btn_count;
            btn_circle_fill(cx, cy, b->w * 0.5f);
            int vn = btn_count - v0;
            if (vn > 0) {
                glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                ptr_cache_reset();
                float disc_a = (st == 2 ? 0.45f : (st == 1 ? 0.40f : 0.22f)) * ba;
                glColor4f(0.0f, st == 1 ? 0.667f : 0.235f, 0.0f, disc_a);
                glDrawArrays(GL_TRIANGLES, 0, vn);
            }
        }
        /* Ring / Outline */
        if (b->icon != AND_ICON_NONE && b->icon != AND_ICON_STICK && b->ring) {
            int v0 = btn_count;
            float rw = (b->icon == AND_ICON_BULLET) ? abw * 1.45f : abw;
            btn_circle_outline(cx, cy, b->w * 0.5f, rw);
            if (st == 1)
                btn_circle_outline(cx, cy, b->w * 0.5f + rw * 1.5f, rw * 0.8f);
            int vn = btn_count - v0;
            if (vn > 0) {
                glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                ptr_cache_reset();
                float ring_a = (st == 2 ? 0.90f : (st == 1 ? 0.95f : 0.55f)) * ba;
                glColor4f(st == 1 ? 0.549f : 0.0f, st == 1 ? 1.0f : 0.784f, st == 1 ? 0.549f : 0.0f, ring_a);
                glDrawArrays(GL_TRIANGLES, 0, vn);
            }
        } else if (b->icon == AND_ICON_NONE && b->pill) {
            int v0 = btn_count;
            float x0 = b->x, y0 = b->y, x1 = b->x + b->w, y1 = b->y + b->h;
            btn_quad(x0, y0, x1, y0 + abw);
            btn_quad(x0, y1 - abw, x1, y1);
            btn_quad(x0, y0, x0 + abw, y1);
            btn_quad(x1 - abw, y0, x1, y1);
            int vn = btn_count - v0;
            if (vn > 0) {
                glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                ptr_cache_reset();
                glColor4f(0.0f, 0.784f, 0.0f, 0.55f * ba);
                glDrawArrays(GL_TRIANGLES, 0, vn);
            }
        }
        /* Icon */
        if (b->icon != AND_ICON_NONE && b->icon != AND_ICON_STICK) {
            int v0 = btn_count;
            float icy = b->text[0] ? cy - b->h * 0.16f : cy;
            float isz = b->text[0] ? b->w * 0.72f : b->w;
            btn_icon(b->icon, cx, icy, isz, px, b->kx, b->ky);
            int vn = btn_count - v0;
            if (vn > 0) {
                glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                ptr_cache_reset();
                float icon_a = (st == 2 ? 1.0f : (st == 1 ? 1.0f : 0.85f)) * ba;
                glColor4f(0.431f, 1.0f, 0.431f, icon_a);
                glDrawArrays(GL_TRIANGLES, 0, vn);
            }
        }
        /* Text */
        if (b->text[0]) {
            int v0 = btn_count;
            float tpx = b->icon != AND_ICON_NONE ? px * 0.78f : px;
            float tw = btn_text_w(b->text, tpx);
            float tx = b->x + (b->w - tw) * 0.5f;
            float ty = (b->icon != AND_ICON_NONE)
                     ? (b->y + b->h * 0.72f - 2.5f * tpx)
                     : (b->y + (b->h - 5.0f * tpx) * 0.5f);
            btn_text(b->text, tx, ty, tpx);
            int vn = btn_count - v0;
            if (vn > 0) {
                glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                ptr_cache_reset();
                if (b->icon == AND_ICON_NONE)
                    glColor4f(1.0f, 1.0f, 1.0f, 0.95f * ba);  /* plain white text */
                else
                    glColor4f(0.431f, 1.0f, 0.431f, 0.95f * ba);
                glDrawArrays(GL_TRIANGLES, 0, vn);
            }
        }
        /* Joystick */
        if (b->icon == AND_ICON_STICK) {
            int v0 = btn_count;
            btn_circle_fill(cx, cy, b->w * 0.5f);
            int vn = btn_count - v0;
            if (vn > 0) {
                glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                ptr_cache_reset();
                glColor4f(0.0f, 0.235f, 0.0f, 0.12f * ba);
                glDrawArrays(GL_TRIANGLES, 0, vn);
            }

            v0 = btn_count;
            btn_circle_outline(cx, cy, b->w * 0.5f, abw);
            vn = btn_count - v0;
            if (vn > 0) {
                glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                ptr_cache_reset();
                glColor4f(0.0f, 0.784f, 0.0f, 0.45f * ba);
                glDrawArrays(GL_TRIANGLES, 0, vn);
            }

            v0 = btn_count;
            btn_circle_fill(cx + b->kx, cy + b->ky, b->w * 0.5f * (12.0f / 26.0f));
            vn = btn_count - v0;
            if (vn > 0) {
                glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                ptr_cache_reset();
                glColor4f(0.55f, 0.55f, 0.55f, 0.55f * ba);   /* grey knob */
                glDrawArrays(GL_TRIANGLES, 0, vn);
            }

            v0 = btn_count;
            btn_circle_outline(cx + b->kx, cy + b->ky, b->w * 0.5f * (12.0f / 26.0f), abw);
            vn = btn_count - v0;
            if (vn > 0) {
                glVertexPointer(2, GL_FLOAT, 0, &btn_verts[v0 * 2]);
                ptr_cache_reset();
                glColor4f(0.431f, 1.0f, 0.431f, 0.80f * ba);
                glDrawArrays(GL_TRIANGLES, 0, vn);
            }
        }
    }
    glDisable(GL_BLEND);   /* leave blend off, as every 2D path here expects on entry */
    glColor4f(1, 1, 1, 1);
}
