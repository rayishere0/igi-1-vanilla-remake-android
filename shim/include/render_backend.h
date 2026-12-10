/* The renderer's GL backend (render_backend.c) and the commands render_gl.c
 * sends it.
 *
 * render_gl.c is the front end: it keeps the Direct3D state, batches and packs
 * vertices and uploads textures. Everything that sets GL state through the
 * renderer's state caches is a backend command, carrying a copy of the state it
 * needs, so it can run on the render thread (render_queue.h: rq_exec) while the
 * game goes on changing g_rs. Without the render thread the commands run at once.
 *
 * Include after the GL headers. */
#ifndef IGI_RENDER_BACKEND_H
#define IGI_RENDER_BACKEND_H

#include "render.h"

/* Interleaved vertex layout of a draw or batch. */
typedef struct Layout {
    int pretransformed, has_normal, has_color, has_spec, ntex;   /* draw key */
    int full_target;    /* pre-transformed draw covering the whole render target
                           (menu backdrop/dim): classified in the front end before
                           batching, drawn full-viewport while a menu is up */
    int pos_size;               /* 4: pre-transformed (x/w, y/w, z/w, 1/w); 3: object space */
    int use_color;
    int use_fog;                /* game vertex fog taken from the specular alpha (Vita: right after uv0) */
    int stages;                 /* texture stages the backend enables */
    int uv_src[MAX_STAGES];     /* RVertex uv set feeding each stage, -1 = none */
    uint32_t stride;            /* bytes per interleaved vertex */
    uint32_t off_col, off_nrm, off_fog, off_uv[MAX_STAGES];
} Layout;

/* Where a draw's attributes live: client arrays (vbo 0) or offsets into a buffer
 * object; ibo: indices at offset 0 of that buffer object (idx ignored). On the
 * Vita, vbo_data/ibo_data (when set) are first given to the buffer objects with
 * vglBufferData (the GPU arena). */
typedef struct DrawArrays {
    GLuint vbo, ibo;
    int stride;
    const void *pos, *col, *nrm, *fog, *uv[MAX_STAGES];
    const void *vbo_data, *ibo_data;
} DrawArrays;

/* Front-end settings the backend works with (sent when they change). */
typedef struct FrameParams {
    int rt_w, rt_h;             /* game resolution */
    int fb_w, fb_h;             /* drawable */
    int vp_x, vp_y, vp_w, vp_h; /* game image inside the drawable */
    int diag;                   /* diagnostic mode (DIAG_*) */
    int cull_override;          /* 0 normal, 1 off, 2 flipped */
    int z_remap;                /* remap D3D clip z to GL's (before the diagnostic flip) */
    int timing;                 /* measure state/draw time (single thread only) */
    int menu_fit;               /* 1: a menu is up. Standalone menus stretch their
                                   640-authored art over the whole game viewport
                                   (Ray's picked composition: wider logo/panel/text,
                                   nothing cropped, no side fill). Pause menus draw
                                   pre-transformed (2D) art in the fitted rect while
                                   the 3D scene behind them fills the whole screen;
                                   a full-target backdrop draw fills it too. 0
                                   everywhere else (gameplay HUD and the map
                                   computer included). */
    int menu_over_gameplay;     /* 1: the menu sits over the 3D scene (pause):
                                   fitted rect, scene at the sides, no stretch */
} FrameParams;

enum { DIAG_NONE, DIAG_NO_BATCH, DIAG_NO_CULL, DIAG_FLIP_ZREMAP, DIAG_NO_SCREEN, DIAG_NO_3D, DIAG_DEPTH_LEQUAL,
       DIAG_NO_COMPACT, DIAG_USEPROGRAM, DIAG_ZERO_UV, DIAG_LEVEL0, DIAG_NO_NEARCLIP, DIAG_NO_VB_CACHE, DIAG_VBO,
       DIAG_COUNT };

/* A texture stage as the draw uses it. */
typedef struct DrawStage {
    GLuint tex;                 /* 0: stage disabled */
    uint32_t colorop, colorarg1, colorarg2, alphaop, alphaarg1, alphaarg2;
    int sampler;                /* send the sampler state below (it changed for this texture) */
    GLint minf, magf, wrap_s, wrap_t, max_level;
} DrawStage;

/* One draw: the render state it needs and its arrays. */
typedef struct DrawCmd {
    int prim;
    uint32_t nv, ni;
    const uint16_t *idx;        /* client indices (A.ibo == 0), NULL for glDrawArrays */
    Layout L;
    DrawArrays A;
    /* D3D render states (by number) */
    uint32_t zenable, fillmode, shademode, zwrite, alphatest, srcblend, destblend, cullmode, zfunc, alpharef,
        alphafunc, blend, fog, fogcolor, fogtablemode, fogstart, fogend, fogdensity, colorkey, lighting,
        fogvertexmode, tfactor;
    DrawStage stage[MAX_STAGES];
    /* transforms (not for pre-transformed draws) */
    int32_t vp_x, vp_y, vp_w, vp_h;
    float vp_minz, vp_maxz;
    float world[16], view[16], proj[16];
} DrawCmd;

/* Fixed-function lighting inputs (sent when g_light_serial changes). */
typedef struct LightSnapshot {
    uint32_t ambient, color_material, normalize;
    float mat[17];              /* diffuse, ambient, specular, emissive, power */
    float view[16];
    Light lights[MAX_LIGHTS];   /* disabled lights all zero */
} LightSnapshot;

#define CLEAR_MAX_RECTS 16
typedef struct ClearCmd {
    GLbitfield mask;
    float color[4], z;
    int restore_mask;           /* depth writes off while scissoring (not clearing depth) */
    uint32_t n;
    struct {
        int full;               /* whole drawable: no scissor */
        GLint x, y;
        GLsizei w, h;
    } r[CLEAR_MAX_RECTS];
} ClearCmd;

/* RGBA8 pixels drawn as a textured quad over the render target (2D blits). */
typedef struct QuadCmd {
    const uint32_t *px;         /* valid until the command has run */
    GLuint tex;
    int w, h, blend;
    Rect sr, dr;
} QuadCmd;

#define OVERLAY_LINES 12
typedef struct OverlayCmd {
    char lines[OVERLAY_LINES][40];
} OverlayCmd;

/* On-screen touch buttons, given in drawable (fb) pixels with y down.
 * Style 0 is the Vita look. Style 2 is Ray's previous completed IGI 1
 * project's Android controls: dark discs with thin white borders and
 * vector glyphs, with standard font text for every word. The joystick
 * is a thin white ring and grey knob, no figure. Plain "Menu"/"Map"
 * text has no disc. The platform owns layout and hit-testing; the
 * backend only draws. */
#define BUTTONS_MAX 40   /* old-port elements + customiser chrome + skip prompt */
/* Android button icons (style 2: the old completed port's glyphs). */
enum {
    AND_ICON_NONE,
    AND_ICON_BULLET,
    AND_ICON_STICK,
    AND_ICON_SKIP_RING,
    AND_ICON_OLD_SCOPE,
    AND_ICON_OLD_RELOAD,
    AND_ICON_OLD_JUMP,
    AND_ICON_OLD_CROUCH,
    AND_ICON_OLD_PEEK,
    AND_ICON_OLD_PLUS,
    AND_ICON_OLD_MINUS,
    AND_ICON_OLD_WEAPON,
    AND_ICON_OLD_USE,
    AND_ICON_OLD_BINOCULARS,
    AND_ICON_OLD_CLOSE,
    AND_ICON_OLD_TEXT,
    AND_ICON_OLD_PANEL,
    AND_ICON_OLD_LABEL
};
typedef struct OnscreenButton {
    float x, y, w, h;   /* drawable pixels, y down from the top-left */
    char label;         /* 'A'..'Z' / '0'..'9', 0 = none (Vita style only) */
    uint8_t pressed;    /* highlight while held */
    uint8_t lit;        /* Android: Use is live (something usable nearby) */
    uint8_t style;      /* 0 = Vita rect+letter, 2 = old-port Android controls */
    uint8_t icon;       /* Android icon (AND_ICON_*), 0 = none */
    uint8_t pill;       /* Android: draw a thin outline around the text rect */
    uint8_t ring;       /* Android: draw the circle outline/disc (0 = bare icon/text) */
    char text[96];      /* standard-text label, "" = none */
    float kx, ky;       /* Android joystick knob offset from the button centre, px */
    float alpha;        /* Opacity multiplier 0.1 .. 1.0 (skip prompt: exact 0..1) */
    float progress;     /* skip prompt only: hold progress 0..1 */
    float text_size;    /* standard-text cap height in drawable px, 0 = default */
    uint8_t text_align; /* 0 centre, 1 left, 2 right (within x..x+w) */
    uint8_t text_r, text_g, text_b;
    uint8_t selected;   /* customiser selection brackets */
} OnscreenButton;
typedef struct ButtonsCmd {
    int n;
    OnscreenButton b[BUTTONS_MAX];
} ButtonsCmd;

void bk_params(const void *frame_params);
void bk_init(const void *unused);       /* viewport and clear after a mode set */
void bk_bars(const void *unused);       /* black bars around the game image */
void bk_clear(const void *clear_cmd);
void bk_quad(const void *quad_cmd);
void bk_lights(const void *light_snapshot);
void bk_draw(const void *draw_cmd);
/* Sends a texture stage's sampler state on its own (normally part of bk_draw). */
void bk_sampler(const void *draw_stage);
void bk_overlay(const void *overlay_cmd);
/* Portrait refuse prompt: full-screen "turn your device sideways" cover,
 * drawn by the front end when the drawable is portrait (render_gl.c). */
void bk_rotate_prompt(const void *unused);
/* On-screen touch buttons (semi-transparent rounded rects with a letter). */
void bk_buttons(const void *buttons_cmd);

/* Cigarette prop + smoke (cigprop.c): world-space vertices drawn with
 * the scene view/proj and depth test against the world depth buffer.
 * verts points into rq_data() memory, valid until the frame executes.
 * First opaque_count verts: untextured vertex-colour triangles (the
 * cigarette). Remaining smoke_count: alpha-blended billboards sampled
 * from a procedural radial-gradient texture (uv 0..1). */
typedef struct {
    float pos[3];
    uint8_t color[4];
    float uv[2];
} CigPropVertex;
typedef struct {
    float view[16], proj[16];
    int vp_x, vp_y, vp_w, vp_h;
    float vp_minz, vp_maxz;
    const CigPropVertex *verts;
    uint32_t opaque_count, smoke_count;
} CigPropCmd;
void bk_cigprop(const void *p);
/* Single-thread mode with timing on: state setup and draw-call microseconds since the last call. */
void bk_take_timing(uint64_t *state_us, uint64_t *gl_us);
/* The menu transform: how the backend maps game coordinates to drawable
 * pixels, and how the platform must map a touch back to game coordinates.
 *
 *   screen_x = game_x * (*scale_x) + (*offset_x)
 *   screen_y = game_y * (*scale_y) + (*offset_y)
 *
 * Both spaces are y DOWN from the top-left; standalone-menu game space
 * is the 640-authored art window (0..rt_h*640/480 by 0..rt_h), pause
 * game space is 0..rt_w by 0..rt_h, and screen space is drawable pixels
 * (0..fb_w by 0..fb_h). (*offset_x, *offset_y) is the drawn menu's
 * top-left corner in drawable pixels. The inverse (touch to game) is
 * game = (screen - offset) / scale, clamped by the caller to the guest
 * mode. Before the first frame the transform is the identity (scales 1,
 * offsets 0). It is always the SAME transform the backend draws the
 * menu's 2D art with, so drawing and hit-testing cannot drift apart. */
void render_backend_menu_transform(float *scale_x, float *scale_y, float *offset_x, float *offset_y);

#endif
