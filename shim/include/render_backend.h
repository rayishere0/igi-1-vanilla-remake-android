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
    int menu_fit;               /* 1: a menu is up over gameplay (pause menu, its options,
                                   its dialogs) -- draw pre-transformed (2D) art in the
                                   fitted menu rect (near-4:3, centred) instead of
                                   stretched across the whole viewport, so menu items sit
                                   close together and are tappable. The 3D scene behind
                                   the menu still fills the whole screen (its draws use
                                   the full viewport), and the main menu -- no 3D scene
                                   behind it -- stays stretched full-width with no black
                                   bars. 0 everywhere else (gameplay HUD included). */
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

/* On-screen touch buttons (Vita onscreen_buttons=1): semi-transparent rounded
 * rects with a one-letter label, given in drawable (fb) pixels with y down.
 * Drawn over the HUD in gameplay; the touch code hit-tests the same rectangles.
 *
 * Android (style 1) uses the same command but a different look (Ray's 1:1
 * reference, workspace/user/media_library/image/image-a6076f75.png, measured
 * 2026-12-07): a dark translucent circular disc behind a thin light outline,
 * with a SOLID white filled icon inside (no line shapes, no glow) -- never
 * the Vita's rect+letter look. style 0 is the Vita look and is unchanged.
 * The joystick is the exception: no disc, a green ring, and a solid grey
 * knob that follows the stick deflection (kx, ky); no figure in the middle
 * (Ray, 2026-12-07). Plain white text ("Map") has no disc and no ring. The
 * cutscene hold-to-skip prompt is a separate bottom-right ring + label.
 * The Platform phase owns the layout (which button, where, in drawable
 * pixels); the backend only draws what it is given. */
#define BUTTONS_MAX 28   /* 17 Android buttons + skip prompt + customise toolbar headroom */
/* Android button icons (style 1 only), aligned with PlayIGI.com's green
 * circular touch HUD (`AND_ICON_STICK` is drawn as the green ring + knob,
 * and new values are appended after AND_ICON_CROUCH so existing numeric ids
 * stay stable). */
enum {
    AND_ICON_NONE,       /* no icon (text only) */
    AND_ICON_BULLET,     /* fire: a solid diagonal bullet */
    AND_ICON_CROSSHAIR,  /* zoom/aim: crosshair ring + four ticks + centre dot */
    AND_ICON_RUN,        /* sprint: a running figure, solid */
    AND_ICON_JUMP,       /* jump: a leaping figure, solid */
    AND_ICON_HAMBURGER,  /* three lines */
    AND_ICON_GOGGLES,    /* binoculars: two lens barrels + bridge */
    AND_ICON_RELOAD,     /* reload: circular refresh arrow + bullet */
    AND_ICON_USE,        /* use/activate: open hand */
    AND_ICON_WEAPON,     /* weapon switcher center fallback icon */
    AND_ICON_STICK,      /* joystick: translucent green ring + knob at (kx, ky) */
    AND_ICON_CROUCH,     /* crouch: a crouching person */
    AND_ICON_GRENADE,    /* alt fire: grenade silhouette */
    AND_ICON_PREV,       /* prev weapon: '<' chevron */
    AND_ICON_NEXT,       /* next weapon: '>' chevron */
    AND_ICON_MAP,        /* map computer: folded map icon */
    AND_ICON_PAUSE,      /* pause: '||' bars */
    AND_ICON_PEEK,       /* peek/lean: head leaning out past a wall edge */
    AND_ICON_ZOOM_IN,    /* optic zoom in: magnifier + plus */
    AND_ICON_ZOOM_OUT,   /* optic zoom out: magnifier + minus */
    AND_ICON_SKIP_RING   /* cutscene hold-to-skip progress ring + label */
};
typedef struct OnscreenButton {
    float x, y, w, h;   /* drawable pixels, y down from the top-left */
    char label;         /* 'A'..'Z' / '0'..'9', 0 = none (Vita style only) */
    uint8_t pressed;    /* highlight while held */
    uint8_t lit;        /* Android: glowing active state (PlayIGI .touch-use.lit) */
    uint8_t style;      /* 0 = Vita rect+letter, 1 = Android green PlayIGI circle/icon/text */
    uint8_t icon;       /* Android icon (AND_ICON_*), 0 = none */
    uint8_t pill;       /* Android: draw a thin outline around the text rect */
    uint8_t ring;       /* Android: draw the circle outline/disc (0 = bare icon/text) */
    char text[32];      /* Android text label ("17 / 49", "HOLD TO SKIP"), "" = none */
    float kx, ky;       /* Android joystick knob offset from the button centre, px */
    float alpha;        /* Opacity multiplier 0.1 .. 1.0 (skip prompt: exact 0..1) */
    float progress;     /* skip prompt only: hold progress 0..1 */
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
/* Single-thread mode with timing on: state setup and draw-call microseconds since the last call. */
void bk_take_timing(uint64_t *state_us, uint64_t *gl_us);
/* The menu transform: how the backend maps game coordinates to drawable
 * pixels, and how the platform must map a touch back to game coordinates.
 *
 *   screen_x = game_x * (*scale_x) + (*offset_x)
 *   screen_y = game_y * (*scale_y) + (*offset_y)
 *
 * Both spaces are y DOWN from the top-left; game space is 0..rt_w by
 * 0..rt_h (the render target, e.g. 640x480), screen space is drawable
 * pixels (0..fb_w by 0..fb_h). The scales are the menu rect's width /
 * rt_w and height / rt_h; they differ when the menu is stretched to
 * fill the display (aspect=fill/widescreen) instead of pillarboxed.
 * (*offset_x, *offset_y) is the menu rect's top-left corner in drawable
 * pixels. The inverse (touch to game) is game = (screen - offset) /
 * scale, clamped to the game rect. Before the first frame the transform
 * is the identity (scales 1, offsets 0). While a menu is up over gameplay
 * (FrameParams menu_fit) the menu rect is the fitted near-4:3 rect, and the
 * transform is that rect -- the SAME rect the backend draws the menu's 2D
 * art in, so drawing and hit-testing cannot drift apart. */
void render_backend_menu_transform(float *scale_x, float *scale_y, float *offset_x, float *offset_y);

#endif
