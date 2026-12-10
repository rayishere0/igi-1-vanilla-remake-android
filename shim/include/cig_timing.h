/* Cigarette-break clip timing: THE one place to update when clips
 * 96/97 are re-authored. shim/src/cigprop.c (prop/ember/smoke/throw)
 * and runtime/src/igi_cigarette.c (scheduler force/interrupt/cooldown)
 * both read these constants; nothing else hard-codes a clip time.
 *
 * Values are clip 96/97 v2 (Ray's four-step flow: rifle transfer to
 * the left hand pointing down, retrieve/light, nine slow drags,
 * throw, rifle gently back, settle to exact retail stand).
 * Source: igi-anim-bridge/cigarette-v2/cig_timing_constants.json
 * (authoring seconds at 4800 units/s, as v1; if the true rate
 * differs, every duration scales together).
 *   clip 96: 53.40 s non-looping; transfer 0-2.50, retrieve/light
 *     2.50-5.20 (prop attach 3.05, light hold 4.15-4.65), drags
 *     6.00-47.85, throw flick 48.35 / prop release 48.58, rifle
 *     back 49.55-52.05, settle to stand 53.40.
 *   clip 97: 1.20 s alert throw; prop gone 0.16, rifle ready 0.62,
 *     exact stand 1.08-1.20.
 * Ember brightens in CIG_EMBER (light hold + drag holds); smoke
 * exhales in CIG_EXHALE (light exhale + drag exhales, each starting
 * 0.15 s after its hold ends, 1.0 s long). All times are seconds
 * from clip start. */
#ifndef IGI_CIG_TIMING_H
#define IGI_CIG_TIMING_H

#define CIG_CLIP_ID            96.0f
#define CIG_ALERT_CLIP_ID      97.0f
#define CIG_CLIP_SECONDS       53.40f
#define CIG_RIFLE_TRANSFER_END_T 2.50f
#define CIG_RETRIEVE_START_T   2.50f
#define CIG_PROP_APPEAR_T      3.05f  /* grasp at chest pocket */
#define CIG_LIGHT_HOLD_START_T 4.15f
#define CIG_LIGHT_HOLD_END_T   4.65f
#define CIG_RETRIEVE_END_T     5.20f
#define CIG_THROW_FLICK_T      48.35f
#define CIG_THROW_T            48.58f  /* prop release */
#define CIG_RIFLE_BACK_T       49.55f
#define CIG_RIFLE_BACK_END_T   52.05f
#define CIG_ALERT_CLIP_SECONDS 1.20f
#define CIG_ALERT_PROP_GONE_T  0.16f
#define CIG_ALERT_READY_T      0.62f
#define CIG_ALERT_STAND_T      1.08f

#define CIG_DRAG_COUNT 9
/* {raise_start, hold_start, hold_end, lower_end} seconds, clip 96. */
static const float CIG_DRAG[CIG_DRAG_COUNT][4] = {
    {6.00f, 7.35f, 8.60f, 9.75f},
    {10.75f, 12.00f, 13.10f, 14.15f},
    {15.05f, 16.50f, 17.85f, 19.05f},
    {20.30f, 21.50f, 22.50f, 23.50f},
    {24.35f, 25.75f, 27.05f, 28.20f},
    {29.30f, 30.55f, 31.60f, 32.65f},
    {33.55f, 35.05f, 36.45f, 37.70f},
    {39.05f, 40.25f, 41.25f, 42.25f},
    {43.10f, 44.45f, 45.95f, 47.15f}};

/* Ember-bright windows: light hold, then the nine drag holds. */
#define CIG_EMBER_COUNT 10
static const float CIG_EMBER[CIG_EMBER_COUNT][2] = {
    {4.15f, 4.65f},
    {7.35f, 8.60f},
    {12.00f, 13.10f},
    {16.50f, 17.85f},
    {21.50f, 22.50f},
    {25.75f, 27.05f},
    {30.55f, 31.60f},
    {35.05f, 36.45f},
    {40.25f, 41.25f},
    {44.45f, 45.95f}};

/* Smoke exhale windows: light exhale, then the nine drag exhales. */
#define CIG_EXHALE_COUNT 10
static const float CIG_EXHALE[CIG_EXHALE_COUNT][2] = {
    {4.70f, 5.70f},
    {8.75f, 9.75f},
    {13.25f, 14.25f},
    {18.00f, 19.00f},
    {22.65f, 23.65f},
    {27.20f, 28.20f},
    {31.75f, 32.75f},
    {36.60f, 37.60f},
    {41.40f, 42.40f},
    {46.10f, 47.10f}};

#endif
