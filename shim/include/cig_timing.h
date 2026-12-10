/* Cigarette-break clip timing: THE one place to update when clip 96 is
 * re-authored. shim/src/cigprop.c (prop/ember/smoke/throw) and
 * runtime/src/igi_cigarette.c (scheduler force/interrupt/cooldown) both
 * read these constants; nothing else hard-codes a clip-96/97 time.
 *
 * Values below are clip 96 v1 (36.8 s, nine drags, FK-verified against
 * igi-anim-bridge/make_cigarette_guard001.py). Clip 96 v2 (~45-55 s:
 * rifle transfer, retrieve, 9 slow drags, throw, rifle back) replaces
 * every value here in one edit:
 *   CIG_CLIP_SECONDS        total clip length (non-looping)
 *   CIG_RIFLE_TRANSFER_END_T rifle handed off / lowered, retrieve begins
 *   CIG_PROP_APPEAR_T       cigarette first visible (retrieve phase)
 *   CIG_DRAG[i]             {raise_start, hold_start, hold_end, lower_end}
 *   CIG_THROW_T             cigarette leaves the hand (discard beat)
 *   CIG_RIFLE_BACK_T        rifle back in both hands / focus pose
 *   CIG_ALERT_CLIP_SECONDS  clip 97 (alert throw) length
 * All times are seconds from clip start. */
#ifndef IGI_CIG_TIMING_H
#define IGI_CIG_TIMING_H

#define CIG_CLIP_ID            96.0f
#define CIG_ALERT_CLIP_ID      97.0f
#define CIG_CLIP_SECONDS       36.80f
#define CIG_RIFLE_TRANSFER_END_T 0.00f  /* v1: no transfer phase */
#define CIG_PROP_APPEAR_T      0.00f    /* v1: in hand from clip start */
#define CIG_THROW_T            33.44f   /* discard midpoint (gone 33.63) */
#define CIG_RIFLE_BACK_T       33.63f
#define CIG_ALERT_CLIP_SECONDS 0.80f

#define CIG_DRAG_COUNT 9
/* {raise_start, hold_start, hold_end, lower_end} seconds, clip 96. */
static const float CIG_DRAG[CIG_DRAG_COUNT][4] = {
    {1.00f,2.10f,2.95f,3.80f},{4.50f,5.50f,6.25f,7.05f},
    {7.65f,8.85f,9.85f,10.75f},{11.80f,12.75f,13.45f,14.20f},
    {14.75f,15.90f,16.85f,17.75f},{18.55f,19.55f,20.35f,21.15f},
    {21.80f,23.05f,24.10f,25.05f},{26.15f,27.10f,27.85f,28.60f},
    {29.20f,30.30f,31.40f,32.30f}};

#endif
