/* Cigarette-break scheduler: one idle stationary guard at a time takes
 * a cigarette break (clip 96, non-looping), picked at random every
 * 10-30 s, never while moving, alert (seeing Jones) interrupts into
 * the quick throw (clip 97) and back to the rifle, 60 s global
 * cooldown after each break. igi.cfg: cig_sched=1 (default) / 0 off.
 * Clip times come from shim/include/cig_timing.h (shared with the
 * prop in shim/src/cigprop.c); update that one header for clip v2.
 *
 * Seam evidence / why not the existing 0x454EE0 probe alone:
 *  - 0x454EE0 is labelled HumanPlayer/HumanSoldier* in the tree, but
 *    the invisibility work proved on device that no soldier node ever
 *    arrived through it (the census waited for a first soldier team
 *    until PR #28 added the assume-team-1 fallback). Treat it as
 *    player-only until a log proves otherwise; it is used here only
 *    for the player node / mission reset / scheduler clock.
 *  - Soldiers are therefore enumerated from the HumanSoldier update
 *    0x45CF90 and their brains from the HumanAI update 0x44F410
 *    (both in tools/recomp/tick_rate.py GATES, so both are real
 *    per-step update handlers; docs/tick_rate.md: HumanAI "calls the
 *    soldier body (method 106)"). Both are new GAME_HOOKS entries in
 *    tools/recomp/gen.py: adding them needs a regen, which CMake
 *    already re-runs at configure time when tools/recomp python files change
 *    (full rebuild; no generated C is checked in).
 *  - Forcing writes clip id 96.0f to the PlayAnimation input slot 23
 *    at Human+524 (inferred: slot 20 at Human+512, frame base +432;
 *    old-port RE, NOT device-proven) on every soldier tick AND every
 *    player tick, plus sub_48EF70(ai, 3, 96.0f) when the soldier's
 *    HumanAI child is linked, so at least one write lands after the
 *    AI posts its input frame and before the body machine reads it.
 *    The cigsched: census/start/force-unproven log lines are the
 *    proof: census soldiers=0 means the soldier hook never fired;
 *    start without "state 35" within 2 s logs force-unproven and
 *    aborts that pick instead of freezing a guard for a whole clip.
 *  - Alert proxy: the HumanAI combat record at ai+15016 (non-null =
 *    registered target; old-port RE) checked on the AI tick, plus
 *    body-state leaving 35, damage increase, and movement, checked
 *    on the soldier tick. Whichever fires first throws the cigarette.
 *  - No reliable level/mission id exists in the repo, so there is no
 *    Mission-1 gate: the scheduler runs in any mission where guards
 *    use skeleton 001 clips 96/97 (state in the log line). If a later
 *    mission's guards lack those clips the force-unproven abort
 *    bounds the damage to one 2 s attempt per pick.
 *
 * Eligibility (all must hold): alive, undamaged, body state 0 (stand)
 * continuously for >= 3 s, position drift < 5 cm over that window,
 * forward input slot ~0, no retail animation already in slot 23.
 * One smoker at a time. After a break ends (natural, alert, cancel)
 * the 60 s cooldown runs, then the next 10-30 s pick window starts.
 */
#include "igi_cigarette.h"

#include "recomp.h"
#include "runtime.h"
#include "vita_settings.h"
#include "cigprop.h"
#include "cig_timing.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

/* Hook addresses (tools/recomp/gen.py GAME_HOOKS). */
#define HOOK_PLAYER_UPDATE  0x00454EE0u
#define HOOK_SOLDIER_UPDATE 0x0045CF90u
#define HOOK_AI_UPDATE      0x0044F410u
#define HOOK_BODY_UPDATE    0x0045D080u  /* Human body: machine, then turn/move */
#define HOOK_SIGNAL_HANDLER 0x0045CCF0u  /* soldier signal handler: packs frame */
#define FN_AI_CHANNEL_WRITE 0x0048EF70u  /* sub_48EF70(ai, channel, value) */
#define AI_CHANNEL_PLAY_ANIM 3u

/* Human layout (igi_cheats.c / old-port RE; see header comment). */
#define HUMAN_CHILDREN   0x08u   /* first child node, next at child+0 */
#define HUMAN_TYPE       0x1Cu   /* u16 task-type id */
#define HUMAN_POS        0x20u   /* double[3], engine units */
#define HUMAN_TEAM       252u    /* eTeam int */
#define HUMAN_FORWARD    448u    /* input slot 4 float (inferred) */
#define HUMAN_SLOT23     524u    /* input slot 23 float (inferred) */
#define HUMAN_DAMAGE     0x254u  /* float, accumulated */
#define HUMAN_MAX_HEALTH 0x258u  /* float */
#define HUMAN_DEAD_FLAG  0x2F4u  /* bit 0x20000 */
#define HUMAN_STATE      764u    /* body state int: 0 stand, 35 play anim */
#define HUMAN_DEAD_BYTE  0xCF5u
#define HUMAN_SIZE       0xD20u
#define STATE_STAND      0
#define STATE_PLAY_ANIM  35

#define AI_COMBAT_RECORD 15016u  /* ptr, non-null = registered target */
#define AI_SIZE          16100u

#define TASK_TYPES      0x00AF5EE0u
#define TASK_TYPE_COUNT 0x180u
#define UNITS_PER_METRE 4096.0

/* Scheduler tuning (Ray's rules; seconds of game time). */
#define PICK_MIN_S        10.0
#define PICK_MAX_S        30.0
#define COOLDOWN_S        60.0
#define RETRY_S           2.0    /* no eligible guard: re-check soon */
#define STILL_DWELL_S     3.0    /* state 0 + stationary before eligible */
#define STILL_DRIFT_M     0.05
#define MOVE_CANCEL_M     0.35   /* drift from break start = moving */
#define FORCE_PROVE_S     2.0    /* state must reach 35 within this */
#define CANCEL_WRITE_S    0.25   /* -1 written this long on cancel */
#define MAX_SOLDIERS      64
#define MAX_AI            64

typedef struct Soldier {
    uint32_t node, ai;
    uint32_t type;
    int32_t team, state;
    double pos[3];          /* metres */
    double still_since;     /* game time state-0/stationary began, -1 no */
    double still_pos[3];
    double last_seen;
    double exclude_until;   /* per-soldier retry exclusion */
    int children_logged;
} Soldier;

typedef struct AiNode {
    uint32_t node;
    double last_seen;
    int combat;             /* combat record non-null at last AI tick */
} AiNode;

enum SchedState { SCH_IDLE, SCH_ACTIVE, SCH_ALERT, SCH_CANCEL, SCH_COOLDOWN };

static Soldier soldiers[MAX_SOLDIERS];
static AiNode ais[MAX_AI];
static enum SchedState sched;
static uint32_t player_node;
static uint32_t active_node, active_ai;
static double game_time;            /* accumulated player-tick time */
static double last_wall;
static double next_pick_at, phase_until, break_started, phase_started;
static double active_start_pos[3];
static float active_damage0;
static int active_state35_seen;
static int active_body_writes;
static int alert_pending;           /* set on AI tick, acted on soldier tick */
static const char *alert_reason;
static unsigned rng_state = 0x2545F491u;
static unsigned cen_player, cen_soldier, cen_ai;
static double cen_last_log;
static int sched_was_on;

static double now_wall(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

static float frand(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return (float)(rng_state & 0xFFFFFFu) / 16777216.0f;
}

static int guest_ok(uint32_t a, uint32_t n)
{
    return a >= 0x10000u && a + n >= a && a + n < g_guest_mem_size;
}

static uint32_t task_type(const char *name)
{
    for (uint32_t t = 0; t < TASK_TYPE_COUNT; t++) {
        uint32_t e = TASK_TYPES + t * 0x30u, n = RD32(e);
        if (RD8(e + 0x25u) && n >= GUEST_IMAGE_BASE && n < g_guest_mem_size &&
            strncmp((const char *)g_mem + n, name, 64) == 0)
            return t;
    }
    return 0xFFFFu;
}

static const char *type_name(uint32_t type)
{
    uint32_t e, n;
    if (type >= TASK_TYPE_COUNT)
        return "?";
    e = TASK_TYPES + type * 0x30u;
    n = RD32(e);
    if (!RD8(e + 0x25u) || n < GUEST_IMAGE_BASE || n >= g_guest_mem_size)
        return "?";
    return (const char *)g_mem + n;
}

static uint32_t soldier_type(void)
{
    static uint32_t t = 0xFFFFu;
    if (t == 0xFFFFu)
        t = task_type("HumanSoldier");
    return t;
}

static uint32_t ai_type(void)
{
    static uint32_t t = 0xFFFFu;
    if (t == 0xFFFFu)
        t = task_type("HumanAI");
    return t;
}

static int sched_enabled(void)
{
    return vita_setting_get(VS_CIG_SCHED) != 0;
}

static Soldier *soldier_for(uint32_t node, int create)
{
    Soldier *free_slot = NULL, *oldest = NULL;
    for (int i = 0; i < MAX_SOLDIERS; i++) {
        if (soldiers[i].node == node)
            return &soldiers[i];
        if (!soldiers[i].node && !free_slot)
            free_slot = &soldiers[i];
        if (!oldest || soldiers[i].last_seen < oldest->last_seen)
            oldest = &soldiers[i];
    }
    if (!create)
        return NULL;
    Soldier *s = free_slot ? free_slot : oldest;
    memset(s, 0, sizeof(*s));
    s->node = node;
    s->still_since = -1.0;
    return s;
}

static AiNode *ai_for(uint32_t node, int create)
{
    AiNode *free_slot = NULL, *oldest = NULL;
    for (int i = 0; i < MAX_AI; i++) {
        if (ais[i].node == node)
            return &ais[i];
        if (!ais[i].node && !free_slot)
            free_slot = &ais[i];
        if (!oldest || ais[i].last_seen < oldest->last_seen)
            oldest = &ais[i];
    }
    if (!create)
        return NULL;
    AiNode *a = free_slot ? free_slot : oldest;
    memset(a, 0, sizeof(*a));
    a->node = node;
    return a;
}

static int soldier_alive(uint32_t node)
{
    if (RD8(node + HUMAN_DEAD_BYTE) != 0u)
        return 0;
    if (RD32(node + HUMAN_DEAD_FLAG) & 0x20000u)
        return 0;
    float max = (float)RDF32(node + HUMAN_MAX_HEALTH);
    float dmg = (float)RDF32(node + HUMAN_DAMAGE);
    if (max > 0.0f && dmg >= max)
        return 0;
    return 1;
}

static double dist_m(const double a[3], const double b[3])
{
    double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/* Link the soldier's HumanAI child (children at Human+8, next at +0).
 * Logged once per soldier: the children type list is the evidence for
 * whether the AI node is reachable this way at all. */
static void link_ai(Soldier *s)
{
    uint32_t want = ai_type();
    char list[160];
    int off = 0, n = 0;
    list[0] = '\0';
    for (uint32_t child = RD32(s->node + HUMAN_CHILDREN);
         child && n < 64 && guest_ok(child, 0x20u);
         child = RD32(child), n++) {
        uint32_t type = RD16(child + HUMAN_TYPE);
        if (!s->children_logged && off < 120)
            off += snprintf(list + off, sizeof(list) - (size_t)off,
                            "%s%u:%s", n ? "," : "", type, type_name(type));
        if (want != 0xFFFFu && type == want)
            s->ai = child;
    }
    if (!s->children_logged) {
        s->children_logged = 1;
        rt_log("cigsched: soldier node=%08x type=%u:%s team=%d children=[%s] ai=%08x",
               s->node, s->type, type_name(s->type), s->team, list, s->ai);
    }
}

static int eligible(const Soldier *s)
{
    if (!s->node || game_time - s->last_seen > 1.0)
        return 0;
    if (game_time < s->exclude_until)
        return 0;
    if (soldier_type() != 0xFFFFu && s->type != soldier_type())
        return 0;
    if (s->state != STATE_STAND || s->still_since < 0.0 ||
        game_time - s->still_since < STILL_DWELL_S)
        return 0;
    if (!soldier_alive(s->node))
        return 0;
    if ((float)RDF32(s->node + HUMAN_DAMAGE) > 0.001f)
        return 0;   /* wounded guards do not take breaks */
    float fwd = (float)RDF32(s->node + HUMAN_FORWARD);
    if (fabsf(fwd) > 0.01f)
        return 0;   /* AI wants to move */
    float slot = (float)RDF32(s->node + HUMAN_SLOT23);
    if (slot > 0.5f)
        return 0;   /* retail animation already playing */
    AiNode *a = s->ai ? ai_for(s->ai, 0) : NULL;
    if (a && a->combat)
        return 0;   /* already alert */
    return 1;
}

static void write_clip(Ctx *c, uint32_t sp, uint32_t node, uint32_t ai,
                       float clip)
{
    if (guest_ok(node, HUMAN_SIZE))
        WRF32(node + HUMAN_SLOT23, (double)clip);
    if (ai && guest_ok(ai, AI_SIZE)) {
        /* sub_48EF70(ai, channel, value): value travels as float bits. */
        uint32_t bits;
        memcpy(&bits, &clip, 4);
        const uint32_t args[3] = { ai, AI_CHANNEL_PLAY_ANIM, bits };
        uint32_t saved = c->r[4];
        c->r[4] = sp - 64u;
        guest_call(c, FN_AI_CHANNEL_WRITE, 3, args);
        c->r[4] = saved;
    }
}

static void enter_cooldown(const char *why)
{
    sched = SCH_COOLDOWN;
    phase_until = game_time + COOLDOWN_S;
    rt_log("cigsched: cooldown %.0fs (%s) node=%08x", COOLDOWN_S, why,
           active_node);
    active_node = 0;
    active_ai = 0;
    alert_pending = 0;
}

static void start_break(Ctx *c, uint32_t sp, Soldier *s)
{
    active_node = s->node;
    active_ai = s->ai;
    break_started = game_time;
    active_state35_seen = 0;
    active_body_writes = 0;
    alert_pending = 0;
    active_damage0 = (float)RDF32(s->node + HUMAN_DAMAGE);
    memcpy(active_start_pos, s->pos, sizeof(active_start_pos));
    sched = SCH_ACTIVE;
    write_clip(c, sp, active_node, active_ai, CIG_CLIP_ID);
    cigprop_scheduler_start(active_node);
    rt_log("cigsched: start node=%08x ai=%08x type=%u:%s team=%d "
           "state=%d slot23=%.1f clip=%.0f len=%.1fs",
           active_node, active_ai, s->type, type_name(s->type), s->team,
           s->state, (double)RDF32(s->node + HUMAN_SLOT23),
           (double)CIG_CLIP_ID, (double)CIG_CLIP_SECONDS);
}

static void interrupt_break(const char *why)
{
    sched = SCH_ALERT;
    phase_started = game_time;
    phase_until = game_time + (double)CIG_ALERT_CLIP_SECONDS;
    cigprop_scheduler_alert(active_node);
    rt_log("cigsched: interrupt node=%08x reason=%s after=%.1fs "
           "throw clip=%.0f", active_node, why,
           game_time - break_started, (double)CIG_ALERT_CLIP_ID);
}

static void cancel_break(const char *why)
{
    sched = SCH_CANCEL;
    phase_until = game_time + CANCEL_WRITE_S;
    cigprop_scheduler_alert(active_node);   /* prop throws away too */
    rt_log("cigsched: cancel node=%08x reason=%s after=%.1fs",
           active_node, why, game_time - break_started);
}

/* Pick / phase transitions, run on the player tick (the scheduler
 * clock). Force writes also happen here so a write lands even if the
 * soldier tick runs before the AI frame post. */
static void sched_tick(Ctx *c, uint32_t sp)
{
    if (!sched_enabled()) {
        if (sched_was_on && (sched == SCH_ACTIVE || sched == SCH_ALERT)) {
            write_clip(c, sp, active_node, active_ai, -1.0f);
            cigprop_scheduler_alert(active_node);
            rt_log("cigsched: cancel node=%08x reason=cig_sched off",
                   active_node);
        }
        sched = SCH_IDLE;
        active_node = 0;
        active_ai = 0;
        sched_was_on = 0;
        return;
    }
    if (!sched_was_on) {
        sched_was_on = 1;
        sched = SCH_IDLE;
        next_pick_at = game_time + PICK_MIN_S +
                       frand() * (float)(PICK_MAX_S - PICK_MIN_S);
        rt_log("cigsched: on (cig_sched=1) first pick in %.1fs "
               "soldiers=%u ai=%u", next_pick_at - game_time,
               cen_soldier, cen_ai);
    }

    switch (sched) {
    case SCH_IDLE:
        if (game_time >= next_pick_at) {
            Soldier *cand[MAX_SOLDIERS];
            int n = 0;
            for (int i = 0; i < MAX_SOLDIERS; i++)
                if (eligible(&soldiers[i]))
                    cand[n++] = &soldiers[i];
            if (n == 0) {
                next_pick_at = game_time + RETRY_S;
                rt_log("cigsched: pick retry eligible=0 soldiers=%u "
                       "ai=%u next=%.0fs", cen_soldier, cen_ai, RETRY_S);
            } else {
                Soldier *s = cand[(unsigned)(frand() * (float)n) % (unsigned)n];
                rt_log("cigsched: pick node=%08x eligible=%d", s->node, n);
                start_break(c, sp, s);
            }
        }
        break;
    case SCH_ACTIVE:
        write_clip(c, sp, active_node, active_ai, CIG_CLIP_ID);
        if (alert_pending)
            interrupt_break(alert_reason ? alert_reason : "alert");
        else if (game_time - break_started >= (double)CIG_CLIP_SECONDS) {
            rt_log("cigsched: end node=%08x natural len=%.1fs",
                   active_node, (double)CIG_CLIP_SECONDS);
            enter_cooldown("break finished");
        } else if (!active_state35_seen &&
                   game_time - break_started >= FORCE_PROVE_S) {
            Soldier *s = soldier_for(active_node, 0);
            rt_log("cigsched: force-unproven node=%08x state=%d "
                   "slot23=%.1f after=%.1fs (slot23 offset/timing or "
                   "clip missing; aborting pick)",
                   active_node, s ? s->state : -1,
                   guest_ok(active_node, HUMAN_SIZE)
                       ? (double)RDF32(active_node + HUMAN_SLOT23) : -1.0,
                   game_time - break_started);
            if (s)
                s->exclude_until = game_time + COOLDOWN_S;
            cigprop_scheduler_alert(active_node);
            /* v3: abort takes the same 60 s cooldown. v2 re-armed a
             * 10-30 s pick here, so Ray's log showed a fresh attach
             * every ~15-18 s, each dying at the 2 s prove window. */
            enter_cooldown("force-unproven abort");
        }
        break;
    case SCH_ALERT:
        write_clip(c, sp, active_node, active_ai, CIG_ALERT_CLIP_ID);
        if (game_time >= phase_until)
            enter_cooldown("alert throw done");
        break;
    case SCH_CANCEL:
        write_clip(c, sp, active_node, active_ai, -1.0f);
        if (game_time >= phase_until)
            enter_cooldown("cancelled");
        break;
    case SCH_COOLDOWN:
        if (game_time >= phase_until) {
            sched = SCH_IDLE;
            next_pick_at = game_time + PICK_MIN_S +
                           frand() * (float)(PICK_MAX_S - PICK_MIN_S);
            rt_log("cigsched: cooldown done next pick in %.1fs",
                   next_pick_at - game_time);
        }
        break;
    }

    if (game_time - cen_last_log >= 10.0) {
        cen_last_log = game_time;
        int n_elig = 0, n_soldiers = 0, n_ai = 0;
        for (int i = 0; i < MAX_SOLDIERS; i++) {
            n_soldiers += soldiers[i].node != 0 &&
                          game_time - soldiers[i].last_seen < 2.0;
            n_elig += eligible(&soldiers[i]);
        }
        for (int i = 0; i < MAX_AI; i++)
            n_ai += ais[i].node != 0 && game_time - ais[i].last_seen < 2.0;
        rt_log("cigsched: census player_ticks=%u soldier_nodes=%d "
               "ai_nodes=%d eligible=%d state=%d next_in=%.1fs",
               cen_player, n_soldiers, n_ai, n_elig, (int)sched,
               sched == SCH_IDLE ? next_pick_at - game_time : 0.0);
    }
}

static void reset_mission(uint32_t node)
{
    memset(soldiers, 0, sizeof(soldiers));
    memset(ais, 0, sizeof(ais));
    player_node = node;
    active_node = 0;
    active_ai = 0;
    alert_pending = 0;
    sched = SCH_IDLE;
    sched_was_on = 0;   /* sched_tick re-arms + logs */
    cen_player = cen_soldier = cen_ai = 0;
    cen_last_log = game_time;
    rng_state ^= (unsigned)(now_wall() * 1e6) ^ node;
    rt_log("cigsched: mission reset player=%08x cig_sched=%d",
           node, sched_enabled());
}

void igi_cigarette_probe(Ctx *c, uint32_t func, uint32_t sp)
{
    uint32_t node = RD32(sp + 4u);

    if (func == HOOK_BODY_UPDATE || func == HOOK_SIGNAL_HANDLER) {
        /* v3 forcing seam. Why v2 died at ~2 s every time: 0x45CF90
         * is per-step event flags + child loop (docs/tick_rate.md),
         * and the HumanAI child (0x44F410) zeroes its 160-byte input
         * frame at the top of every tick, then posts it to the Human
         * (Human+432; slot 20 at +512, slot 23 at +524) before the
         * body runs (old-port Igi1HumanAi.cs:75, Life.cs:335). Every
         * v2 write -- soldier entry, player tick, sub_48EF70 into the
         * AI frame -- landed before that zero/post and was wiped, so
         * state never reached 35 and FORCE_PROVE_S aborted at 2 s
         * (before the prop even appears at 3.05 s: draws=0).
         * 0x45D080 is the Human's own update AFTER the AI child: body
         * machine 0x4EC1E0, then turn/move. Writing slot 23 at its
         * entry is after the post, before the machine reads it. The
         * argument identity is not assumed: the active guard's slot
         * is written on every body call, which includes his own;
         * extra writes are the same value the AI post would wipe.
         * 0x45CCF0 (soldier signal handler) is hooked too: it packs
         * the frame into the machine flag word (slot 23 nonzero ->
         * 0x200000, request stored at Human+3340; stand per-tick
         * 0x457A00 takes state 35 on that bit below kneel/lie/fire-
         * pose/grenade/reload). Writing at its entry is the last
         * possible moment. Retail patrol PlayAnimation (0x48DEC0)
         * works because it holds channel 3 in the AI frame DURING
         * the AI tick, so the post carries it to this packer -- the
         * same slot, opposite side of the wipe. Ray 2026-12-12:
         * slot23 read 96.0 in the abort line only because sched_tick
         * re-writes it immediately before logging; state stayed 0.
         * State +764 and frame +432 are directly cited in old-port
         * RE (HumanBodyMachine/HumanBodyInput), and census eligible
         * counts varied, so neither offset is the suspect. */
        if (!sched_enabled() || !active_node ||
            !guest_ok(active_node, HUMAN_SIZE))
            return;
        /* State 35 ignores a new request id (entry already consumed
         * it); -1 is the cancel that ends it, so alert writes -1
         * for 0.1 s first, then 97 from stand. */
        float clip = sched == SCH_ACTIVE ? CIG_CLIP_ID :
                     sched == SCH_ALERT ? (game_time - phase_started < 0.1
                                               ? -1.0f : CIG_ALERT_CLIP_ID) :
                     sched == SCH_CANCEL ? -1.0f : 0.0f;
        if (clip == 0.0f)
            return;
        if (active_body_writes < 6) {
            rt_log("cigsched: body-write fn=%08x node=%08x clip=%.0f "
                   "slot23_before=%.1f state=%d req3340=%.1f arg=%08x n=%d",
                   func,
                   active_node, (double)clip,
                   (double)RDF32(active_node + HUMAN_SLOT23),
                   (int32_t)RD32(active_node + HUMAN_STATE),
                   (double)RDF32(active_node + 3340u), node,
                   active_body_writes);
        }
        active_body_writes++;
        WRF32(active_node + HUMAN_SLOT23, (double)clip);
        return;
    }

    if (func == HOOK_PLAYER_UPDATE) {
        if (!guest_ok(node, HUMAN_SIZE))
            return;
        double wall = now_wall();
        if (last_wall > 0.0) {
            double dt = wall - last_wall;
            if (dt > 0.0 && dt < 0.25)
                game_time += dt;   /* menus/pauses do not advance timers */
        }
        last_wall = wall;
        cen_player++;
        if (node != player_node)
            reset_mission(node);
        sched_tick(c, sp);
        return;
    }

    if (func == HOOK_AI_UPDATE) {
        if (!guest_ok(node, AI_SIZE))
            return;
        AiNode *a = ai_for(node, 1);
        if (!a)
            return;
        if (game_time - a->last_seen > 2.0)
            cen_ai++;
        a->last_seen = game_time;
        int combat = RD32(node + AI_COMBAT_RECORD) != 0u;
        if (combat && !a->combat && sched == SCH_ACTIVE &&
            node == active_ai) {
            alert_pending = 1;
            alert_reason = "saw Jones (combat record)";
        }
        a->combat = combat;
        return;
    }

    if (func != HOOK_SOLDIER_UPDATE || !guest_ok(node, HUMAN_SIZE))
        return;
    Soldier *s = soldier_for(node, 1);
    if (!s)
        return;
    if (game_time - s->last_seen > 2.0)
        cen_soldier++;
    s->last_seen = game_time;
    s->type = RD16(node + HUMAN_TYPE);
    s->team = (int32_t)RD32(node + HUMAN_TEAM);
    s->state = (int32_t)RD32(node + HUMAN_STATE);
    for (int i = 0; i < 3; i++)
        s->pos[i] = RDF64(node + HUMAN_POS + 8u * (uint32_t)i) /
                    UNITS_PER_METRE;
    if (!s->ai)
        link_ai(s);

    /* Stationary/idle dwell tracking. */
    if (s->state == STATE_STAND && soldier_alive(node)) {
        if (s->still_since < 0.0 ||
            dist_m(s->pos, s->still_pos) > STILL_DRIFT_M) {
            s->still_since = game_time;
            memcpy(s->still_pos, s->pos, sizeof(s->pos));
        }
    } else {
        s->still_since = -1.0;
    }

    if (node != active_node || !sched_enabled())
        return;

    /* The smoker: force the clip and watch for interrupt/cancel. */
    if (sched == SCH_ACTIVE) {
        write_clip(c, sp, node, active_ai, CIG_CLIP_ID);
        if (s->state == STATE_PLAY_ANIM && !active_state35_seen) {
            active_state35_seen = 1;
            rt_log("cigsched: start confirmed node=%08x state=35 "
                   "after=%.2fs", node, game_time - break_started);
        }
        if (!soldier_alive(node)) {
            cancel_break("death");
        } else if ((float)RDF32(node + HUMAN_DAMAGE) >
                   active_damage0 + 0.001f) {
            interrupt_break("damaged");
        } else if (alert_pending) {
            interrupt_break(alert_reason ? alert_reason : "alert");
        } else if (dist_m(s->pos, active_start_pos) > MOVE_CANCEL_M) {
            cancel_break("moved");
        } else if (active_state35_seen && s->state != STATE_PLAY_ANIM &&
                   game_time - break_started <
                       (double)CIG_CLIP_SECONDS - 1.0) {
            /* Body left play-animation early: combat/movement owns it. */
            interrupt_break("state left 35");
        }
    } else if (sched == SCH_ALERT) {
        write_clip(c, sp, node, active_ai, CIG_ALERT_CLIP_ID);
    } else if (sched == SCH_CANCEL) {
        write_clip(c, sp, node, active_ai, -1.0f);
    }
}
