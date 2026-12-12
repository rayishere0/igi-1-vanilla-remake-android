/* Cigarette-break scheduler: randomised per-soldier breaks (clip 96,
 * non-looping) for snipers and green-uniform soldiers only, never
 * red-hat soldiers (Ray 2026-12-12: random times/events, some may
 * never smoke, some might). Alert (seeing Jones) interrupts into the
 * quick throw (clip 97) and back to the rifle. igi.cfg: cig_sched=1
 * (default) / 0 off. Clip times come from shim/include/cig_timing.h
 * (shared with the prop in shim/src/cigprop.c).
 *
 * Class evidence (staged objects.qvm + textures census): snipers are
 * models 001_01_1 / 001_02_1, exactly AITYPE_SNIPER=2 with Dragunovs;
 * green uniform is 003_01_1, plus 003_02_1 (same green torso/head,
 * snow variant -- included); red hat 019_01_1 and red cap 022_01_1
 * are excluded. All of them use skeleton 1, so clips 96/97 in
 * 001.iff reach them all. Hard gates: team 1 and skeleton 1
 * (node+3320, stand clip +3324; AI type HumanAI+15672, old-port RE).
 * The model-name link from a soldier node is NOT proven: the skin
 * seam proves a name at descriptor+0x14, scene models hang off
 * node+0x6C with entry0 = RD32(models), so entry0+0x14,
 * RD32(entry0+0xC)+0x14 and models+0x14 are candidates, and the
 * Model String16 may instead sit inline in the node. Classification
 * therefore reads all three candidates plus a bounded node scan for
 * an exact ddd_dd_d name, logs every source once per soldier, and
 * fails closed: conflicting names (different ddd_dd), or an explicit
 * non-sniper model on an AI-type-2 soldier, classify unknown and
 * never smoke. Snipers still classify from AI type alone when no
 * model name is found; green needs a 003_01 / 003_02 name, so if no
 * name route works the classify log lines settle which source to
 * trust and only snipers smoke meanwhile.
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
 *    proof: census soldier_nodes=0 means the soldier hook never fired;
 *    start without "state 35" within 2 s logs force-unproven and
 *    aborts that pick instead of freezing a guard for a whole clip.
 *  - Alert proxy: the HumanAI combat record at ai+15016 (non-null =
 *    registered target; old-port RE) checked on the AI tick, plus
 *    body-state leaving 35, damage increase, and movement, checked
 *    on the soldier tick. Whichever fires first throws the cigarette.
 *  - No reliable level/mission id exists in the repo, so there is no
 *    Mission-1 gate: the scheduler runs in any mission, gated by
 *    class/team/skeleton instead. If a guard lacks clips 96/97 the
 *    force-unproven abort bounds the damage to one 2 s attempt, a
 *    300 s defer, then disablement for the run.
 *
 * Eligibility (all must hold): classified smoker, team 1, skeleton
 * 1, alive, undamaged, body state 0 (stand) continuously for >= 3 s,
 * position drift < 5 cm over that window, forward input slot ~0, no
 * retail animation already in slot 23, no combat record.
 * Per-soldier schedule (private RNG seeded run_seed+node, so a run
 * is stable and runs differ): a sniper is a smoker with 60% chance,
 * green 50%, everyone else never; first break 20-240 s after
 * classification; due but ineligible defers 15-60 s; at most 2
 * simultaneous breaks and >= 8 s between starts; next break
 * 150-390 s after a natural end, 180-420 s after an alert/cancel
 * (so the old 60 s cooldown is inherent); a force-unproven attempt
 * defers that soldier 300 s and a second one disables him for the
 * run. Toggling cig_sched off cancels live breaks; turning it back
 * on spreads overdue smokers over 15-90 s.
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
#define HUMAN_MODELS     0x6Cu   /* scene models array (native_mesh.c) */
#define HUMAN_TEAM       252u    /* eTeam int */
#define HUMAN_FORWARD    448u    /* input slot 4 float (inferred) */
#define HUMAN_SLOT23     524u    /* input slot 23 float (inferred) */
#define HUMAN_DAMAGE     0x254u  /* float, accumulated */
#define HUMAN_MAX_HEALTH 0x258u  /* float */
#define HUMAN_DEAD_FLAG  0x2F4u  /* bit 0x20000 */
#define HUMAN_STATE      764u    /* body state int: 0 stand, 35 play anim */
#define HUMAN_SKELETON   3320u   /* skeleton id int (1 = clips 96/97) */
#define HUMAN_STAND      3324u   /* stand clip id int */
#define HUMAN_DEAD_BYTE  0xCF5u
#define HUMAN_SIZE       0xD20u
#define STATE_STAND      0
#define STATE_PLAY_ANIM  35

#define AI_COMBAT_RECORD 15016u  /* ptr, non-null = registered target */
#define AI_TYPE          15672u  /* eAIType int (old-port RE) */
#define AITYPE_SNIPER    2
#define AI_SIZE          16100u

#define TASK_TYPES      0x00AF5EE0u
#define TASK_TYPE_COUNT 0x180u
#define UNITS_PER_METRE 4096.0

/* Scheduler tuning (Ray's rules; seconds of game time). */
#define SNIPER_SMOKER_P   0.60f
#define GREEN_SMOKER_P    0.50f
#define FIRST_MIN_S       20.0
#define FIRST_MAX_S       240.0
#define DEFER_MIN_S       15.0    /* due but ineligible */
#define DEFER_MAX_S       60.0
#define NATURAL_MIN_S     150.0   /* after a finished break */
#define NATURAL_MAX_S     390.0
#define INTERRUPT_MIN_S   180.0   /* after an alert throw / cancel */
#define INTERRUPT_MAX_S   420.0
#define OVERDUE_MIN_S     15.0    /* toggle-on spread of overdue smokers */
#define OVERDUE_MAX_S     90.0
#define FORCE_DEFER_S     300.0   /* first force-unproven; second disables */
#define CLASSIFY_WAIT_S   3.0     /* let ai/skeleton/models settle first */
#define MAX_ACTIVE        2
#define START_GAP_S       8.0
#define STILL_DWELL_S     3.0    /* state 0 + stationary before eligible */
#define STILL_DRIFT_M     0.05
#define MOVE_CANCEL_M     0.35   /* drift from break start = moving */
#define FORCE_PROVE_S     2.0    /* state must reach 35 within this */
#define CANCEL_WRITE_S    0.25   /* -1 written this long on cancel */
#define MAX_SOLDIERS      64
#define MAX_AI            64

enum CigClass { CLS_UNCLASSIFIED, CLS_SNIPER, CLS_GREEN, CLS_REDHAT,
                CLS_OTHER, CLS_UNKNOWN };
enum CigPhase { PH_IDLE, PH_ACTIVE, PH_ALERT, PH_CANCEL };

typedef struct Soldier {
    uint32_t node, ai;
    uint32_t type;
    int32_t team, state, skeleton, stand, aitype;
    double pos[3];          /* metres */
    double still_since;     /* game time state-0/stationary began, -1 no */
    double still_pos[3];
    double first_seen, last_seen;
    int children_logged;
    enum CigClass cls;
    char model[9];          /* agreed ddd_dd_d name, "" if none/conflict */
    int smoker, disabled;   /* disabled: two force-unproven attempts */
    int force_failures;
    unsigned rng;           /* private, seeded run_seed+node */
    double next_at;         /* next break due, -1 never */
    enum CigPhase phase;
    double break_started, phase_started, phase_until;
    double start_pos[3];
    float damage0;
    int state35_seen, body_writes;
    int alert_pending;      /* set on AI tick, acted on soldier/player tick */
    const char *alert_reason, *phase_reason;
} Soldier;

typedef struct AiNode {
    uint32_t node;
    double last_seen;
    int combat;             /* combat record non-null at last AI tick */
} AiNode;

static Soldier soldiers[MAX_SOLDIERS];
static AiNode ais[MAX_AI];
static uint32_t player_node;
static double game_time;            /* accumulated player-tick time */
static double last_wall;
static double last_start_at = -1e9; /* START_GAP_S between any two starts */
static unsigned run_seed;           /* fresh per mission: runs differ */
static unsigned cen_player, cen_soldier, cen_ai;
static double cen_last_log;
static int sched_was_on;

static double now_wall(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

static const char *class_name(enum CigClass cls)
{
    switch (cls) {
    case CLS_SNIPER: return "sniper";
    case CLS_GREEN:  return "green";
    case CLS_REDHAT: return "redhat";
    case CLS_OTHER:  return "other";
    case CLS_UNKNOWN: return "unknown";
    default:         return "unclassified";
    }
}

/* Private per-soldier RNG: seed is run_seed+node run through a
 * finaliser mix (neighbouring node addresses must not give
 * neighbouring schedules), then xorshift32. Stable within a run
 * because the soldier slot and its stream persist; a new mission
 * re-seeds run_seed from the wall clock. */
static unsigned seed_for(uint32_t node)
{
    unsigned x = run_seed + node;
    x ^= x >> 16; x *= 0x7FEB352Du;
    x ^= x >> 15; x *= 0x846CA68Bu;
    x ^= x >> 16;
    return x ? x : 0x2545F491u;
}

static float soldier_rand(Soldier *s)
{
    s->rng ^= s->rng << 13;
    s->rng ^= s->rng >> 17;
    s->rng ^= s->rng << 5;
    return (float)(s->rng & 0xFFFFFFu) / 16777216.0f;
}

static double rand_range(Soldier *s, double lo, double hi)
{
    return lo + (double)soldier_rand(s) * (hi - lo);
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
    s->first_seen = game_time;
    s->aitype = -1;
    s->next_at = -1.0;
    s->rng = seed_for(node);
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

/* ---- classification ---------------------------------------------------- */

/* Exact model name ddd_dd_d at a guest address, terminated by NUL or
 * an extension dot. Anything else (random bytes, longer names) is
 * not a model name and is ignored. */
static int model_at(uint32_t addr, char out[9])
{
    if (!guest_ok(addr, 9u))
        return 0;
    char b[9];
    for (int i = 0; i < 9; i++)
        b[i] = (char)RD8(addr + (uint32_t)i);
    for (int i = 0; i < 8; i++) {
        if (i == 3 || i == 6) {
            if (b[i] != '_') return 0;
        } else if (b[i] < '0' || b[i] > '9') {
            return 0;
        }
    }
    if (b[8] != '\0' && b[8] != '.')
        return 0;
    memcpy(out, b, 8);
    out[8] = '\0';
    return 1;
}

/* Raw candidate string for the classify log: 16 bytes at ptr+0x14,
 * printable only, so the log shows what each unproven source holds
 * even when it is not a model name. */
static void raw_name(uint32_t ptr, char out[17])
{
    int n = 0;
    if (ptr && guest_ok(ptr + 0x14u, 16u))
        for (int i = 0; i < 16; i++) {
            unsigned ch = RD8(ptr + 0x14u + (uint32_t)i);
            if (!ch)
                break;
            out[n++] = (ch >= 32u && ch <= 126u && ch != '\'')
                           ? (char)ch : '.';
        }
    if (!n)
        out[n++] = '-';
    out[n] = '\0';
}

/* Fold one exact name into the agreed model. Identity is ddd_dd:
 * the trailing _d may differ between descriptors of the same soldier
 * (LOD), but a different ddd_dd from any source is a conflict and
 * the soldier fails closed as unknown. */
static void note_model(char model[9], int *conflict, const char *name)
{
    if (!model[0])
        memcpy(model, name, 9);
    else if (strncmp(model, name, 6) != 0)
        *conflict = 1;
}

static int model_is(const char *model, const char *prefix)
{
    return model[0] && strncmp(model, prefix, 6) == 0;
}

/* Classify once per soldier, cached, with one decisive log line.
 * Waits up to CLASSIFY_WAIT_S for the AI child / skeleton / models
 * pointer to settle so an early tick cannot cache a false unknown.
 * Precedence, fail closed (see header comment): conflicting names
 * are unknown; AI type 2 is a sniper unless an explicit model name
 * says otherwise (red hat included), which is unknown, never a
 * smoker; otherwise the agreed model decides, and no name at all is
 * unknown. The smoker roll and first break are set here, only for
 * sniper/green soldiers that also pass the team/skeleton/type gates. */
static void classify(Soldier *s)
{
    if (s->cls != CLS_UNCLASSIFIED)
        return;
    uint32_t models = RD32(s->node + HUMAN_MODELS);
    if ((!s->ai || s->skeleton == 0 || !guest_ok(models, 4u)) &&
        game_time - s->first_seen < CLASSIFY_WAIT_S)
        return;
    uint32_t entry = guest_ok(models, 4u) ? RD32(models) : 0;
    uint32_t entry_c = entry && guest_ok(entry + 0xCu, 4u)
                           ? RD32(entry + 0xCu) : 0;
    const uint32_t cand[3] = { entry, entry_c, models };
    char raw[3][17], model[9] = "", name[9];
    int conflict = 0;
    for (int i = 0; i < 3; i++) {
        raw_name(cand[i], raw[i]);
        if (cand[i] && model_at(cand[i] + 0x14u, name))
            note_model(model, &conflict, name);
    }
    /* Bounded inline scan: the Model String16 may live in the node
     * itself. Exact pattern only, and the byte before it must not be
     * alphanumeric/underscore, so random digit runs do not count. */
    char scan[192];
    int scan_off = 0, scan_hits = 0;
    scan[0] = '\0';
    for (uint32_t off = 0; off + 9u <= HUMAN_SIZE; off++) {
        unsigned prev = off ? RD8(s->node + off - 1u) : 0;
        if ((prev >= '0' && prev <= '9') || (prev >= 'a' && prev <= 'z') ||
            (prev >= 'A' && prev <= 'Z') || prev == '_')
            continue;
        if (!model_at(s->node + off, name))
            continue;
        note_model(model, &conflict, name);
        if (scan_hits < 8 && scan_off < (int)sizeof(scan) - 24)
            scan_off += snprintf(scan + scan_off,
                                 sizeof(scan) - (size_t)scan_off,
                                 "%s+%u:%s", scan_hits ? "," : "", off, name);
        scan_hits++;
        off += 7u;   /* do not re-scan inside a hit */
    }
    s->aitype = s->ai && guest_ok(s->ai, AI_SIZE)
                    ? (int32_t)RD32(s->ai + AI_TYPE) : -1;
    int sniper_model = model_is(model, "001_01") || model_is(model, "001_02");
    if (conflict) {
        s->cls = CLS_UNKNOWN;
    } else if (s->aitype == AITYPE_SNIPER) {
        s->cls = (!model[0] || sniper_model) ? CLS_SNIPER : CLS_UNKNOWN;
    } else if (sniper_model) {
        s->cls = CLS_SNIPER;
    } else if (model_is(model, "003_01") || model_is(model, "003_02")) {
        s->cls = CLS_GREEN;
    } else if (model_is(model, "019_01") || model_is(model, "022_01")) {
        s->cls = CLS_REDHAT;
    } else {
        s->cls = model[0] ? CLS_OTHER : CLS_UNKNOWN;
    }
    if (!conflict)
        memcpy(s->model, model, sizeof(s->model));
    uint32_t want = soldier_type();
    int gates = s->team == 1 && s->skeleton == 1 &&
                (want == 0xFFFFu || s->type == want);
    if (gates && (s->cls == CLS_SNIPER || s->cls == CLS_GREEN)) {
        s->smoker = soldier_rand(s) < (s->cls == CLS_SNIPER
                                           ? SNIPER_SMOKER_P
                                           : GREEN_SMOKER_P);
        if (s->smoker)
            s->next_at = game_time + rand_range(s, FIRST_MIN_S, FIRST_MAX_S);
    }
    rt_log("cigsched: classify node=%08x team=%d skel=%d stand=%d "
           "aitype=%d ai=%08x type=%u models=%08x entry=%08x entryC=%08x "
           "name_entry='%s' name_entryC='%s' name_models='%s' "
           "scan=[%s] scan_hits=%d model=%s conflict=%d class=%s "
           "gates=%d smoker=%d first_in=%.1fs",
           s->node, s->team, s->skeleton, s->stand, s->aitype, s->ai,
           s->type, models, entry, entry_c, raw[0], raw[1], raw[2],
           scan, scan_hits,
           conflict ? "conflict" : model[0] ? model : "-",
           conflict, class_name(s->cls), gates, s->smoker,
           s->smoker ? s->next_at - game_time : -1.0);
}

static int eligible(const Soldier *s)
{
    if (!s->node || !s->smoker || s->disabled || s->phase != PH_IDLE)
        return 0;
    if (s->team != 1 || s->skeleton != 1)
        return 0;   /* hard gates, rechecked live */
    if (game_time - s->last_seen > 1.0)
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

static int due(const Soldier *s)
{
    return s->node && s->smoker && !s->disabled && s->phase == PH_IDLE &&
           s->next_at >= 0.0 && game_time >= s->next_at;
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

static void start_break(Ctx *c, uint32_t sp, Soldier *s)
{
    s->break_started = game_time;
    s->state35_seen = 0;
    s->body_writes = 0;
    s->alert_pending = 0;
    s->phase_reason = NULL;
    s->damage0 = (float)RDF32(s->node + HUMAN_DAMAGE);
    memcpy(s->start_pos, s->pos, sizeof(s->start_pos));
    s->phase = PH_ACTIVE;
    last_start_at = game_time;
    write_clip(c, sp, s->node, s->ai, CIG_CLIP_ID);
    cigprop_scheduler_start(s->node);
    rt_log("cigsched: start node=%08x class=%s model=%s ai=%08x "
           "type=%u:%s team=%d skel=%d state=%d slot23=%.1f clip=%.0f "
           "len=%.1fs",
           s->node, class_name(s->cls), s->model[0] ? s->model : "-",
           s->ai, s->type, type_name(s->type), s->team, s->skeleton,
           s->state, (double)RDF32(s->node + HUMAN_SLOT23),
           (double)CIG_CLIP_ID, (double)CIG_CLIP_SECONDS);
}

static void interrupt_break(Soldier *s, const char *why)
{
    s->phase = PH_ALERT;
    s->phase_reason = why;
    s->phase_started = game_time;
    s->phase_until = game_time + (double)CIG_ALERT_CLIP_SECONDS;
    s->alert_pending = 0;
    cigprop_scheduler_alert(s->node);
    rt_log("cigsched: interrupt node=%08x class=%s reason=%s "
           "after=%.1fs throw clip=%.0f", s->node, class_name(s->cls),
           why, game_time - s->break_started, (double)CIG_ALERT_CLIP_ID);
}

static void cancel_break(Soldier *s, const char *why)
{
    s->phase = PH_CANCEL;
    s->phase_reason = why;
    s->phase_started = game_time;
    s->phase_until = game_time + CANCEL_WRITE_S;
    s->alert_pending = 0;
    cigprop_scheduler_alert(s->node);   /* prop throws away too */
    rt_log("cigsched: cancel node=%08x class=%s reason=%s after=%.1fs",
           s->node, class_name(s->cls), why,
           game_time - s->break_started);
}

/* A break is over: back to idle with this soldier's own next time. */
static void finish_break(Soldier *s, const char *why, double lo, double hi)
{
    s->phase = PH_IDLE;
    s->alert_pending = 0;
    s->next_at = game_time + rand_range(s, lo, hi);
    rt_log("cigsched: end node=%08x class=%s reason=%s next_in=%.1fs",
           s->node, class_name(s->cls), why, s->next_at - game_time);
}

/* Per-soldier phase transitions and due starts, run on the player
 * tick (the scheduler clock). Force writes also happen here so a
 * write lands even if the soldier tick runs before the AI frame post. */
static void sched_tick(Ctx *c, uint32_t sp)
{
    if (!sched_enabled()) {
        if (sched_was_on)
            for (int i = 0; i < MAX_SOLDIERS; i++) {
                Soldier *s = &soldiers[i];
                if (!s->node || s->phase == PH_IDLE)
                    continue;
                write_clip(c, sp, s->node, s->ai, -1.0f);
                cigprop_scheduler_alert(s->node);
                finish_break(s, "cig_sched off",
                             INTERRUPT_MIN_S, INTERRUPT_MAX_S);
            }
        sched_was_on = 0;
        return;
    }
    if (!sched_was_on) {
        sched_was_on = 1;
        int spread = 0;
        for (int i = 0; i < MAX_SOLDIERS; i++) {
            Soldier *s = &soldiers[i];
            if (due(s)) {
                s->next_at = game_time +
                             rand_range(s, OVERDUE_MIN_S, OVERDUE_MAX_S);
                spread++;
            }
        }
        rt_log("cigsched: on (cig_sched=1) overdue_spread=%d "
               "soldiers=%u ai=%u", spread, cen_soldier, cen_ai);
    }

    for (int i = 0; i < MAX_SOLDIERS; i++) {
        Soldier *s = &soldiers[i];
        if (!s->node || s->phase == PH_IDLE)
            continue;
        if (s->phase == PH_ACTIVE) {
            write_clip(c, sp, s->node, s->ai, CIG_CLIP_ID);
            if (s->alert_pending) {
                interrupt_break(s, s->alert_reason ? s->alert_reason
                                                    : "alert");
            } else if (game_time - s->break_started >=
                       (double)CIG_CLIP_SECONDS) {
                finish_break(s, "natural", NATURAL_MIN_S, NATURAL_MAX_S);
            } else if (!s->state35_seen &&
                       game_time - s->break_started >= FORCE_PROVE_S) {
                s->force_failures++;
                s->phase = PH_IDLE;
                s->alert_pending = 0;
                s->disabled = s->force_failures >= 2;
                s->next_at = s->disabled ? -1.0
                                         : game_time + FORCE_DEFER_S;
                cigprop_scheduler_alert(s->node);
                rt_log("cigsched: force-unproven node=%08x class=%s "
                       "state=%d slot23=%.1f after=%.1fs failures=%d "
                       "disabled=%d next_in=%.1fs (slot23 offset/timing "
                       "or clip missing; aborting this soldier)",
                       s->node, class_name(s->cls), s->state,
                       guest_ok(s->node, HUMAN_SIZE)
                           ? (double)RDF32(s->node + HUMAN_SLOT23) : -1.0,
                       game_time - s->break_started, s->force_failures,
                       s->disabled,
                       s->disabled ? -1.0 : s->next_at - game_time);
            }
        } else if (game_time >= s->phase_until) {
            finish_break(s, s->phase_reason ? s->phase_reason : "done",
                         INTERRUPT_MIN_S, INTERRUPT_MAX_S);
        } else {
            write_clip(c, sp, s->node, s->ai,
                       s->phase == PH_ALERT ? CIG_ALERT_CLIP_ID : -1.0f);
        }
    }

    /* Due smokers: ineligible ones defer on their own stream (that
     * defer is the throttle on the log line); the earliest-due
     * eligible one starts if a slot and the start gap allow. An
     * eligible soldier blocked only by the cap/gap stays due. */
    Soldier *pick = NULL;
    int busy = 0;
    for (int i = 0; i < MAX_SOLDIERS; i++) {
        Soldier *s = &soldiers[i];
        if (!s->node)
            continue;
        if (s->phase != PH_IDLE) {
            busy++;
            continue;
        }
        if (!due(s))
            continue;
        if (!eligible(s)) {
            s->next_at = game_time + rand_range(s, DEFER_MIN_S, DEFER_MAX_S);
            rt_log("cigsched: defer node=%08x class=%s ineligible "
                   "next_in=%.1fs", s->node, class_name(s->cls),
                   s->next_at - game_time);
        } else if (!pick || s->next_at < pick->next_at) {
            pick = s;
        }
    }
    if (pick && busy < MAX_ACTIVE &&
        game_time - last_start_at >= START_GAP_S) {
        rt_log("cigsched: pick node=%08x class=%s busy=%d",
               pick->node, class_name(pick->cls), busy);
        start_break(c, sp, pick);
    }

    if (game_time - cen_last_log >= 10.0) {
        cen_last_log = game_time;
        int n[6] = { 0 }, n_soldiers = 0, n_recent = 0, n_ai = 0;
        int n_smokers = 0, n_elig = 0, n_due = 0, n_active = 0;
        for (int i = 0; i < MAX_SOLDIERS; i++) {
            Soldier *s = &soldiers[i];
            if (!s->node)
                continue;
            n_soldiers++;
            n_recent += game_time - s->last_seen < 2.0;
            n[s->cls]++;
            n_smokers += s->smoker && !s->disabled;
            n_elig += eligible(s);
            n_due += due(s);
            n_active += s->phase == PH_ACTIVE;
        }
        for (int i = 0; i < MAX_AI; i++)
            n_ai += ais[i].node != 0 && game_time - ais[i].last_seen < 2.0;
        rt_log("cigsched: census player_ticks=%u soldier_nodes=%d "
               "recent=%d ai_nodes=%d sniper=%d green=%d redhat=%d "
               "other=%d unknown=%d unclassified=%d smokers=%d "
               "eligible=%d due=%d active=%d",
               cen_player, n_soldiers, n_recent, n_ai, n[CLS_SNIPER],
               n[CLS_GREEN], n[CLS_REDHAT], n[CLS_OTHER], n[CLS_UNKNOWN],
               n[CLS_UNCLASSIFIED], n_smokers, n_elig, n_due, n_active);
    }
}

static void reset_mission(uint32_t node)
{
    memset(soldiers, 0, sizeof(soldiers));
    memset(ais, 0, sizeof(ais));
    player_node = node;
    last_start_at = -1e9;
    sched_was_on = 0;   /* sched_tick re-arms + logs */
    cen_player = cen_soldier = cen_ai = 0;
    cen_last_log = game_time;
    run_seed = (unsigned)(now_wall() * 1e6) ^ (node * 2654435761u);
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
         * argument identity is not assumed: every live break's slot
         * is written on every body call, which includes its own;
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
        if (!sched_enabled())
            return;
        /* State 35 ignores a new request id (entry already consumed
         * it); -1 is the cancel that ends it, so alert writes -1
         * for 0.1 s first, then 97 from stand. Every soldier with a
         * live break gets his own clip: up to MAX_ACTIVE at once. */
        for (int i = 0; i < MAX_SOLDIERS; i++) {
            Soldier *s = &soldiers[i];
            if (!s->node || s->phase == PH_IDLE ||
                !guest_ok(s->node, HUMAN_SIZE))
                continue;
            float clip = s->phase == PH_ACTIVE ? CIG_CLIP_ID :
                         s->phase == PH_ALERT
                             ? (game_time - s->phase_started < 0.1
                                    ? -1.0f : CIG_ALERT_CLIP_ID)
                             : -1.0f;
            if (s->body_writes < 6)
                rt_log("cigsched: body-write fn=%08x node=%08x class=%s "
                       "clip=%.0f slot23_before=%.1f state=%d "
                       "req3340=%.1f arg=%08x n=%d",
                       func, s->node, class_name(s->cls), (double)clip,
                       (double)RDF32(s->node + HUMAN_SLOT23),
                       (int32_t)RD32(s->node + HUMAN_STATE),
                       (double)RDF32(s->node + 3340u), node,
                       s->body_writes);
            s->body_writes++;
            WRF32(s->node + HUMAN_SLOT23, (double)clip);
        }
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
        if (combat && !a->combat)
            for (int i = 0; i < MAX_SOLDIERS; i++)
                if (soldiers[i].node && soldiers[i].ai == node &&
                    soldiers[i].phase == PH_ACTIVE) {
                    soldiers[i].alert_pending = 1;
                    soldiers[i].alert_reason = "saw Jones (combat record)";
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
    s->skeleton = (int32_t)RD32(node + HUMAN_SKELETON);
    s->stand = (int32_t)RD32(node + HUMAN_STAND);
    for (int i = 0; i < 3; i++)
        s->pos[i] = RDF64(node + HUMAN_POS + 8u * (uint32_t)i) /
                    UNITS_PER_METRE;
    if (!s->ai)
        link_ai(s);
    classify(s);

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

    if (s->phase == PH_IDLE || !sched_enabled())
        return;

    /* This smoker: force the clip and watch for interrupt/cancel. */
    if (s->phase == PH_ACTIVE) {
        write_clip(c, sp, node, s->ai, CIG_CLIP_ID);
        if (s->state == STATE_PLAY_ANIM && !s->state35_seen) {
            s->state35_seen = 1;
            rt_log("cigsched: start confirmed node=%08x class=%s "
                   "state=35 after=%.2fs", node, class_name(s->cls),
                   game_time - s->break_started);
        }
        if (!soldier_alive(node)) {
            cancel_break(s, "death");
        } else if ((float)RDF32(node + HUMAN_DAMAGE) >
                   s->damage0 + 0.001f) {
            interrupt_break(s, "damaged");
        } else if (s->alert_pending) {
            interrupt_break(s, s->alert_reason ? s->alert_reason : "alert");
        } else if (dist_m(s->pos, s->start_pos) > MOVE_CANCEL_M) {
            cancel_break(s, "moved");
        } else if (s->state35_seen && s->state != STATE_PLAY_ANIM &&
                   game_time - s->break_started <
                       (double)CIG_CLIP_SECONDS - 1.0) {
            /* Body left play-animation early: combat/movement owns it. */
            interrupt_break(s, "state left 35");
        }
    } else if (s->phase == PH_ALERT) {
        write_clip(c, sp, node, s->ai, CIG_ALERT_CLIP_ID);
    } else if (s->phase == PH_CANCEL) {
        write_clip(c, sp, node, s->ai, -1.0f);
    }
}
