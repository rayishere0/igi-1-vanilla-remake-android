/* Cheats: the per-step applier for the Cheats toggles (the Cheats
 * screen, tools/vita_menu/build_menu.py screen 979; the rows and their
 * Cheat_Get/Set script functions are registered by runtime/src/vita_menu.c).
 *
 * The IGI 1 recomp has no high-level player health/ammo/weapon accessors, so
 * the effects work straight on the retail exe's memory layout, verified from
 * the recompiled game code (see PLAN.md for the file/line evidence of every
 * address below). One probe, on the HumanPlayer update 0x454EE0 (added to
 * GAME_HOOKS in tools/recomp/gen.py, wired in runtime/src/igi_fixes.c), runs
 * the applier once per 30 Hz step, on the game thread, with the player node
 * handed over -- so it is idle in menus and never touches soldiers unless
 * invisibility is active (the type check is used to route between player and
 * soldier updates: 0x454EE0 also runs for HumanSoldier*).
 *
 * The effects, all gated by their toggle (shim/src/vita_settings.c,
 * igi.cfg keys cheat_health / cheat_ammo / cheat_noreload / cheat_weapons /
 * cheat_invisibility):
 *
 *   Infinite Health -- the game counts damage taken, not health remaining:
 *   Human+596 is accumulated Damage (float), Human+600 is MaximumHealth
 *   (player 3.0), and the player dies when Damage >= Max. The applier zeroes
 *   Damage every step. A single hit can still set the dead markers inside its
 *   own WeaponHit call (f_0045F930 / f_00412440 set Human+0x2F4 bit 0x20000
 *   and Human+0xCF5 = 1 the moment Damage >= Max), so the applier also clears
 *   them -- but ONLY on a 0 -> 1 transition, so it never resurrects a player
 *   who died before the cheat was turned on, and so toggling the cheat on
 *   mid-death-animation is a documented edge case (see GAPS.md).
 *
 *   Infinite Ammo -- the retail exe has a real UnlimitedAmmo global cheat
 *   byte at 0x56E214 (registered by the HumanPlayer registrar 0x40FE30; the
 *   setter f_00410360 writes 1). With it set, reserve ammo is never
 *   decremented and firing is allowed with zero reserve. The applier refreshes
 *   the byte every step (it may be reset on mission load -- unconfirmed), so
 *   the toggle takes effect within one step of being flipped.
 *
 *   Infinite Ammo (no reload) -- the clip still drains under UnlimitedAmmo
 *   (the fire function f_004755A0 decrements Gun+324 unconditionally), so the
 *   applier refills every Gun child of the player to its record's clip size
 *   (Gun+324 = [record+0x648]) each step, leaving the -2 "unloaded" sentinel
 *   alone so the Gun update fills it. Manual reload still works normally.
 *
 *   All Weapons -- the weapon roster lives at 0x56E258 (stride 1768 bytes,
 *   count at 0x57B18C; lookup 0x413BD0(id) returns the record or 0). The
 *   roster is scanned once (candidate ids 0..127 through the lookup, so no id
 *   is ever assumed) and cached; each step, every valid id the player does
 *   not already own is granted through Human::GunPickup 0x45FFC0 with rounds
 *   = the record's clip size. Grant-missing-every-step handles mission
 *   reloads without inflating reserve (an owned weapon is never re-granted).
 *
 *   Invisibility -- TEMPORARILY INERT. The first version (6a77ed4c) wrote
 *   unverified offsets: player Human+0x2F4 bits 0x14000, player byte
 *   Human+0xCF6, and zeroed soldier Human+0xD04..0xD24. On device it crashed
 *   ~0.3-0.6 s after gameplay resumed with the cheat on, twice, same shape.
 *   No evidence in this repo supports those offsets (0x2F4 is the verified
 *   dead-flag word, 0xCF6 sits next to the verified dead byte 0xCF5, and
 *   0xD04..0xD24 may hold pointers the AI dereferences). All three writes
 *   are removed; the toggle now only logs a read-only snapshot of the
 *   candidate fields so a safe lever can be identified from device data
 *   instead of guessed. Guards WILL still see the player until then.
 */
#include "igi_cheats.h"

#include "recomp.h"
#include "runtime.h"
#include "vita_settings.h"

#include <string.h>

/* ---- the probe: the HumanPlayer/HumanSoldier* update ------------------- */
#define CHEAT_HUMAN_UPDATE 0x00454EE0u

/* ---- verified Human/Gun layout (PLAN.md: the evidence for each) --------- */
#define HUMAN_DAMAGE     0x254u   /* Human+596: accumulated damage, float */
#define HUMAN_MAX_HEALTH 0x258u   /* Human+600: maximum health, float (player 3.0) */
#define HUMAN_DEAD_FLAG  0x2F4u   /* Human+756: bit 0x20000 set when Damage >= Max */
#define HUMAN_DEAD_BYTE  0xCF5u   /* Human+3317: 1 once dead */
#define HUMAN_CHILDREN   0x08u    /* Human+8: first child node */
#define GUN_CLIP         0x144u   /* Gun+324: rounds in clip, int (-2 = unloaded) */
#define GUN_RECORD       0x128u   /* Gun+296: weapon-type record pointer */
#define GUN_TYPE         0x124u   /* Gun+292: Gun subclass task-type id (u16) */

/* ---- retail UnlimitedAmmo cheat byte ------------------------------------ */
#define UNLIMITED_AMMO   0x0056E214u  /* set by f_00410360; read by f_0040E9C0 et al. */

/* ---- weapon roster ------------------------------------------------------- */
#define WEAPON_RECORDS       0x0056E258u  /* record array base */
#define WEAPON_COUNT         0x0057B18Cu  /* dword: record count */
#define WEAPON_RECORD_STRIDE 1768u
#define RECORD_ID            0x00u    /* +0: weapon id (int) */
#define RECORD_CLIP_SIZE     0x648u   /* +1608: clip size (int) */
#define RECORD_GUN_TYPE      0x6D8u   /* +1752: Gun subclass task-type id (u16) */
#define FN_WEAPON_LOOKUP     0x00413BD0u  /* weapon record by id, or 0 */
#define FN_GUN_PICKUP        0x0045FFC0u  /* Human::GunPickup(human, {id, rounds}) */
#define MAX_PROBE_ID         128u     /* candidate ids 0..127; roster is 24 */

/* ---- task types (same table as runtime/src/tick_rate.c) ------------------ */
#define TASK_TYPES      0x00AF5EE0u   /* 0x30 bytes per type, name first */
#define TASK_TYPE_COUNT 0x180u

/* Type id of the task type with that name, or 0xFFFF. */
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

static int is_player(uint32_t node)
{
    static uint32_t player_type;
    if (!player_type)
        player_type = task_type("HumanPlayer");
    return RD16(node + 0x1Cu) == player_type;
}

/* Call guest code from the probe, on a scratch stack below the caller's
 * frame (the register_func pattern in runtime/src/vita_menu.c). */
static uint32_t call_guest(Ctx *c, uint32_t sp, uint32_t fn, int nargs, const uint32_t *args)
{
    const uint32_t saved = c->r[4];
    uint32_t ret;
    c->r[4] = sp - 64u;
    ret = guest_call(c, fn, nargs, args);
    c->r[4] = saved;
    return ret;
}

/* ---- roster scan (once; the roster is fixed at load) --------------------- */

static uint32_t roster_ids[128];
static uint32_t roster_gun_types[128];   /* parallel: the Gun type id per id */
static int roster_n;
static int roster_scanned;

static void scan_roster(Ctx *c, uint32_t sp)
{
    roster_n = 0;
    for (uint32_t id = 0; id < MAX_PROBE_ID; id++) {
        const uint32_t args[1] = { id };
        uint32_t rec = call_guest(c, sp, FN_WEAPON_LOOKUP, 1, args);
        if (!rec)
            continue;
        roster_ids[roster_n] = id;
        roster_gun_types[roster_n] = RD16(rec + RECORD_GUN_TYPE);
        roster_n++;
    }
    roster_scanned = 1;
    rt_log("cheats: roster scan found %d weapons", roster_n);
}

/* Is this child node one of the player's Guns? Its task-type id must be one
 * of the roster's Gun subclass ids. */
static int is_gun(uint32_t child)
{
    uint32_t type = RD16(child + GUN_TYPE);
    for (int i = 0; i < roster_n; i++)
        if (roster_gun_types[i] == type)
            return 1;
    return 0;
}

/* ---- the applier --------------------------------------------------------- */

static void apply_cheats(Ctx *c, uint32_t sp, uint32_t player)
{
    int health = vita_setting_get(VS_CHEAT_HEALTH);
    int ammo = vita_setting_get(VS_CHEAT_AMMO);
    int noreload = vita_setting_get(VS_CHEAT_NORELOAD);
    int weapons = vita_setting_get(VS_CHEAT_WEAPONS);
    int invisibility = vita_setting_get(VS_CHEAT_INVISIBILITY);

    /* Infinite Ammo: the retail flag byte, refreshed every step (it may be
     * reset on mission load -- unconfirmed, GAPS.md). Written even when the
     * toggle is off, so turning it off restores retail behaviour. */
    WR8(UNLIMITED_AMMO, ammo ? 1u : 0u);

    static uint32_t last_player;
    static int prev_dead;
    static int prev_weapons;
    if (player != last_player) {
        last_player = player;
        prev_dead = 0;
        prev_weapons = 0;
    }

    static int prev_invisibility;
    extern int igi_invisibility_snapshot_logged;
    if (invisibility != prev_invisibility) {
        rt_log("cheat: invisibility %s (inert: unsafe writes removed)",
               invisibility ? "on" : "off");
        if (invisibility)
            rt_log("cheat: invisibility snapshot player=%08x flags2f4=%08x "
                   "cf5=%u cf6=%u",
                   player, RD32(player + HUMAN_DEAD_FLAG),
                   RD8(player + HUMAN_DEAD_BYTE), RD8(player + 0xCF6u));
        prev_invisibility = invisibility;
        igi_invisibility_snapshot_logged = 0;
    }

    if (health) {
        /* The game counts damage taken: zero it every step. */
        WRF32(player + HUMAN_DAMAGE, 0.0);

        /* A one-shot kill sets the dead markers inside its own WeaponHit
         * call, before the next step's zeroing. Clear them -- but ONLY on a
         * 0 -> 1 transition, so a player who died before the cheat was
         * turned on is never resurrected. The previous-death state resets
         * when the player node changes (mission reload). */
        int dead_now = (RD32(player + HUMAN_DEAD_FLAG) & 0x20000u) != 0u ||
                       RD8(player + HUMAN_DEAD_BYTE) != 0u;
        if (dead_now && !prev_dead) {
            WR32(player + HUMAN_DEAD_FLAG, RD32(player + HUMAN_DEAD_FLAG) & ~0x20000u);
            WR8(player + HUMAN_DEAD_BYTE, 0u);
            dead_now = 0;
        }
        prev_dead = dead_now;
    }

    if (noreload || weapons) {
        if (!roster_scanned)
            scan_roster(c, sp);
        if (roster_n == 0)
            return;

        /* Walk the player's Gun children once, refilling clips and noting
         * which roster ids are already owned. */
        uint32_t owned[64];
        int n_owned = 0;
        for (uint32_t child = RD32(player + HUMAN_CHILDREN); child; child = RD32(child)) {
            if (!is_gun(child))
                continue;
            if (noreload) {
                uint32_t rec = RD32(child + GUN_RECORD);
                int32_t clip = (int32_t)RD32(child + GUN_CLIP);
                if (rec && clip != -2) {
                    int32_t size = (int32_t)RD32(rec + RECORD_CLIP_SIZE);
                    if (size > 0 && clip < size)
                        WR32(child + GUN_CLIP, (uint32_t)size);
                }
            }
            if (weapons && n_owned < (int)(sizeof(owned) / sizeof(owned[0]))) {
                uint32_t rec = RD32(child + GUN_RECORD);
                if (rec)
                    owned[n_owned++] = RD32(rec + RECORD_ID);
            }
        }

        int weapons_trigger = weapons && !prev_weapons;
        prev_weapons = weapons;

        if (weapons_trigger) {
            /* Grant every roster weapon the player does not own, with rounds
             * = the record's clip size. Human::GunPickup(human, {id,
             * rounds}): the struct lives in host-owned guest scratch, like
             * the Vita row titles (scratch_alloc, runtime.h). */
            static uint32_t pickup_buf;
            if (!pickup_buf)
                pickup_buf = scratch_alloc(8, 4);
            for (int i = 0; i < roster_n; i++) {
                int have = 0;
                for (int j = 0; j < n_owned; j++)
                    if (owned[j] == roster_ids[i]) {
                        have = 1;
                        break;
                    }
                if (have)
                    continue;
                const uint32_t largs[1] = { roster_ids[i] };
                uint32_t rec = call_guest(c, sp, FN_WEAPON_LOOKUP, 1, largs);
                if (!rec) {
                    roster_scanned = 0;   /* roster changed; rescan next step */
                    continue;
                }
                WR32(pickup_buf, roster_ids[i]);
                WR32(pickup_buf + 4u, RD32(rec + RECORD_CLIP_SIZE));
                const uint32_t pargs[2] = { player, pickup_buf };
                call_guest(c, sp, FN_GUN_PICKUP, 2, pargs);
                rt_log("cheats: granted weapon %u", roster_ids[i]);
            }
        }
    }
}

int igi_invisibility_snapshot_logged;

static void apply_invisibility_to_soldier(Ctx *c, uint32_t soldier)
{
    (void)c;
    /* Read-only diagnostic: snapshot the first live soldier seen after the
     * cheat is toggled on. The previous version zeroed +0xD04..+0xD24 here
     * and crashed on device; nothing is written until these fields are
     * identified. */
    if (igi_invisibility_snapshot_logged ||
        RD8(soldier + HUMAN_DEAD_BYTE) != 0u)
        return;
    igi_invisibility_snapshot_logged = 1;
    rt_log("cheat: invisibility snapshot soldier=%08x d04=%08x d08=%08x "
           "d0c=%08x d10=%08x d14=%08x d18=%08x d1c=%08x d20=%08x d24=%08x",
           soldier, RD32(soldier + 0xD04u), RD32(soldier + 0xD08u),
           RD32(soldier + 0xD0Cu), RD32(soldier + 0xD10u),
           RD32(soldier + 0xD14u), RD32(soldier + 0xD18u),
           RD32(soldier + 0xD1Cu), RD32(soldier + 0xD20u),
           RD32(soldier + 0xD24u));
}

void igi_cheats_probe(Ctx *c, uint32_t func, uint32_t sp)
{
    uint32_t node;
    if (func != CHEAT_HUMAN_UPDATE)
        return;
    /* Cheap gate first: with every cheat off there is nothing to do --
     * except the first player pass after invisibility is toggled off,
     * which logs the transition. */
    static int invisibility_was_on;
    int invisibility = vita_setting_get(VS_CHEAT_INVISIBILITY);
    if (!vita_setting_get(VS_CHEAT_HEALTH) && !vita_setting_get(VS_CHEAT_AMMO) &&
        !vita_setting_get(VS_CHEAT_NORELOAD) && !vita_setting_get(VS_CHEAT_WEAPONS) &&
        !invisibility && !invisibility_was_on)
        return;
    invisibility_was_on = invisibility;

    node = RD32(sp + 4u);
    if (!node)
        return;

    if (is_player(node)) {
        apply_cheats(c, sp, node);
    } else if (invisibility) {
        apply_invisibility_to_soldier(c, node);
    }
}
