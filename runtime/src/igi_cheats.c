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
 *   Invisibility -- puts the player on the soldiers' own side. The
 *   detection scan (0x489750) registers a human as an enemy only when it is
 *   on the other side and alive (same side + dead = fallen friend, anything
 *   else is unregistered), and the AI event admission (0x450110) rejects
 *   own-side records under filter bit 0x40, so gunfire/footstep noise from
 *   the player is not heard either. Side is eTeam, the int at Human+252 --
 *   script-writable in retail (Human ExportVars sub_460850 binds isDead to
 *   Human+3317 and eTeam to Human+252). The applier reads the first live
 *   soldier's eTeam through the same probe, saves the player's original
 *   team, writes the soldier team while the cheat is on, and restores the
 *   original on toggle-off. Cameras scan for the guards' side (0x4415C0),
 *   so a live player on that side counts as their own. The first version
 *   (6a77ed4c) instead wrote unverified offsets (Human+0x2F4 bits 0x14000,
 *   byte Human+3318 -- the in-world/active byte, cleared only by the
 *   deactivate handler 0x4609A0 which also removes the body from the
 *   world's cubes -- and zeroed soldier Human+0xD04..0xD24) and crashed on
 *   device twice; none of those writes remain. The soldier team is only
 * latched once the player's own team is known and differs from it --
 * latching a same-side team first would make the swap a silent no-op.
 * While on, a once-a-second state line logs the player team read back
 * after the write, so a device log proves the swap is holding (or that
 * a script is rewriting eTeam between steps). Guards already in combat
 * before the toggle may keep their cached target until they lose it;
 * toggle on before being spotted for a clean test.
 */
#include "igi_cheats.h"

#include "recomp.h"
#include "runtime.h"
#include "vita_settings.h"
#include "cigprop.h"

#include <stdio.h>
#include <string.h>

/* ---- the probe: the HumanPlayer/HumanSoldier* update ------------------- */
#define CHEAT_HUMAN_UPDATE 0x00454EE0u

/* ---- verified Human/Gun layout (PLAN.md: the evidence for each) --------- */
#define HUMAN_DAMAGE     0x254u   /* Human+596: accumulated damage, float */
#define HUMAN_MAX_HEALTH 0x258u   /* Human+600: maximum health, float (player 3.0) */
#define HUMAN_DEAD_FLAG  0x2F4u   /* Human+756: bit 0x20000 set when Damage >= Max */
#define HUMAN_DEAD_BYTE  0xCF5u   /* Human+3317: 1 once dead */
#define HUMAN_TEAM       252u     /* Human+252: eTeam, int (script-writable) */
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
    if (!player_type || player_type == 0xFFFFu)
        player_type = task_type("HumanPlayer");
    return player_type != 0xFFFFu && RD16(node + 0x1Cu) == player_type;
}

/* Name of a task type id from the TASK_TYPES table, or "?" if the entry
 * does not hold a readable name pointer. */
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

static int is_soldier(uint32_t node)
{
    static uint32_t soldier_type;
    if (!soldier_type || soldier_type == 0xFFFFu)
        soldier_type = task_type("HumanSoldier");
    /* If the type name cannot be resolved, fall back to any non-player
     * Human node rather than never learning a soldier team. */
    if (soldier_type == 0xFFFFu)
        return !is_player(node);
    return RD16(node + 0x1Cu) == soldier_type;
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

/* ---- invisibility state -------------------------------------------------- */
/* Soldier team seen through the probe (first live soldier while the cheat
 * is on); the player's original team, saved before the swap so toggle-off
 * restores it exactly. Reset when the player node changes (mission load). */
static int32_t invis_soldier_team;
static int invis_soldier_team_known;
static int32_t invis_player_team_saved;
static uint32_t invis_player_node;
static int invis_applied;
static int invis_waiting_logged;
static int32_t invis_player_team_current;
static int invis_player_team_seen;
static unsigned invis_steps;        /* player steps while on (diagnostics) */
static unsigned invis_writes;       /* eTeam writes applied */
static int invis_fight_logged;      /* script-fighting warning sent */
static unsigned invis_wait_steps;   /* player steps waiting for a soldier */
static unsigned census_nodes, census_players, census_soldiers, census_others;
static int32_t census_teams[8];     /* distinct non-player eTeam values */
static int census_n_teams;
static uint32_t census_types[8];    /* first-seen non-player type ids */
static int census_n_types;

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
    if (player != invis_player_node) {
        /* New mission / new player node: forget the previous swap. The old
         * node is gone with the old mission, so nothing needs restoring. */
        invis_player_node = player;
        invis_applied = 0;
        invis_soldier_team_known = 0;
        invis_waiting_logged = 0;
        invis_player_team_seen = 0;
        invis_steps = 0;
        invis_writes = 0;
        invis_fight_logged = 0;
        invis_wait_steps = 0;
        prev_invisibility = 0;
    }
    if (invisibility != prev_invisibility) {
        rt_log("cheat: invisibility %s", invisibility ? "on" : "off");
        prev_invisibility = invisibility;
        invis_wait_steps = 0;
        if (!invisibility)
            invis_soldier_team_known = 0;
    }
    if (!invis_applied) {
        invis_player_team_current = (int32_t)RD32(player + HUMAN_TEAM);
        invis_player_team_seen = 1;
    }
    if (invisibility) {
        invis_steps++;
        if (invis_soldier_team_known &&
            invis_soldier_team == invis_player_team_current &&
            !invis_applied) {
            /* Latched team equals the player's own side (e.g. learned from
             * a friendly or not-yet-initialised soldier before the player
             * team was known): joining it would change nothing. Forget it
             * and keep looking for an other-side soldier. */
            rt_log("cheat: invisibility soldier team %d is player's own "
                   "side, re-seeking", invis_soldier_team);
            invis_soldier_team_known = 0;
            invis_waiting_logged = 0;
        }
        if (invis_soldier_team_known) {
            int32_t before = (int32_t)RD32(player + HUMAN_TEAM);
            if (!invis_applied) {
                invis_player_team_saved = before;
                invis_applied = 1;
                rt_log("cheat: invisibility applied player team %d -> %d "
                       "(soldiers' side)",
                       invis_player_team_saved, invis_soldier_team);
            } else if (before != invis_soldier_team && !invis_fight_logged) {
                /* Something rewrote eTeam between our steps. We refresh
                 * below, but if detection reads it in between, guards can
                 * still register the player -- this line proves it. */
                invis_fight_logged = 1;
                rt_log("cheat: invisibility WARNING player team readback "
                       "%d != soldier team %d (script rewriting eTeam?)",
                       before, invis_soldier_team);
            }
            /* Refresh every step: a script may rewrite eTeam. */
            WR32(player + HUMAN_TEAM, (uint32_t)invis_soldier_team);
            invis_writes++;
            if (invis_steps % 30u == 0u)
                rt_log("cheat: invisibility state player_team=%d "
                       "soldier_team=%d saved=%d writes=%u",
                       (int32_t)RD32(player + HUMAN_TEAM),
                       invis_soldier_team, invis_player_team_saved,
                       invis_writes);
        } else {
            if (!invis_waiting_logged) {
                invis_waiting_logged = 1;
                rt_log("cheat: invisibility waiting for first soldier team "
                       "(player team %d)", invis_player_team_current);
            }
            invis_wait_steps++;
            if (invis_wait_steps % 30u == 0u) {
                /* Census of what the probe actually saw while waiting:
                 * nodes=players only means soldier updates never reach
                 * this probe; soldiers>0 with teams equal to the player's
                 * means the eTeam offset/classification is wrong. */
                char teams[96], types[192];
                int off = 0;
                teams[0] = '\0';
                for (int i = 0; i < census_n_teams && off < 80; i++)
                    off += snprintf(teams + off, sizeof(teams) - off,
                                    "%s%d", i ? "," : "", census_teams[i]);
                off = 0;
                types[0] = '\0';
                for (int i = 0; i < census_n_types && off < 160; i++)
                    off += snprintf(types + off, sizeof(types) - off,
                                    "%s%u:%s", i ? "," : "",
                                    census_types[i],
                                    type_name(census_types[i]));
                rt_log("cheat: invisibility census nodes=%u players=%u "
                       "soldiers=%u others=%u teams=[%s] types=[%s]",
                       census_nodes, census_players, census_soldiers,
                       census_others, teams, types);
                census_nodes = census_players = 0;
                census_soldiers = census_others = 0;
                census_n_teams = 0;
            }
            if (invis_wait_steps >= 90u) {
                /* No differing soldier team seen in 3 s: soldier updates
                 * may never reach this probe (it is the HumanPlayer
                 * update), so discovery cannot be a hard requirement.
                 * Retail sides are small ints with the player on 0 and
                 * guards on the next side; assume that side rather than
                 * staying visible forever. The census line above shows
                 * what was actually seen if this assumption is wrong. */
                invis_soldier_team = invis_player_team_current + 1;
                invis_soldier_team_known = 1;
                rt_log("cheat: invisibility no soldier node seen, "
                       "assuming soldiers' side team %d",
                       invis_soldier_team);
            }
        }
    } else if (invis_applied) {
        WR32(player + HUMAN_TEAM, (uint32_t)invis_player_team_saved);
        invis_applied = 0;
        invis_waiting_logged = 0;
        rt_log("cheat: invisibility restored player team %d",
               invis_player_team_saved);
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

static void note_soldier_team(uint32_t soldier)
{
    /* First live soldier while the cheat is on defines the side to join.
     * Read-only on the soldier; the only write is to the player's eTeam. */
    if (invis_soldier_team_known ||
        RD8(soldier + HUMAN_DEAD_BYTE) != 0u)
        return;
    /* Never latch a team before the player's own team is known: soldier
     * updates can run before the first player pass, and latching a
     * same-side (friendly / uninitialised) team would make the swap a
     * no-op that still logs "applied". */
    if (!invis_player_team_seen)
        return;
    /* Skip same-side soldiers (friendly patrols): joining their side would
     * change nothing. The first other-side soldier defines the enemy side. */
    {
        int32_t team = (int32_t)RD32(soldier + HUMAN_TEAM);
        /* Sanity bounds: retail sides are small ints. A wild value means
         * this node is not a Human with eTeam at +252; do not latch it. */
        if (team == invis_player_team_current || team < -8 || team > 64)
            return;
        invis_soldier_team = team;
    }
    invis_soldier_team_known = 1;
    rt_log("cheat: invisibility soldier team %d (soldier=%08x type=%u:%s)",
           invis_soldier_team, soldier, RD16(soldier + 0x1Cu),
           type_name(RD16(soldier + 0x1Cu)));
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
        !invisibility && !invisibility_was_on && !cigprop_enabled())
        return;
    node = RD32(sp + 4u);
    if (!node)
        return;
    cigprop_probe_node(node, is_player(node));

    /* One proof line per toggle-on that the probe itself is running and
     * how the first node routed: no "cheat: invisibility on" after this
     * means the player pass never ran (is_player/type resolution), and
     * no line at all means the probe hook or the toggle never fired. */
    static int probe_logged;
    if (!invisibility)
        probe_logged = 0;
    else if (!probe_logged) {
        probe_logged = 1;
        rt_log("cheat: invisibility probe node=%08x player=%d soldier=%d",
               node, is_player(node), is_soldier(node));
    }

    if (invisibility && !invis_soldier_team_known) {
        census_nodes++;
        if (is_player(node)) {
            census_players++;
        } else {
            uint32_t type = RD16(node + 0x1Cu);
            int32_t team = (int32_t)RD32(node + HUMAN_TEAM);
            int seen = 0;
            if (is_soldier(node))
                census_soldiers++;
            else
                census_others++;
            for (int i = 0; i < census_n_teams; i++)
                if (census_teams[i] == team)
                    seen = 1;
            if (!seen && census_n_teams < 8)
                census_teams[census_n_teams++] = team;
            seen = 0;
            for (int i = 0; i < census_n_types; i++)
                if (census_types[i] == type)
                    seen = 1;
            if (!seen && census_n_types < 8)
                census_types[census_n_types++] = type;
        }
    }

    if (is_player(node)) {
        apply_cheats(c, sp, node);
        /* Only a player pass may clear the toggle-off latch: if a soldier
         * update ran first after toggle-off, clearing it here would gate
         * out the player pass that restores the original team. */
        invisibility_was_on = invisibility;
    } else if (invisibility) {
        /* Any live non-player Human node with a differing, sane eTeam
         * qualifies as the soldiers' side. The HumanSoldier type check
         * is only a census preference now, not a hard gate: if the
         * guards' task type is named differently, gating on it meant
         * the team never latched and the cheat silently never applied. */
        note_soldier_team(node);
    }
}
