"""Add the port's "Cheats" screen and Customise Controls entries to the menus.

The port exposes its cheat toggles and touch-layout customiser through the
game's own menu widgets. This script edits the compiled menu scripts
(menusystem/*.qvm, via tools/qvm/qvm.py) to

  - add a "Cheats" screen (id 979) with the four cheat toggles (Infinite
    Health, Infinite Ammo, Infinite Ammo (no reload), All Weapons), whose
    Get/Set scripts are the Cheat_* functions the runtime registers
    (runtime/src/vita_menu.c);
  - add a "Cheats" entry to the main menu (screen 900) and to Configuration
    (screen 904) in mainmenu.qvm, and to the pause screen (900) in
    ingamemenu.qvm;
  - add "Customise Controls" and "Reset Controls" entries to Configuration
    and to the pause screen. Their Click scripts call the Customise_Open /
    Customise_Reset native functions (runtime/src/vita_menu.c): no new
    MenuScreen is involved -- Customise_Open enters the touch layer's
    drag-to-move mode over the menu behind it, and Customise_Reset restores
    the default button layout at once. Their text comes from the menu-text
    hook (vita_menu.c fixed titles), so no menusystem.res edit is needed;
  - strip any legacy "Vita" / "Vita Settings" entry and the old Vita screen
    (id 980) left by earlier builds, in the .qvm files and in
    menusystem.res. NOTE: the port settings that screen carried (aspect,
    touch aim, sensitivity, ...) then have no menu home; they remain
    registered in vita_menu.c but unreachable from the menus.

This mirrors the on-device patcher (runtime/src/igi_menu_patch.c), which is
what actually edits the menus on Android/Vita at start-up; this script is
the PC-side equivalent for preparing game data by hand. Keep the two in
sync: same screens, same entry labels, same Click scripts.

The cheat row titles are menu texts ("LOCAL:<lang>/Cheat_<key>") added to
every language's menusystem.res (tools/res/resfile.py), so they are
translated like the rest of the game.

The originals are kept as <file>.orig the first time; running again
rebuilds from them. The patch also migrates already-patched input (Vita-era
or current) without duplicating entries, so it is idempotent either way.

Usage:
  build_menu.py PC_DIR          # edit the menus and texts in PC_DIR
  build_menu.py PC_DIR --check  # validate only, write nothing (not even .orig)
"""
import argparse
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "res"))
sys.path.insert(0, os.path.join(HERE, "..", "qvm"))
import resfile  # noqa: E402
import qvm  # noqa: E402

CHEATS_SCREEN = 979   # id of the Cheats MenuScreen (clear of the game's 900..969)
LEGACY_VITA_SCREEN = 980   # old Vita screen: stripped, never added
# The menu VM drops the SET/MODIFY data script of the FIRST value widget it shows
# on a screen (its cached "this.<member>" binding is freed on first evaluation,
# FUN_004F1740 in IGI.exe), so that widget can neither apply a change nor be read
# at commit. To keep every real row working, the screen opens with one throwaway
# off-screen widget (CHEAT_SACRIFICE_WIDGET) that takes that hit; the real rows
# start at CHEAT_FIRST_WIDGET and are all "non-first", so their scripts behave normally.
CHEAT_SACRIFICE_WIDGET = 970
CHEAT_FIRST_WIDGET = 971  # cheat rows 971-976

# The Cheats rows (toggles only, and their script
# functions are Cheat_* -- runtime/src/vita_menu.c registers them from the
# same 0x402FF0 hook). `key` is the row-title text key
# (LOCAL:<lang>/Cheat_<key>). The English title is the fallback text.
CHEAT_ROWS = [
    ("toggle", "Health",       "Health",       "Infinite health"),
    ("toggle", "Ammo",         "Ammo",         "Infinite ammo"),
    ("toggle", "NoReload",     "NoReload",     "Infinite ammo (no reload)"),
    ("toggle", "Weapons",      "Weapons",      "All weapons"),
    ("toggle", "Invisibility", "Invisibility", "Invisibility"),
    ("toggle", "FreeCam",      "FreeCam",      "Free Cam"),
]

CHEAT_TITLES = {
    "Health":       {"english": "Infinite health",           "portuguese": "Vida infinita"},
    "Ammo":         {"english": "Infinite ammo",             "portuguese": "Muni\xe7\xE3o infinita"},
    "NoReload":     {"english": "Infinite ammo (no reload)", "portuguese": "Muni\xe7\xE3o infinita (sem recarregar)"},
    "Weapons":      {"english": "All weapons",               "portuguese": "Todas as armas"},
    "Invisibility": {"english": "Invisibility",              "portuguese": "Invisibilidade"},
    "FreeCam":      {"english": "Free Cam",                 "portuguese": "C\xe2mera livre"},
}
# The Cheats screen's own title (and its entry label on the Options screens);
# kept as "Cheats" in every language.
CHEAT_SCREEN_TITLE = {"english": "Cheats", "portuguese": "Cheats"}

LANGS = ("english", "french", "german", "italian", "spanish", "USA", "portuguese")


class Error(Exception):
    pass


# ---- qvm helpers ------------------------------------------------------------

I = qvm.Ident
S = qvm.Str


def menuframe(name, x, y, w, h, lineup, xsp, ysp, selectable, *kids):
    return qvm.Call("Task_New", [-1, S("MenuFrame"), S(name), S(""), x, y, w, h,
                                 lineup, xsp, ysp, I("TRUE" if selectable else "FALSE"), *kids])


def menutext(key, click="", font="font3.fnt", colour=2, sound=""):
    # MenuText(id, "MenuText", internalName, TextKey, Font, Colour, Click, Sound):
    # the text looked up in menusystem.res is the TextKey (arg index 3).
    return qvm.Call("Task_New", [-1, S("MenuText"), S(""), S(key), S(font), colour, S(click), S(sound)])


def row(kind, title_key, fn, wid, y, prefix="Cheat"):
    """A label + widget row (a selectable MenuFrame), matching the Controls rows.

    The game runs a widget's value-change script from different slots:
      - a ListBox runs its Modify Data Script (the last param) on every change
        (the select handler 0x41EC70 calls [obj+0xCE8]); its Set Data Script
        (0x41F140) only runs when the screen commits. The port applies and
        persists a setting the instant it changes, so Cheat_Set goes in Modify;
      - a ToggleBox has only Get and Set, and its Set Data Script (0x41E500)
        runs when the screen commits (there is no per-change slot), so Cheat_Set
        goes in Set and the screen's OK/escape commit (see vita_screen).
    `prefix` is the script-function family ("Cheat")."""
    label = menutext(title_key)
    if kind == "toggle":
        widget = qvm.Call("Task_New", [wid, S("ToggleBox"), S(""),
                                       S("%s_Get%s()" % (prefix, fn)), S("%s_Set%s(this.isOn)" % (prefix, fn))])
    else:
        widget = qvm.Call("Task_New", [wid, S("ListBox"), S(""), S("slide"), S("font1.fnt"), 150,
                                       S("%s_Fill%s()" % (prefix, fn)), S("%s_Get%s()" % (prefix, fn)),
                                       S(""), S("%s_Set%s(this.nActiveID)" % (prefix, fn))])
    return qvm.Call("Task_New", [-1, S("MenuFrame"), S(title_key), S(""), 95, y, 454, 25, 8, 40, 4,
                                 I("TRUE"), label, widget])


def commit_script(rows, first_widget, prefix="Cheat"):
    """The MenuScreen's Set Data Script (the commit slot, arg index 10), run when
    the screen is left with the TRUE transition (its OK button and On-Press-Escape).

    It calls every row's <prefix>_Set with the widget's current value, read straight
    off the widget (a ListBox's nActiveID / a ToggleBox's isOn, referenced by the
    widget's id like the stock screens' "ListBox_951.nActiveID"). This is the
    robust belt-and-suspenders apply: even if a row's per-change Modify script is
    skipped, leaving the screen re-applies and persists every row from its shown
    value. It references only the real rows (first_widget and up); referencing the
    cursed sacrifice widget here would abort the screen transition.

    The calls are chained with && like the stock "...RequestScreen(904, FALSE) &&
    Game_UpdateVolume()"; <prefix>_Set returns a truthy value (runtime/src/vita_menu.c)
    so the && does not short-circuit and every setter runs."""
    parts = []
    wid = first_widget
    for kind, _title_key, fn, _en in rows:
        if kind == "toggle":
            parts.append("%s_Set%s(ToggleBox_%d.isOn)" % (prefix, fn, wid))
        else:
            parts.append("%s_Set%s(ListBox_%d.nActiveID)" % (prefix, fn, wid))
        wid += 1
    return " && ".join(parts)


def sacrifice_frame(sacrifice_widget=CHEAT_SACRIFICE_WIDGET):
    """A throwaway off-screen ListBox (sacrifice_widget) placed as the screen's
    first value widget, so the VM's first-widget data-script drop lands on it and
    the real rows keep working (see CHEAT_SACRIFICE_WIDGET). It is a direct screen child
    at an off-screen position so it is laid out absolutely (not stacked with the
    rows) and never drawn; its scripts are empty, so it touches nothing."""
    widget = qvm.Call("Task_New", [sacrifice_widget, S("ListBox"), S(""), S("slide"), S("font1.fnt"),
                                   150, S(""), S(""), S(""), S("")])
    return menuframe("", 900, 900, 10, 10, 0, 4, 4, False, widget)


def cheats_screen(commit_action):
    """The Cheats MenuScreen (id 979): the cheat toggles."""
    sacrifice = sacrifice_frame(CHEAT_SACRIFICE_WIDGET)
    title = menuframe("", 95, 161, 455, 26, 0, 4, 4, False,
                      menutext("Cheats", "", "font3.fnt", 1))
    rows = []
    y = 189
    wid = CHEAT_FIRST_WIDGET
    for kind, title_key, fn, _en in CHEAT_ROWS:
        rows.append(row(kind, "Cheat_" + title_key, fn, wid, y, prefix="Cheat"))
        y += 27
        wid += 1
    rows_frame = menuframe("", 95, 185, 455, 26, 1, 4, 2, False, *rows)
    okcancel = menuframe("OK/Cancel", 555, 400, 80, 80, 1, 4, 4, False,
                         menutext("OK", commit_action, "font3.fnt", 2, "menu_ok"))
    return qvm.Call("Task_New", [CHEATS_SCREEN, S("MenuScreen"), S("Cheats"), S("mainmenu.pic"),
                                 100, 163, 540, 470, S(commit_action), S(""),
                                 S(commit_script(CHEAT_ROWS, CHEAT_FIRST_WIDGET, "Cheat")),
                                 sacrifice, title, rows_frame, okcancel])


def add_entry(rows_frame, click, label):
    """Add a MenuText row to an Options screen's list frame (idempotent).

    `label` is both the row's internal name and its text key: the menu-text
    hook (runtime/src/igi_controls.c -> vita_menu.c) serves the row's text
    for it, so no menusystem.res edit is needed. Idempotency is by the Click
    script, so re-running never duplicates a row; duplicate rows with the
    same click (left by a double-patched file) are collapsed to the first."""
    seen = False
    for kid in list(rows_frame.args):
        if isinstance(kid, qvm.Call) and len(kid.args) > 6 and kid.args[6] == click:
            if seen:
                rows_frame.args.remove(kid)
            seen = True
    if seen:
        return False
    # MenuText(id, "MenuText", textkey, fallback, font, colour, click, sound)
    entry = qvm.Call("Task_New", [-1, S("MenuText"), S(label), S(label), S("font3.fnt"), 2, S(click), S("")])
    rows_frame.args.append(entry)
    return True


def _is_menu_text(call):
    return isinstance(call, qvm.Call) and call.name == "Task_New" and len(call.args) > 1 and \
        call.args[1] in ("MenuText", "MenuTextConditional")


def _is_legacy_vita_entry(call):
    """A leftover row from an earlier build: labelled/keyed "Vita" or
    "Vita Settings", or opening the legacy Vita screen 980. MenuText args:
    2 internal name, 3 text key, 6 click script."""
    if not _is_menu_text(call):
        return False
    if len(call.args) > 3 and (call.args[2] in ("Vita", "Vita Settings") or
                               call.args[3] in ("Vita", "Vita Settings")):
        return True
    if len(call.args) > 6 and isinstance(call.args[6], str):
        return "RequestScreen(%d" % LEGACY_VITA_SCREEN in call.args[6] or \
            "PushScreen(%d" % LEGACY_VITA_SCREEN in call.args[6]
    return False


def _is_screen(call, sid):
    return isinstance(call, qvm.Call) and call.name == "Task_New" and call.args and \
        call.args[0] == sid and len(call.args) > 1 and call.args[1] == "MenuScreen"


def strip_legacy_vita(script):
    """Remove every legacy Vita entry and the Vita screen (980), wherever an
    earlier build put them. Returns how many nodes went."""
    removed = 0

    def visit(call):
        nonlocal removed
        for kid in list(call.args):
            if isinstance(kid, qvm.Call):
                if _is_legacy_vita_entry(kid) or _is_screen(kid, LEGACY_VITA_SCREEN):
                    call.args.remove(kid)
                    removed += 1
                else:
                    visit(kid)

    for st in script.statements:
        if isinstance(st, qvm.Call):
            visit(st)
    return removed


def count_entry(rows_frame, click):
    return sum(1 for kid in rows_frame.args
               if isinstance(kid, qvm.Call) and len(kid.args) > 6 and kid.args[6] == click)


CHEATS_PUSH_CLICK = "MenuManager_PushScreen(%d)\n" % CHEATS_SCREEN
CHEATS_REQUEST_CLICK = "MenuManager_RequestScreen(%d, FALSE)" % CHEATS_SCREEN
CUSTOMISE_CLICK = "Customise_Open()"
RESET_CLICK = "Customise_Reset()"


def verify(script, is_main, where):
    """Assert the wanted end state; raise Error naming the first gap."""
    if not cheats_screen_current(screen_of(script, CHEATS_SCREEN)):
        raise Error("%s: Cheats screen %d missing/stale after patch" % (where, CHEATS_SCREEN))
    if screen_of(script, LEGACY_VITA_SCREEN):
        raise Error("%s: legacy Vita screen %d still present" % (where, LEGACY_VITA_SCREEN))
    for st in script.statements:
        for c in qvm.walk(st):
            if _is_legacy_vita_entry(c):
                raise Error("%s: legacy Vita entry still present" % where)
    if is_main:
        main = screen_of(script, 900)
        if main is not None and count_entry(rows_frame_of(main), CHEATS_PUSH_CLICK) != 1:
            raise Error("%s: main menu Cheats entry missing/duplicated" % where)
        frame = rows_frame_of(screen_of(script, 904))
        want = (CHEATS_REQUEST_CLICK, CUSTOMISE_CLICK, RESET_CLICK)
    else:
        frame = rows_frame_of(screen_of(script, 900))
        want = (CHEATS_PUSH_CLICK, CUSTOMISE_CLICK, RESET_CLICK)
    for click in want:
        if count_entry(frame, click) != 1:
            raise Error("%s: entry %r missing/duplicated" % (where, click))


def screen_of(script, sid):
    for st in script.statements:
        for c in qvm.walk(st):
            if c.name == "Task_New" and c.args and c.args[0] == sid and \
                    len(c.args) > 1 and c.args[1] == "MenuScreen":
                return c
    return None


def manager_of(script):
    """The MenuManager call that owns the screens (top-level Task_New)."""
    for st in script.statements:
        if isinstance(st, qvm.Call) and st.name == "Task_New" and len(st.args) > 1 and st.args[1] == "MenuManager":
            return st
    raise Error("no MenuManager in script")


def rows_frame_of(screen):
    """The list frame of an Options screen: the MenuFrame with the row entries
    (the one with several MenuText kids that push/request screens)."""
    best = None
    for a in screen.args:
        if isinstance(a, qvm.Call) and a.name == "Task_New" and len(a.args) > 1 and a.args[1] == "MenuFrame":
            kids = [k for k in a.args if isinstance(k, qvm.Call) and k.name == "Task_New"
                    and len(k.args) > 1 and k.args[1] in ("MenuText", "MenuTextConditional")]
            if len(kids) >= 2:
                best = a
    if best is None:
        raise Error("no row frame in screen")
    return best



def _node_has_str(call, val):
    if isinstance(call, str):
        return call == val
    if not isinstance(call, qvm.Call):
        return False
    return any(_node_has_str(a, val) for a in call.args)


def cheats_screen_current(screen):
    """True if the Cheats screen carries every current row. A screen from
    an earlier build with fewer rows must be rebuilt, not kept, or new
    cheat rows never appear on existing installs (mirrors the C patcher)."""
    if screen is None:
        return False
    return all(_node_has_str(screen, "Cheat_Get%s()" % fn)
               for _kind, _key, fn, _en in CHEAT_ROWS)


def ensure_cheats_screen(script, commit_action):
    mgr = manager_of(script)
    for i, a in enumerate(mgr.args):
        if _is_screen(a, CHEATS_SCREEN):
            if not cheats_screen_current(a):
                mgr.args[i] = cheats_screen(commit_action)
            return
    mgr.args.append(cheats_screen(commit_action))


def patch_main_menu(script):
    """mainmenu.qvm: screen 900 Main Menu & screen 904 Configuration -> add Cheats, Customise Controls
    and Reset Controls; append screen 979."""
    strip_legacy_vita(script)
    main = screen_of(script, 900)
    if main is not None:
        add_entry(rows_frame_of(main), CHEATS_PUSH_CLICK, "Cheats")
    conf = screen_of(script, 904)
    if conf is None:
        raise Error("Configuration screen 904 not found in mainmenu.qvm")
    add_entry(rows_frame_of(conf), CHEATS_REQUEST_CLICK, "Cheats")
    add_entry(rows_frame_of(conf), CUSTOMISE_CLICK, "Customise Controls")
    add_entry(rows_frame_of(conf), RESET_CLICK, "Reset Controls")
    # TRUE: commit the widgets on leaving, so a ToggleBox's Set runs.
    ensure_cheats_screen(script, "MenuManager_RequestScreen(904, TRUE)")


def patch_ingame_menu(script):
    """ingamemenu.qvm: the pause screen 900 -> add Cheats, Customise Controls
    and Reset Controls; append screen 979."""
    pause = screen_of(script, 900)
    if pause is None:
        raise Error("pause screen 900 not found in ingamemenu.qvm")
    strip_legacy_vita(script)
    # Increase the pause menu background frame and list heights to fit the new rows
    if pause.args[7] == 410:
        pause.args[7] = 450
    rows_frame = rows_frame_of(pause)
    if rows_frame.args[7] == 200:
        rows_frame.args[7] = 250

    add_entry(rows_frame, CHEATS_PUSH_CLICK, "Cheats")
    add_entry(rows_frame, CUSTOMISE_CLICK, "Customise Controls")
    add_entry(rows_frame, RESET_CLICK, "Reset Controls")
    # TRUE: commit the widgets on leaving, so a ToggleBox's Set runs.
    ensure_cheats_screen(script, "MenuManager_PopScreen(TRUE)")


# ---- .res helpers (row titles) ---------------------------------------------

def add_titles(blob, lang):
    """Add the Cheat row titles/label to a menusystem.res; drop legacy Vita keys."""
    res = resfile.ResFile.parse(blob)
    prefix = None
    for name, c in res.resources():
        if c.tag == b"PATH":
            prefix = name
    if prefix is None:
        raise Error("no PATH resource in menusystem.res")

    # Drop legacy Vita texts (entry label, screen title, row titles) so no
    # Vita text survives in the shipped data either. Resources are NAME/CSTR
    # chunk pairs; remove both chunks of each match.
    keep = []
    chunks = res.chunks
    i = 0
    while i < len(chunks):
        if chunks[i].tag == b"NAME" and i + 1 < len(chunks) and chunks[i + 1].tag == b"CSTR":
            name = chunks[i].data.split(b"\0", 1)[0].decode(resfile.ENCODING)
            short = name.rsplit("/", 1)[-1]
            if short in ("Vita", "Vita Settings") or short.startswith("Vita_"):
                i += 2
                continue
        keep.append(chunks[i])
        i += 1
    res.chunks = keep

    wanted = {}
    for _kind, key, _fn, en in CHEAT_ROWS:
        wanted["Cheat_" + key] = CHEAT_TITLES[key].get(lang, CHEAT_TITLES[key]["english"])
    wanted["Cheats"] = CHEAT_SCREEN_TITLE.get(lang, CHEAT_SCREEN_TITLE["english"])

    for shortkey, text in wanted.items():
        full = "%s/%s" % (prefix, shortkey)
        for name, c in res.resources():
            if c.tag == b"CSTR" and name.lower() == full.lower():
                c.data = resfile.cstr(text)
                c.pad = None
                break
        else:
            at = len(res.chunks) - 2   # before the trailing PATH name/data
            res.chunks[at:at] = [resfile.Chunk(b"NAME", resfile.cstr(full)),
                                 resfile.Chunk(b"CSTR", resfile.cstr(text))]
    names = [name for name, c in res.resources() if c.tag == b"CSTR"]
    for name, c in res.resources():
        if c.tag == b"PATH":
            c.data = ";".join(names).encode(resfile.ENCODING) + b"\0"
            c.pad = None
    return res.build()


# ---- driver -----------------------------------------------------------------

def patch_qvm(path, patch, is_main, check=False):
    orig = path + ".orig"
    if os.path.exists(orig):
        script = qvm.read(orig)
    elif check:
        script = qvm.read(path)   # validate the live file; write nothing
    else:
        shutil.copyfile(path, orig)
        script = qvm.read(orig)
    patch(script)
    verify(script, is_main, os.path.basename(path))
    # Prune legacy Vita strings from the seeded string table too, so the
    # shipped bytes carry no Vita text at all. Safe: the encoder re-interns
    # any string a surviving node still references.
    def _legacy(text):
        return text in ("Vita", "Vita Settings") or text.startswith("Vita_") or \
            text.startswith(("Vita_Get", "Vita_Set", "Vita_Fill")) or \
            "RequestScreen(%d" % LEGACY_VITA_SCREEN in text or \
            "PushScreen(%d" % LEGACY_VITA_SCREEN in text
    script.strings = [t for t in script.strings if not _legacy(t)]
    data = qvm.build(script)
    # round-trip check, including the wanted end state on the decoded bytes
    again = qvm.parse(data)
    if qvm.build(again) != data:
        raise Error("%s: re-encode is not stable" % path)
    verify(again, is_main, os.path.basename(path))
    return data


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("pc", help="game data directory (the one with IGI.exe)")
    ap.add_argument("--check", action="store_true", help="validate only, write nothing")
    args = ap.parse_args(argv[1:])
    pc = args.pc
    ms = os.path.join(pc, "menusystem")
    if not os.path.exists(os.path.join(ms, "mainmenu.qvm")):
        raise Error("%s: no menusystem/mainmenu.qvm" % pc)

    main_data = patch_qvm(os.path.join(ms, "mainmenu.qvm"), patch_main_menu, True, args.check)
    ingame_data = patch_qvm(os.path.join(ms, "ingamemenu.qvm"), patch_ingame_menu, False, args.check)

    # The row titles live in each language's menusystem.res (keyed
    # LOCAL:<lang>/Cheat_...); that is where the menu system resolves menu text.
    res_out = {}
    for lang in LANGS:
        path = os.path.join(pc, "language", lang, "menusystem.res")
        if os.path.exists(path):
            with open(path, "rb") as f:
                res_out[path] = add_titles(f.read(), lang)
    if not res_out:
        raise Error("no language/<lang>/menusystem.res found")

    if args.check:
        print("menu OK: Cheats + Customise Controls + Reset Controls present, "
              "no Vita entry/screen (%d res files)" % len(res_out))
        return 0

    with open(os.path.join(ms, "mainmenu.qvm"), "wb") as f:
        f.write(main_data)
    with open(os.path.join(ms, "ingamemenu.qvm"), "wb") as f:
        f.write(ingame_data)
    for path, data in res_out.items():
        with open(path, "wb") as f:
            f.write(data)
    print("added Cheats/Customise Controls/Reset Controls and removed any Vita entry "
          "in mainmenu.qvm and ingamemenu.qvm (%d res files)" % len(res_out))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv))
    except Error as e:
        print("error: %s" % e, file=sys.stderr)
        sys.exit(1)
