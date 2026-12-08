#!/usr/bin/env python3
"""Add the port's "Vita" options screen and "Cheats" screen to the game's menus.

The port exposes its run-time settings (shim/src/vita_settings.c) through the
game's own menu widgets. This script edits the compiled menu scripts
(menusystem/*.qvm, via tools/qvm/qvm.py) to

  - add a new MenuScreen (id 980) built from the game's ToggleBox and ListBox
    widgets, one row per setting, whose Get/Set/Fill scripts are the Vita_*
    script functions the runtime registers (runtime/src/vita_menu.c);
  - add a "Cheats" screen (id 979) with the four cheat toggles (Infinite
    Health, Infinite Ammo, Infinite Ammo (no reload), All Weapons), whose
    Get/Set scripts are the Cheat_* functions the runtime registers the same
    way, plus a "Vita Settings" row at the bottom that opens screen 980 -- so
    the Vita settings stay reachable one tap deeper and are never deleted;
  - replace the "Vita" entry on the Options/Configuration screen with a
    "Cheats" entry that opens screen 979, in both mainmenu.qvm (main menu)
    and ingamemenu.qvm (pause menu).
  - add "Customise Controls" and "Reset Controls" entries to the same two
    screens. Their Click scripts call the Customise_Open / Customise_Reset
    native functions (runtime/src/vita_menu.c): no new MenuScreen is involved
    -- Customise_Open enters the touch layer's drag-to-move mode over the menu
    behind it, and Customise_Reset restores the default button layout at once.
    Their text comes from the menu-text hook (vita_menu.c fixed titles), so no
    menusystem.res edit is needed for them.

The row titles are menu texts ("LOCAL:<lang>/Vita_<key>") added to every
language's menusystem.res (tools/res/resfile.py), so they are translated like
the rest of the game; the ListBox value labels come from the runtime (English
short labels such as 16:9 / Drag / Zoom / x1.0).

The originals are kept as <file>.orig the first time; running again rebuilds
from them, so the script is idempotent.

Usage:
  build_menu.py PC_DIR          # edit the menus and texts in PC_DIR
  build_menu.py PC_DIR --check  # validate only, write nothing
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

VITA_SCREEN = 980   # id of the new MenuScreen (clear of the game's 900..969)
CHEATS_SCREEN = 979   # id of the Cheats MenuScreen (likewise clear; below 980)
# The menu VM drops the SET/MODIFY data script of the FIRST value widget it shows
# on a screen (its cached "this.<member>" binding is freed on first evaluation,
# FUN_004F1740 in IGI.exe), so that widget can neither apply a change nor be read
# at commit. To keep every real row working, the screen opens with one throwaway
# off-screen widget (SACRIFICE_WIDGET) that takes that hit; the real rows start at
# FIRST_WIDGET and are all "non-first", so their scripts behave normally.
SACRIFICE_WIDGET = 980
FIRST_WIDGET = 981  # first real widget id (each row uses one)
# The Cheats screen has its own sacrifice widget and row ids, clear of the
# Vita screen's 980/981+ and of each other.
CHEAT_SACRIFICE_WIDGET = 970
CHEAT_FIRST_WIDGET = 971  # cheat rows 971-974

# One row per setting, in screen order. kind: "toggle" or "list". `key` is the
# row-title text key (LOCAL:<lang>/Vita_<key>); `fn` names the Vita_* script
# functions (runtime/src/vita_menu.c). The English title is the fallback text.
ROWS = [
    ("list",   "Aspect",       "Aspect",       "Aspect ratio"),
    ("list",   "TouchAim",     "TouchAim",     "Touch aim"),
    ("toggle", "Buttons",      "Buttons",      "On-screen buttons"),
    ("list",   "Rear",         "Rear",         "Rear touchpad"),
    ("toggle", "FrontTouch",   "FrontTouch",   "Front touch"),
    ("list",   "Sensitivity",  "Sensitivity",  "Look sensitivity"),
    ("toggle", "Overlay",      "Overlay",      "Performance overlay"),
    ("toggle", "UpdateCheck",  "UpdateCheck",  "Check for updates"),
]

# Row-title translations (cp1252). English is the key's fallback; other
# languages fall back to English when absent here.
TITLES = {
    "Aspect":      {"english": "Aspect ratio",        "portuguese": "Propor\xe7\xe3o"},
    "TouchAim":    {"english": "Touch aim",           "portuguese": "Mira por toque"},
    "Buttons":     {"english": "On-screen buttons",   "portuguese": "Bot\xf5es na tela"},
    "Rear":        {"english": "Rear touchpad",       "portuguese": "Touch traseiro"},
    "FrontTouch":  {"english": "Front touch",         "portuguese": "Toque frontal"},
    "Sensitivity": {"english": "Look sensitivity",    "portuguese": "Sensib. da mira"},
    "Overlay":     {"english": "Performance overlay", "portuguese": "Painel de desemp."},
    "UpdateCheck": {"english": "Check for updates",   "portuguese": "Buscar atualiz."},
}
# The screen's own title.
SCREEN_TITLE = {"english": "Vita Settings", "portuguese": "Ajustes do Vita"}

# The Cheats rows (same shape as ROWS, but toggles only, and their script
# functions are Cheat_* -- runtime/src/vita_menu.c registers them from the
# same 0x402FF0 hook). `key` is the row-title text key
# (LOCAL:<lang>/Cheat_<key>). The English title is the fallback text.
CHEAT_ROWS = [
    ("toggle", "Health",   "Health",   "Infinite health"),
    ("toggle", "Ammo",     "Ammo",     "Infinite ammo"),
    ("toggle", "NoReload", "NoReload", "Infinite ammo (no reload)"),
    ("toggle", "Weapons",  "Weapons",  "All weapons"),
]

CHEAT_TITLES = {
    "Health":   {"english": "Infinite health",           "portuguese": "Vida infinita"},
    "Ammo":     {"english": "Infinite ammo",             "portuguese": "Muni\xe7\xe3o infinita"},
    "NoReload": {"english": "Infinite ammo (no reload)", "portuguese": "Muni\xe7\xe3o infinita (sem recarregar)"},
    "Weapons":  {"english": "All weapons",               "portuguese": "Todas as armas"},
}
# The Cheats screen's own title (and its entry label on the Options screens);
# kept as "Cheats" in every language, like the "Vita" entry.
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


def row(kind, title_key, fn, wid, y, prefix="Vita"):
    """A label + widget row (a selectable MenuFrame), matching the Controls rows.

    The game runs a widget's value-change script from different slots:
      - a ListBox runs its Modify Data Script (the last param) on every change
        (the select handler 0x41EC70 calls [obj+0xCE8]); its Set Data Script
        (0x41F140) only runs when the screen commits. The port applies and
        persists a setting the instant it changes, so Vita_Set goes in Modify;
      - a ToggleBox has only Get and Set, and its Set Data Script (0x41E500)
        runs when the screen commits (there is no per-change slot), so Vita_Set
        goes in Set and the screen's OK/escape commit (see vita_screen).
    `prefix` is the script-function family ("Vita" or "Cheat")."""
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


def commit_script(rows=ROWS, first_widget=FIRST_WIDGET, prefix="Vita"):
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


def sacrifice_frame(sacrifice_widget=SACRIFICE_WIDGET):
    """A throwaway off-screen ListBox (sacrifice_widget) placed as the screen's
    first value widget, so the VM's first-widget data-script drop lands on it and
    the real rows keep working (see SACRIFICE_WIDGET). It is a direct screen child
    at an off-screen position so it is laid out absolutely (not stacked with the
    rows) and never drawn; its scripts are empty, so it touches nothing."""
    widget = qvm.Call("Task_New", [sacrifice_widget, S("ListBox"), S(""), S("slide"), S("font1.fnt"),
                                   150, S(""), S(""), S(""), S("")])
    return menuframe("", 900, 900, 10, 10, 0, 4, 4, False, widget)


def vita_screen(commit_action):
    """The MenuScreen with every setting row.

    `commit_action` leaves the screen committing the widgets (the TRUE variant
    of the game's screen transitions), so the screen's Set Data Script runs; it
    is used both for the OK button and for On Press Escape (Circle), so a change
    is kept whichever way the player leaves, like a console settings screen.

    The Set Data Script (commit_script(), the MenuScreen's arg index 10) applies
    and persists every row on leaving, so a change is kept even when a row's
    per-change Modify script was skipped. The first screen child is an off-screen
    sacrifice widget (sacrifice_frame()) that absorbs the VM's first-widget data-
    script drop, so every real row applies both on change and on commit."""
    sacrifice = sacrifice_frame()
    title = menuframe("", 95, 161, 455, 26, 0, 4, 4, False,
                      menutext("Vita Settings", "", "font3.fnt", 1))
    rows = []
    y = 189
    wid = FIRST_WIDGET
    for kind, title_key, fn, _en in ROWS:
        rows.append(row(kind, "Vita_" + title_key, fn, wid, y))
        y += 27
        wid += 1
    rows_frame = menuframe("", 95, 185, 455, 26, 1, 4, 2, False, *rows)
    okcancel = menuframe("OK/Cancel", 555, 400, 80, 80, 1, 4, 4, False,
                         menutext("OK", commit_action, "font3.fnt", 2, "menu_ok"))
    return qvm.Call("Task_New", [VITA_SCREEN, S("MenuScreen"), S("Vita Settings"), S("mainmenu.pic"),
                                 100, 163, 540, 470, S(commit_action), S(""), S(commit_script()),
                                 sacrifice, title, rows_frame, okcancel])


def cheats_screen(commit_action, vita_click):
    """The Cheats MenuScreen (id 979): the four cheat toggles, then a
    "Vita Settings" row at the bottom that opens the Vita screen (980).

    `commit_action` leaves the screen committing the widgets (the TRUE variant
    of the game's screen transitions), so the screen's Set Data Script runs;
    it is used both for the OK button and for On Press Escape (Circle), so a
    change is kept whichever way the player leaves, like a console settings
    screen. A ToggleBox has no per-change slot -- its Set runs ONLY at commit
    -- so flipping a cheat and leaving without committing (FALSE transition)
    would silently drop it; every way out of this screen commits.

    `vita_click` opens the Vita screen. On the main menu it is
    RequestScreen(980, TRUE), which commits the cheat toggles before leaving;
    in-game it is PushScreen(980), and the toggles commit when the Cheats
    screen is finally popped with TRUE. The Vita screen is therefore still
    reachable one tap deeper, and no Vita setting is lost."""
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
    # The Vita settings live one tap deeper: a plain entry row below the
    # toggles, styled like the "Vita" entry on the Options screens.
    rows.append(menutext("Vita Settings", vita_click, "font3.fnt", 2))
    rows_frame = menuframe("", 95, 185, 455, 26, 1, 4, 2, False, *rows)
    okcancel = menuframe("OK/Cancel", 555, 400, 80, 80, 1, 4, 4, False,
                         menutext("OK", commit_action, "font3.fnt", 2, "menu_ok"))
    return qvm.Call("Task_New", [CHEATS_SCREEN, S("MenuScreen"), S("Cheats"), S("mainmenu.pic"),
                                 100, 163, 540, 470, S(commit_action), S(""),
                                 S(commit_script(CHEAT_ROWS, CHEAT_FIRST_WIDGET, "Cheat")),
                                 sacrifice, title, rows_frame, okcancel])


def add_entry(rows_frame, click, label="Vita"):
    """Add a MenuText row to an Options screen's list frame (idempotent).

    `label` is both the row's internal name and its text key: the menu-text
    hook (runtime/src/igi_controls.c -> vita_menu.c) serves the row's text
    for it, so no menusystem.res edit is needed. Idempotency is by the Click
    script, so re-running never duplicates a row."""
    for kid in rows_frame.args:
        if isinstance(kid, qvm.Call) and len(kid.args) > 6 and kid.args[6] == click:
            return False
    # MenuText(id, "MenuText", textkey, fallback, font, colour, click, sound)
    entry = qvm.Call("Task_New", [-1, S("MenuText"), S(label), S(label), S("font3.fnt"), 2, S(click), S("")])
    rows_frame.args.append(entry)
    return True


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


def patch_main_menu(script):
    """mainmenu.qvm: screen 900 Main Menu & screen 904 Configuration -> add Cheats, Customise Controls
    and Reset Controls; append screens 979 + 980."""
    main = screen_of(script, 900)
    if main is not None:
        add_entry(rows_frame_of(main), "MenuManager_PushScreen(%d)\n" % CHEATS_SCREEN, "Cheats")
    conf = screen_of(script, 904)
    if conf is None:
        raise Error("Configuration screen 904 not found in mainmenu.qvm")
    # The "Vita" entry is replaced by "Cheats"; the Vita screen stays, reached
    # from the Cheats screen's "Vita Settings" row.
    add_entry(rows_frame_of(conf), "MenuManager_RequestScreen(%d, FALSE)" % CHEATS_SCREEN, "Cheats")
    # Customise Controls opens the touch-layer drag mode over the menu behind
    # it (no screen change); Reset Controls restores the default layout.
    add_entry(rows_frame_of(conf), "Customise_Open()", "Customise Controls")
    add_entry(rows_frame_of(conf), "Customise_Reset()", "Reset Controls")
    mgr = manager_of(script)
    if not screen_of(script, CHEATS_SCREEN):
        # TRUE: commit the widgets on leaving, so a ToggleBox's Set runs.
        mgr.args.append(cheats_screen("MenuManager_RequestScreen(904, TRUE)",
                                      "MenuManager_RequestScreen(%d, TRUE)" % VITA_SCREEN))
    if not screen_of(script, VITA_SCREEN):
        # TRUE: commit the widgets on leaving, so a ToggleBox's Set runs.
        mgr.args.append(vita_screen("MenuManager_RequestScreen(904, TRUE)"))


def patch_ingame_menu(script):
    """ingamemenu.qvm: the pause screen 900 -> add Cheats, Customise Controls
    and Reset Controls; append screens 979 + 980."""
    pause = screen_of(script, 900)
    if pause is None:
        raise Error("pause screen 900 not found in ingamemenu.qvm")
    # Increase the pause menu background frame and list heights to fit the new rows
    if pause.args[7] == 410:
        pause.args[7] = 450
    rows_frame = rows_frame_of(pause)
    if rows_frame.args[7] == 200:
        rows_frame.args[7] = 250

    add_entry(rows_frame, "MenuManager_PushScreen(%d)\n" % CHEATS_SCREEN, "Cheats")
    add_entry(rows_frame, "Customise_Open()", "Customise Controls")
    add_entry(rows_frame, "Customise_Reset()", "Reset Controls")
    mgr = manager_of(script)
    if not screen_of(script, CHEATS_SCREEN):
        # TRUE: commit the widgets on leaving, so a ToggleBox's Set runs.
        mgr.args.append(cheats_screen("MenuManager_PopScreen(TRUE)",
                                      "MenuManager_PushScreen(%d)\n" % VITA_SCREEN))
    if not screen_of(script, VITA_SCREEN):
        # TRUE: commit the widgets on leaving, so a ToggleBox's Set runs.
        mgr.args.append(vita_screen("MenuManager_PopScreen(TRUE)"))


# ---- .res helpers (row titles) ---------------------------------------------

def add_titles(blob, lang):
    """Add the Vita and Cheat row titles and the Vita/Cheats entry labels to a menusystem.res."""
    res = resfile.ResFile.parse(blob)
    prefix = None
    for name, c in res.resources():
        if c.tag == b"PATH":
            prefix = name
    if prefix is None:
        raise Error("no PATH resource in menusystem.res")

    wanted = {}
    for _kind, key, _fn, en in ROWS:
        wanted["Vita_" + key] = TITLES[key].get(lang, TITLES[key]["english"])
    wanted["Vita"] = {"portuguese": "Vita"}.get(lang, "Vita")
    wanted["Vita Settings"] = SCREEN_TITLE.get(lang, SCREEN_TITLE["english"])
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

def patch_qvm(path, patch):
    orig = path + ".orig"
    if not os.path.exists(orig):
        shutil.copyfile(path, orig)
    script = qvm.read(orig)
    patch(script)
    data = qvm.build(script)
    # round-trip check
    again = qvm.build(qvm.parse(data))
    if again != data:
        raise Error("%s: re-encode is not stable" % path)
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

    main_data = patch_qvm(os.path.join(ms, "mainmenu.qvm"), patch_main_menu)
    ingame_data = patch_qvm(os.path.join(ms, "ingamemenu.qvm"), patch_ingame_menu)

    # The row titles live in each language's menusystem.res (keyed
    # LOCAL:<lang>/Vita_...); that is where the menu system resolves menu text.
    res_out = {}
    for lang in LANGS:
        path = os.path.join(pc, "language", lang, "menusystem.res")
        if os.path.exists(path):
            with open(path, "rb") as f:
                res_out[path] = add_titles(f.read(), lang)
    if not res_out:
        raise Error("no language/<lang>/menusystem.res found")

    if args.check:
        print("menu OK (%d res files)" % len(res_out))
        return 0

    with open(os.path.join(ms, "mainmenu.qvm"), "wb") as f:
        f.write(main_data)
    with open(os.path.join(ms, "ingamemenu.qvm"), "wb") as f:
        f.write(ingame_data)
    for path, data in res_out.items():
        with open(path, "wb") as f:
            f.write(data)
    print("added the Vita options screen and the Cheats screen to mainmenu.qvm and ingamemenu.qvm (%d res files)" % len(res_out))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv))
    except Error as e:
        print("error: %s" % e, file=sys.stderr)
        sys.exit(1)
