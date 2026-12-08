#!/usr/bin/env python3
"""Synthetic-fixture tests for build_menu.py (no retail game data).

Builds minimal mainmenu.qvm / ingamemenu.qvm / menusystem.res files from
the script's own data model (tools/qvm/qvm.py, tools/res/resfile.py) and
checks the patch on:
  1. fresh retail-shaped data,
  2. already-patched data carrying a legacy "Vita" entry, the Vita screen
     980, a "Vita Settings" row inside Cheats and a duplicated Cheats row
     (with the patched file also serving as .orig, the worst case),
  3. a second run (byte-identical, no duplicates),
  4. --check (writes nothing, not even .orig).

Run: python3 tools/vita_menu/test_build_menu.py
"""
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "res"))
sys.path.insert(0, os.path.join(HERE, "..", "qvm"))
sys.path.insert(0, HERE)
import build_menu  # noqa: E402
import qvm  # noqa: E402
import resfile  # noqa: E402

S = qvm.Str
I = qvm.Ident


def entry(label, click):
    return qvm.Call("Task_New", [-1, S("MenuText"), S(label), S(label),
                                 S("font3.fnt"), 2, S(click), S("")])


def frame(h, *kids):
    return qvm.Call("Task_New", [-1, S("MenuFrame"), S(""), S(""), 95, 185, 455, h,
                                 1, 4, 2, I("FALSE"), *kids])


def screen(sid, name, h, *kids):
    return qvm.Call("Task_New", [sid, S("MenuScreen"), S(name), S("mainmenu.pic"),
                                 100, 163, 540, h, S(""), S(""), S(""), *kids])


def manager(*screens):
    return qvm.Script([qvm.Call("Task_New", [-1, S("MenuManager"), *screens])], [], [])


def retail_main():
    main = screen(900, "Main Menu", 470, frame(200,
                  entry("New Game", "MenuManager_RequestScreen(901, FALSE)"),
                  entry("Configuration", "MenuManager_RequestScreen(904, FALSE)"),
                  entry("Quit", "Game_Quit()")))
    conf = screen(904, "Configuration", 470, frame(200,
                  entry("Video", "MenuManager_RequestScreen(905, FALSE)"),
                  entry("Audio", "MenuManager_RequestScreen(906, FALSE)"),
                  entry("Controls", "MenuManager_RequestScreen(907, FALSE)")))
    return manager(main, conf)


def retail_ingame():
    pause = screen(900, "Pause", 410, frame(200,
                   entry("Resume", "MenuManager_PopScreen(FALSE)"),
                   entry("Configuration", "MenuManager_PushScreen(904)\n"),
                   entry("Quit", "Game_Quit()")))
    return manager(pause)


def vita_patched_main():
    """What an earlier build left: Vita entry on Configuration, screen 980,
    Cheats 979 with a Vita Settings row, duplicated Cheats entry."""
    script = retail_main()
    conf_frame = build_menu.rows_frame_of(build_menu.screen_of(script, 904))
    conf_frame.args.append(entry("Vita", "MenuManager_RequestScreen(980, FALSE)"))
    conf_frame.args.append(entry("Cheats", build_menu.CHEATS_REQUEST_CLICK))
    conf_frame.args.append(entry("Cheats", build_menu.CHEATS_REQUEST_CLICK))  # duplicate
    mgr = build_menu.manager_of(script)
    cheats = build_menu.cheats_screen("MenuManager_RequestScreen(904, TRUE)")
    cheats.args.append(frame(26, entry("Vita Settings",
                                       "MenuManager_RequestScreen(980, TRUE)"),
                             entry("OK", "MenuManager_RequestScreen(904, TRUE)")))
    mgr.args.append(cheats)
    mgr.args.append(screen(980, "Vita Settings", 470,
                           frame(200, entry("Vita_Aspect", "Vita_SetAspect(1)"),
                                 entry("OK", "MenuManager_RequestScreen(904, TRUE)"))))
    return script


def vita_patched_ingame():
    script = retail_ingame()
    pause_frame = build_menu.rows_frame_of(build_menu.screen_of(script, 900))
    pause_frame.args.append(entry("Vita", "MenuManager_PushScreen(980)\n"))
    mgr = build_menu.manager_of(script)
    mgr.args.append(screen(980, "Vita Settings", 470,
                           frame(200, entry("Vita_Aspect", "Vita_SetAspect(1)"),
                                 entry("OK", "MenuManager_PopScreen(TRUE)"))))
    return script


def make_res(extra=()):
    chunks = []
    names = []
    for short, text in [("NewGame", "New Game")] + list(extra):
        full = "LOCAL:english/" + short
        names.append(full)
        chunks += [resfile.Chunk(b"NAME", resfile.cstr(full)),
                   resfile.Chunk(b"CSTR", resfile.cstr(text))]
    chunks += [resfile.Chunk(b"NAME", resfile.cstr("LOCAL:english")),
               resfile.Chunk(b"PATH", ";".join(names).encode() + b"\0")]
    return resfile.ResFile(chunks).build()


def write_pc(root, main_script, ingame_script, res_blob, orig_is_patched=False):
    ms = os.path.join(root, "menusystem")
    lang = os.path.join(root, "language", "english")
    os.makedirs(ms)
    os.makedirs(lang)
    for name, script in (("mainmenu.qvm", main_script), ("ingamemenu.qvm", ingame_script)):
        data = qvm.build(script)
        with open(os.path.join(ms, name), "wb") as f:
            f.write(data)
        if orig_is_patched:
            with open(os.path.join(ms, name + ".orig"), "wb") as f:
                f.write(data)
    with open(os.path.join(lang, "menusystem.res"), "wb") as f:
        f.write(res_blob)


def run_tool(root, *extra):
    return subprocess.run([sys.executable, os.path.join(HERE, "build_menu.py"), root, *extra],
                          capture_output=True, text=True)


def hashes(root):
    out = {}
    for dirpath, _dirs, files in os.walk(root):
        for name in files:
            path = os.path.join(dirpath, name)
            with open(path, "rb") as f:
                out[os.path.relpath(path, root)] = hashlib.sha256(f.read()).hexdigest()
    return out


def assert_patched(root):
    for name, is_main in (("mainmenu.qvm", True), ("ingamemenu.qvm", False)):
        path = os.path.join(root, "menusystem", name)
        with open(path, "rb") as f:
            blob = f.read()
        assert b"Vita" not in blob, "%s still carries Vita bytes" % name
        script = qvm.parse(blob)
        build_menu.verify(script, is_main, name)  # Cheats/Customise/Reset, no Vita
        cheats = build_menu.screen_of(script, build_menu.CHEATS_SCREEN)
        clicks = [c.args[6] for st in script.statements for c in qvm.walk(st)
                  if build_menu._is_menu_text(c) and len(c.args) > 6]
        for want in ("Customise_Open()", "Customise_Reset()"):
            assert clicks.count(want) == 1, (name, want, clicks)
        assert cheats is not None
    with open(os.path.join(root, "language", "english", "menusystem.res"), "rb") as f:
        res = resfile.ResFile.parse(f.read())
    keys = [name.rsplit("/", 1)[-1] for name, c in res.resources() if c.tag == b"CSTR"]
    assert "Cheats" in keys and "Cheat_Health" in keys, keys
    assert not any(k == "Vita" or k == "Vita Settings" or k.startswith("Vita_")
                   for k in keys), keys


def main():
    tmp = tempfile.mkdtemp(prefix="build_menu_test_")
    try:
        # 1. fresh retail-shaped data
        root = os.path.join(tmp, "fresh")
        write_pc(root, retail_main(), retail_ingame(), make_res())
        r = run_tool(root)
        assert r.returncode == 0, r.stderr
        assert_patched(root)
        print("fresh retail: OK")

        # 2. already Vita-patched data, patched file also as .orig
        root = os.path.join(tmp, "patched")
        write_pc(root, vita_patched_main(), vita_patched_ingame(),
                 make_res([("Vita", "Vita"), ("Vita Settings", "Vita Settings"),
                           ("Vita_Aspect", "Aspect ratio")]),
                 orig_is_patched=True)
        r = run_tool(root)
        assert r.returncode == 0, r.stderr
        assert_patched(root)
        print("already Vita-patched (incl. .orig): OK")

        # 3. second run is byte-identical (idempotent, no duplicates)
        before = hashes(root)
        r = run_tool(root)
        assert r.returncode == 0, r.stderr
        assert hashes(root) == before, "second run changed files"
        assert_patched(root)
        print("second run idempotent: OK")

        # 4. --check writes nothing, not even .orig
        root = os.path.join(tmp, "check")
        write_pc(root, retail_main(), retail_ingame(), make_res())
        before = hashes(root)
        r = run_tool(root, "--check")
        assert r.returncode == 0, r.stderr
        assert "no Vita" in r.stdout, r.stdout
        assert hashes(root) == before, "--check wrote files"
        print("--check writes nothing: OK")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print("all build_menu fixture tests passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
