import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

PLAN = "skills_128"
RESULTS = []


def check(ok, text):
    RESULTS.append((bool(ok), text))
    print(("PASS " if ok else "FAIL ") + text, flush=True)


def outside():
    repo = Path(__file__).resolve().parents[4]
    tmp = Path(tempfile.mkdtemp(prefix="planner_undo_test_"))
    shutil.copytree(repo / "scripts" / "field_tool", tmp / "scripts" / "field_tool",
                    ignore=shutil.ignore_patterns("__pycache__", "settings"))
    for d in ("src", "include"):
        shutil.copytree(repo / d, tmp / d)
    print(f"scratch copy: {tmp}", flush=True)
    me = tmp / "scripts" / "field_tool" / "app" / "planner" / "undo_selftest.py"
    code = subprocess.call([sys.executable, str(me), "--inside"] + sys.argv[1:],
                           env=dict(os.environ, QT_QPA_PLATFORM="offscreen"))
    if "--keep" not in sys.argv:
        shutil.rmtree(tmp, ignore_errors=True)
    return code


def inside():
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    from PySide6.QtWidgets import QApplication, QPlainTextEdit
    from app.main_window import MainWindow
    from app.planner import helpers, store
    from app.planner.plan import Branch, Step

    app = QApplication(sys.argv)
    w = MainWindow()
    w.resize(1600, 1000)
    w.show()
    w._set_planner_visible(True)
    pl = w.planner
    pl._poll.stop()
    pl.open_plan(PLAN)
    app.processEvents()

    cpp, h = store.cpp_path(PLAN), store.h_path(PLAN)
    routines = store.cfg.EXPORT_SRC_DIR / "routines.cpp"
    files = (cpp, h, routines)

    def state():
        return tuple(p.read_bytes() if p.exists() else None for p in files)

    def handles():
        return [k for k in w.plan_overlay.handles if k[0] == "helper_point"]

    def drag(key, dx, dy):
        sim = pl.sim.by_path[key[1]]
        pts = helpers.point_handles(pl.plan.get(key[1]).params["text"])
        x, y = (pts[key[2]].brake[:2] if getattr(pts[key[2]], "brake", None)
                else (pts[key[2]].params["x"], pts[key[2]].params["y"]))
        pl.begin_drag(key)
        for k in range(1, 6):
            pl.drag(key, x + dx * k / 5, y + dy * k / 5, False)
        pl.end_drag()
        app.processEvents()

    def top_helper(name):
        return next(i for i, it in enumerate(pl.plan.items)
                    if isinstance(it, Step) and it.type == "helper" and name in it.params["text"])

    original = state()
    hist = pl._hist()
    states, labels = [original], []

    def did(label):
        states.append(state())
        labels.append(label)

    keys = handles()
    check(keys, f"helper handles found: {len(keys)}")
    branch_key = next((k for k in keys if isinstance(pl.plan.items[k[1][0]], Branch)), keys[0])
    drag(branch_key, 1.0, -0.5)
    did("drag a helper point inside the if branch (rewrites routines.cpp)")
    check(len(hist.undo) == 1, "one drag = one undo step")
    check(states[-1][2] != original[2] and states[-1][0] == original[0], "drag changed routines.cpp only")

    pl.begin_drag(("start",))
    pl.drag(("start",), pl.plan.start_x + 1, pl.plan.start_y, False)
    pl.drag(("start",), pl.plan.start_x + 2, pl.plan.start_y, False)
    pl.end_drag()
    did("drag the plan start pose")

    i = top_helper("go_to_first_goal(")
    for text in ("u", "un", "undo test"):
        pl.set_item_field((i,), "note", text)
    did("edit a step (note typed in 3 keystrokes)")
    check(len(hist.undo) == 3, "3 keystrokes in one field = one undo step")

    pl.set_plan_field("time_limit", 59.0)
    did("change a plan setting (time limit)")

    pl.select((top_helper("flip_toggle"),))
    pl.delete_selected()
    did("delete a step")

    pl.select((top_helper("go_to_second_cone("),))
    pl.move_selected(-1)
    did("move a step up (reorder)")

    pl.select((top_helper("go_to_first_cone("),))
    pl.duplicate_selected()
    did("duplicate a step")

    pl.select((top_helper("go_to_first_cone("),))
    pl.toggle_group()
    did("wrap a step in a Sequence")

    check(len(hist.undo) == len(labels), f"{len(labels)} edits -> {len(hist.undo)} undo steps")
    edited = state()

    for k in range(len(labels) - 1, -1, -1):
        pl.undo()
        check(state() == states[k], f"undo '{labels[k]}' -> files byte-identical to before it")
    check(state() == original, "after undoing everything: skills_128.cpp, .h and routines.cpp byte-identical to the originals")
    for k in range(len(labels)):
        pl.redo()
        check(state() == states[k + 1], f"redo '{labels[k]}' -> files match the edited state")
    check(state() == edited, "after redoing everything: files match the fully edited state")
    while pl.undo():
        pass
    check(state() == original, "undone again back to the originals")

    for n in range(30):
        pl.select((top_helper("go_to_second_cone("),))
        pl.move_selected(-1 if n % 2 == 0 else 1)
    pl.set_plan_field("time_limit", 58.0)
    for n in range(30):
        pl.select((top_helper("go_to_second_cone("),))
        pl.move_selected(-1 if n % 2 == 0 else 1)
    check(len(pl._hist().undo) == 61, f"61 edits kept ({len(pl._hist().undo)} undo steps)")
    other = next(p for p in store.list_plans() if p != PLAN)
    pl.open_plan(other)
    pl.open_plan(PLAN)
    check(len(pl._hist().undo) == 61, f"history kept after switching to {other} and back")
    while pl.undo():
        pass
    check(state() == original, "61 undos -> originals")
    pl._hist().redo.clear()

    drag(branch_key, -1.0, 1.0)
    text = routines.read_text()
    marker = "void go_to_first_cone("
    routines.write_text(text.replace(marker, "//edited outside the planner\n" + marker, 1))
    ok = pl.undo()
    expected = original[2].decode().replace(marker, "//edited outside the planner\n" + marker, 1).encode()
    check(ok and routines.read_bytes() == expected,
          "external edit elsewhere in routines.cpp: undo takes back only the planner's change and keeps the outside edit")
    pl.redo()
    check(b"//edited outside the planner" in routines.read_bytes(), "redo keeps the outside edit too")

    pl.undo()
    pre = routines.read_text()
    drag(branch_key, 2.0, 2.0)
    moved = routines.read_text()
    changed_line = next(a for a, b in zip(moved.splitlines(), pre.splitlines()) if a != b)
    routines.write_text(moved.replace(changed_line, changed_line + " //Brian retuned this line by hand", 1))
    before_refuse = state()
    ok = pl.undo()
    check(not ok and state() == before_refuse and "Can't undo" in pl.notice,
          f"external edit on the same line: undo refused, nothing written. Message: {pl.notice!r}")
    routines.write_bytes(original[2])
    pl._hist().undo.clear()

    plan_text = cpp.read_text()
    pl.set_plan_field("time_limit", 57.0)
    planner_edit = cpp.read_text()
    cpp.write_text(planner_edit.replace("claw->setHold(true);", "claw->setHold(true); //outside edit", 1))
    pl._check_external()
    ok = pl.undo()
    final = cpp.read_text()
    check(ok and "//outside edit" in final and "time_limit=60" in final.splitlines()[0],
          "external edit to skills_128.cpp: planner reloads it, undo of an earlier planner edit keeps the outside edit")
    cpp.write_text(plan_text)
    pl._check_external()

    pl._hist().undo.clear()
    pl.set_plan_field("time_limit", 56.0)
    n_before = len(pl._hist().undo)
    i = top_helper("go_to_first_goal(")
    pl.select((i,))
    app.processEvents()
    box = next((e for e in w.planner_panel.findChildren(QPlainTextEdit) if e.isVisible() and not e.isReadOnly()), None)
    check(box is not None, "step text box found")
    if box is not None:
        box.setFocus()
        app.processEvents()
        old = box.toPlainText()
        QTest.keyClicks(box, "xyz")
        QTest.keyClick(box, Qt.Key_Z, Qt.ControlModifier)
        app.processEvents()
        w._undo(True)
        app.processEvents()
        check(len(pl._hist().undo) >= n_before and "56" in cpp.read_text().splitlines()[0],
              "Cmd+Z inside a text box undoes typing, not the planner history")
        box.clearFocus()
        app.processEvents()
    w.setFocus()
    app.processEvents()
    w._undo(True)
    check("time_limit=60" in cpp.read_text().splitlines()[0] or "time_limit=57" not in cpp.read_text(),
          "Cmd+Z outside a text box undoes the planner edit")

    while pl.undo():
        pass
    pl._hist().redo.clear()
    base = state()
    brake = next((k for k in handles() if getattr(helpers.point_handles(pl.plan.get(k[1]).params["text"])[k[2]], "brake", None)), None)
    check(brake is not None, "brake_point handle found")
    if brake is not None:
        drag(brake, 1.5, 1.5)
        check(state()[2] != base[2], "brake_point drag rewrote routines.cpp")
        pl.undo()
        check(state() == base, "undo brake_point drag -> byte-identical")

    pl.open_plan("easy_pickings_3")
    ep = store.cpp_path("easy_pickings_3")
    ep_before = ep.read_bytes()
    body = next((k for k in handles() if helpers.point_handles(pl.plan.get(k[1]).params["text"])[k[2]].src is None), None)
    check(body is not None, "point written in the auton body found (easy_pickings_3)")
    if body is not None:
        drag(body, -1.0, 0.5)
        check(ep.read_bytes() != ep_before, "body point drag rewrote easy_pickings_3.cpp")
        pl.undo()
        check(ep.read_bytes() == ep_before, "undo body point drag -> easy_pickings_3.cpp byte-identical")

    pl.open_plan(PLAN)
    app.processEvents()
    while pl.undo():
        pass
    pl._hist().undo.clear()
    pl._hist().redo.clear()
    routines.write_bytes(original[2])
    pl._check_external()
    base = routines.read_text()
    def num_text(v):
        return f"{v:g}"

    def g(v):
        return round(v, 1)

    def plain_point(k):
        p = helpers.point_handles(pl.plan.get(k[1]).params["text"])[k[2]]
        if p.src != "go_to_first_goal_after_second_cone" or p.type != "move_to_point" or getattr(p, "cut", None):
            return False
        return base.count(f"moveToPoint({num_text(p.params['x'])}, {num_text(p.params['y'])}") == 1

    third = next(k for k in handles() if plain_point(k))
    pts = helpers.point_handles(pl.plan.get(third[1]).params["text"])
    p0 = pts[third[2]]
    old_xy = (p0.params["x"], p0.params["y"])
    pl.select(third[1])
    sel = pl.selected

    call_old = f"moveToPoint({num_text(old_xy[0])}, {num_text(old_xy[1])}"
    check(call_old in base, f"found {call_old} in routines.cpp")
    routines.write_text(base.replace(call_old, f"moveToPoint({num_text(old_xy[0] + 3)}, {num_text(old_xy[1])}", 1))
    pl._poll.start()
    QTest.qWait(1300)
    pl._poll.stop()
    app.processEvents()
    new_pts = helpers.point_handles(pl.plan.get(third[1]).params["text"])
    check(abs(new_pts[third[2]].params["x"] - (old_xy[0] + 3)) < 1e-6,
          "routines.cpp changed on disk while the plan is open -> redrawn within 1.3 s (helper point moved)")
    sim_x = [m for m in pl.sim.by_path[third[1]].marks if abs(m[2] - (old_xy[0] + 3)) < 0.05]
    check(sim_x, "the drawn path goes to the new point")
    check(pl.selected == sel, "selection kept after the redraw")
    routines.write_text(base)
    pl._check_external()

    pl._hist().undo.clear()
    before_all = routines.read_text()
    pl.begin_drag(third)
    marker = "void go_to_first_cone("
    routines.write_text(before_all.replace(marker, "//outside edit during the drag\n" + marker, 1))
    pl.drag(third, g(old_xy[0] - 1), g(old_xy[1] + 1), False)
    pl.end_drag()
    now = routines.read_text()
    moved_call = f"moveToPoint({num_text(g(old_xy[0] - 1))}, {num_text(g(old_xy[1] + 1))}"
    check("//outside edit during the drag" in now and moved_call in now and call_old not in now,
          "outside edit to another line right before the drag writes: both changes survive")
    pl.undo()
    now = routines.read_text()
    check("//outside edit during the drag" in now and call_old in now and moved_call not in now,
          "undo of that drag takes back only the planner's change, the outside edit stays")
    routines.write_text(before_all)
    pl._check_external()

    pl._hist().undo.clear()
    pl.begin_drag(third)
    routines.write_text(before_all.replace(call_old, f"moveToPoint({num_text(old_xy[0] + 5)}, {num_text(old_xy[1])}", 1))
    edited_outside = routines.read_bytes()
    pl.drag(third, g(old_xy[0] - 2), old_xy[1], False)
    pl.drag(third, g(old_xy[0] - 3), old_xy[1], False)
    pl.end_drag()
    check(routines.read_bytes() == edited_outside and "Can't move that point" in pl.notice and not pl._hist().undo,
          f"outside edit to the same point during a drag: refused, nothing written, no undo step. Message: {pl.notice!r}")
    routines.write_text(before_all)
    pl._check_external()

    routines.write_text(before_all.replace(call_old, f"moveToPoint({num_text(old_xy[0] + 7)}, {num_text(old_xy[1])}", 1))
    stale = routines.read_bytes()
    pl.begin_drag(third)
    pl.drag(third, g(old_xy[0] - 4), old_xy[1], False)
    pl.end_drag()
    check(routines.read_bytes() == stale and "refreshed" in pl.notice,
          "drag started on a stale view (file changed, not redrawn yet): view refreshed first, nothing written")
    pl.begin_drag(third)
    pl.drag(third, g(old_xy[0] - 4), old_xy[1], False)
    pl.end_drag()
    check(f"moveToPoint({num_text(g(old_xy[0] - 4))}, {num_text(old_xy[1])}" in routines.read_text(),
          "the next drag on the refreshed view works")
    pl.begin_drag(third)
    pl.drag(third, g(old_xy[0] - 5), old_xy[1], False)
    pl.end_drag()
    check(f"moveToPoint({num_text(g(old_xy[0] - 5))}, {num_text(old_xy[1])}" in routines.read_text() and "refreshed" not in pl.notice,
          "a second drag right after the planner's own write is not refused")
    n = len(pl._hist().undo)
    routines.write_text(routines.read_text().replace(marker, "//another outside edit\n" + marker, 1))
    pl._check_external()
    check(len(pl._hist().undo) == n, "an outside edit (and the reload) keeps the undo history")
    pl.undo()
    pl.undo()
    now = routines.read_text()
    check("//another outside edit" in now and f"moveToPoint({num_text(old_xy[0] + 7)}, {num_text(old_xy[1])}" in now,
          "undo after the outside edit merges: back to the outside-edited point, outside comment kept")
    routines.write_bytes(original[2])
    pl._check_external()

    fails = [t for ok, t in RESULTS if not ok]
    print(f"\n{len(RESULTS) - len(fails)}/{len(RESULTS)} checks passed")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(inside() if "--inside" in sys.argv else outside())
