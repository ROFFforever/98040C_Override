import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

RESULTS = []

ROUTINES = """#include "Autons/routines.h"
constexpr double HIGH = -1200;

static void wait(int millis){
    pros::delay(millis);
}

void reseed(drivetrain* chassis, WallLocalization* wallLoc){
    Pose p = chassis->gpos();
    if(std::fabs(p.x) < 3) chassis->setPose(p.x, p.y);
}

Sequence* toggle(drivetrain* chassis, Lift* lift, Claw* claw){
    return new Sequence({
        new Parallel({
            chassis->moveForward(5, false, 110),
            new Sequence({
                new WaitCommand(200),
                lift->moveTo(-1000)
            })
        })
    });
}

void cone_leg(drivetrain* chassis, Lift* lift, Claw* claw){
    Pose cone(-20, -40);
    Command* to_cone = chassis->moveToPointZoned(cone.x, cone.y, 0, 7.4, 20, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 6);
    to_cone->schedule();
    while(to_cone->scheduled() && chassis->gpos().distance(cone) > 7.4) wait(10);
    claw->moveTo(-60)->schedule();
    while(to_cone->scheduled()) wait(10);
}

void lift_leg(drivetrain* chassis, Lift* lift, Claw* claw){
    Command* up = lift->moveTo(HIGH);
    up->schedule();
    while(up->scheduled()) wait(10);
    Command* drop = lift->moveBy(600, Units::AUTO, 0.8, 60);
    drop->schedule();
    while(drop->scheduled() && lift->getAngle() < -900) wait(10);
}

void local_leg(drivetrain* chassis, Lift* lift, Claw* claw){
    double yy = -30;
    await(chassis->moveToPoint(-20, yy, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, Units::AUTO, 0, 25));
}

void mystery_leg(drivetrain* chassis, Lift* lift, Claw* claw){
    Pose t = chassis->gpos();
    await(chassis->moveToPoint(t.x + 5, t.y));
}

void busy_leg(drivetrain* chassis, Lift* lift, Claw* claw, double height){
    double slow = height <= HIGH ? 14 : 8;
    Command* go = chassis->moveToPointZoned(-25, -35, 0, slow, 20);
    Pose start = chassis->gpos();
    lift->moveTo(height)->schedule();
    go->schedule();
    bool closed = false;
    while(go->scheduled()){
        Pose p = chassis->gpos();
        if(!closed && start.distance(p) > 7.5){
            claw->moveTo(-60)->schedule();
            closed = true;
        }
        wait(10);
    }
}

void loop_leg(drivetrain* chassis, Lift* lift, Claw* claw){
    for(int i = 0; i < 3; i++){
        await(chassis->moveForward(5, false, 60));
    }
}
"""

PLAN = """// field_tool plan: edit this file freely, the field tool reads it back. time_limit=60
#include "Autons/fixture.h"

void fixture(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw){
    chassis->setPose(START_X, -4.7, degToRad(0));
    constexpr bool ALT = false;
    if(ALT){
        lift_leg(chassis, lift, claw);
        return;
    }
    //only the claw moves here
    claw->setHold(true);
    await(toggle(chassis, lift, claw));
    cone_leg(chassis, lift, claw);
    lift_leg(chassis, lift, claw);
    local_leg(chassis, lift, claw);
    reseed(chassis, wallLoc);
    mystery_leg(chassis, lift, claw);
    loop_leg(chassis, lift, claw);
    busy_leg(chassis, lift, claw);
}
"""


def check(ok, text):
    RESULTS.append((bool(ok), text))
    print(("PASS " if ok else "FAIL ") + text, flush=True)


def outside():
    repo = Path(__file__).resolve().parents[4]
    tmp = Path(tempfile.mkdtemp(prefix="planner_view_test_"))
    shutil.copytree(repo / "scripts" / "field_tool", tmp / "scripts" / "field_tool",
                    ignore=shutil.ignore_patterns("__pycache__", "settings"))
    (tmp / "src" / "Autons").mkdir(parents=True)
    (tmp / "include" / "Autons").mkdir(parents=True)
    print(f"scratch copy: {tmp}", flush=True)
    me = tmp / "scripts" / "field_tool" / "app" / "planner" / "view_selftest.py"
    code = subprocess.call([sys.executable, str(me), "--inside"] + sys.argv[1:],
                           env=dict(os.environ, QT_QPA_PLATFORM="offscreen"))
    if "--keep" not in sys.argv:
        shutil.rmtree(tmp, ignore_errors=True)
    return code


def inside():
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from app import field_config as cfg
    from app.planner import helpers, simulate, store
    from app.robot_profiles import RobotProfile

    prof = RobotProfile()
    touch = 0.5
    start_x = -(cfg.WALL_IN + touch) + prof.length_in / 2 - prof.center_forward_in
    routines = cfg.EXPORT_SRC_DIR / "routines.cpp"
    routines.write_text(ROUTINES)
    (cfg.EXPORT_SRC_DIR / "fixture.cpp").write_text(PLAN.replace("START_X", f"{start_x:.3f}"))
    (cfg.EXPORT_INC_DIR / "fixture.h").write_text("#pragma once\nvoid fixture(drivetrain* chassis, WallLocalization* "
                                                  "wallLoc, Lift* lift, Claw* claw);\n")
    (cfg.EXPORT_INC_DIR / "routines.h").write_text("#pragma once\nconstexpr double TOP = -3000;\nvoid busy_leg(drivetrain* chassis, "
                                                  "Lift* lift, Claw* claw, double height = -500);\n")
    helpers._cache["sig"] = None

    plan, warns, _ = store.load_plan("fixture")
    sim = simulate.simulate_plan(plan, prof)
    rows = {s.step.kind.describe(s.step.params): s for s in sim.steps}

    def row(prefix):
        return next((s for d, s in rows.items() if d.startswith(prefix)), None)

    for d, s in rows.items():
        print(f"   {s.number:2} {'skip ' if s.skipped else ''}t0={s.t0:5.2f} dur={s.duration:5.2f} {d[:60]}  {s.notes}")

    cone = row("helper: cone_leg")
    check(cone is not None and len(cone.marks) == 1 and abs(cone.marks[0][2] + 20) < 0.05
          and abs(cone.marks[0][3] + 40) < 0.05,
          "Pose cone(x, y) + moveToPointZoned(cone.x, cone.y) + distance wait: one drive drawn, ending at the cone")
    check(cone is not None and "within 7.4 in of (-20, -40)" in cone.marks[0][5],
          "the distance wait is read: " + (cone.marks[0][5] if cone and cone.marks else "-"))

    tog = row("helper: toggle")
    want = 0.2 + helpers.lift_time(-1000)
    check(tog is not None and abs(tog.duration - want) < 0.02,
          f"Parallel(drive, wait 200 + lift) lasts as long as its slowest branch: {tog.duration if tog else 0:.2f} s "
          f"(expected {want:.2f})")

    lift = row("helper: lift_leg")
    up = helpers.lift_time(-200)
    drop = helpers.lift_time(600, 60, 0.8) * 0.5
    check(lift is not None and abs(lift.duration - (up + drop)) < 0.02,
          f"lift waits timed from the lift state left by the step before: {lift.duration if lift else 0:.2f} s "
          f"(expected {up + drop:.2f}: -1000 -> HIGH, then half of the drop until getAngle() passes -900)")
    check(lift is not None and not simulate.problems(lift.notes), "lift waits are info, not ⚠")

    local = row("helper: local_leg")
    check(local is not None and len(local.marks) == 1 and abs(local.marks[0][3] + 30) < 0.05,
          "double yy = -30; moveToPoint(-20, yy): drawn to (-20, -30)")
    check(local is not None and not helpers.point_handles(local.step.params["text"]),
          "a point built from a local variable has no drag handle (dragging can't rewrite it)")

    mystery = row("helper: mystery_leg")
    check(mystery is not None and any(n.startswith("can't draw") for n in simulate.problems(mystery.notes)),
          "a target computed from the live pose shows as a ⚠ can't draw note: "
          + "; ".join(mystery.notes if mystery else []))
    loop = next((s for s in sim.steps if "loop_leg" in s.step.params.get("text", "")), None)
    check(loop is not None and any("can't follow 'for(" in n for n in simulate.problems(loop.notes)),
          "a helper the planner can't follow is a ⚠ row saying which line: " + "; ".join(loop.notes if loop else []))

    busy = row("helper: busy_leg")
    check(busy is not None and len(busy.marks) == 1 and abs(busy.marks[0][2] + 25) < 0.05
          and abs(busy.marks[0][3] + 35) < 0.05 and "slow last 8" in busy.marks[0][5]
          and not simulate.problems(busy.notes),
          "a wait loop that also runs claw / sensor code is drawn as the whole drive")

    tall = helpers.simulate((0, 0, 0), {"text": "busy_leg(chassis, lift, claw, TOP);"}, prof)
    check(tall.marks and "slow last 14" in tall.marks[0][5] and not simulate.problems(tall.notes),
          "a height passed to the helper (or its default) picks the slow distance and the lift target")

    reseed = row("helper: reseed") or next((s for s in sim.steps if "reseed" in s.step.params.get("text", "")), None)
    check(reseed is not None and reseed.notes and not simulate.problems(reseed.notes)
          and "reseed()" in reseed.notes[0], "a wall re-seed helper is one info note naming it, not ⚠")

    claw = next((s for s in sim.steps if s.step.type == "code" and "claw->setHold" in s.step.params["text"]), None)
    flag = next((s for s in sim.steps if s.step.type == "code" and "constexpr" in s.step.params["text"]), None)
    check(claw is not None and flag is not None and not simulate.problems(claw.notes + flag.notes),
          "code that only moves the claw or sets a flag has no ⚠")
    check(not any("past the wall" in n for s in sim.steps for n in s.notes)
          and not any("past the wall" in t for _, t in sim.warnings),
          f"a start pose touching the wall ({touch} in) gives no wall warnings")
    skipped = [s for s in sim.steps if s.skipped]
    check(skipped and all(s.number == 0 for s in skipped)
          and [s.number for s in sim.steps if not s.skipped] == list(range(1, len(sim.steps) - len(skipped) + 1)),
          "steps that don't run take no step numbers: the route that runs counts 1, 2, 3...")

    text = cone.step.params["text"]
    pts = helpers.point_handles(text)
    k = next((i for i, p in enumerate(pts) if getattr(p, "pose_lit", None) == "cone"), None)
    check(k is not None, "the cone point has a drag handle")
    before = routines.read_text()
    ok = k is not None and helpers.move_point(text, k, -22, -42)
    after = routines.read_text()
    check(ok and "Pose cone(-22, -42);" in after and "moveToPointZoned(cone.x, cone.y" in after
          and after.replace("Pose cone(-22, -42);", "Pose cone(-20, -40);") == before,
          "dragging it rewrites only the Pose cone(...) line")
    routines.write_text(before)
    helpers._cache["sig"] = None

    from PySide6.QtWidgets import QApplication
    from app.main_window import MainWindow
    app = QApplication(sys.argv)
    w = MainWindow()
    w.resize(1600, 1000)
    w.show()
    w._set_planner_visible(True)
    pl = w.planner
    pl._poll.stop()
    pl.open_plan("fixture")
    app.processEvents()
    tree = w.planner_panel.tree
    tops = [tree.topLevelItem(i) for i in range(tree.topLevelItemCount())]
    branch = next((t for t in tops if t.text(1).startswith("if(ALT)")), None)
    check(branch is not None and not branch.isExpanded() and "not run" in branch.text(1),
          "the branch that doesn't run is one folded grey row: " + (branch.text(1) if branch else "-"))
    warned = [t.text(1) for t in tops if t.text(1).startswith("⚠")]
    check(len(warned) == 2 and all("mystery_leg" in t or "loop_leg" in t for t in warned),
          f"⚠ only on the two rows that really can't be drawn: {warned}")
    badges = [b for b in w.plan_overlay.badges if b.isVisible()]
    rects = []
    for b in badges:
        at = w.view.mapFromScene(b.pos())
        rects.append(b._rect.translated(at.x(), at.y()))
    check(badges and all(not a.intersects(b) for i, a in enumerate(rects) for b in rects[i + 1:]),
          f"no two step labels overlap on the field ({len(badges)} labels)")

    fails = [t for ok, t in RESULTS if not ok]
    print(f"\n{len(RESULTS) - len(fails)}/{len(RESULTS)} checks passed")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(inside() if "--inside" in sys.argv else outside())
