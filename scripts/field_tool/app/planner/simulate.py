"""Runs a plan through the step models: pose after every step, rough timing, and warnings
(robot past the wall, async steps getting interrupted, over the time limit)."""
import math
from dataclasses import dataclass, field

from app import field_config as cfg
from app.planner import helpers
from app.planner.plan import Branch, Group


@dataclass
class StepSim:
    path: tuple
    number: int          #1-based, in run order
    step: object
    start: tuple         #(x, y, heading) when the step starts
    end: tuple
    t0: float            #estimated start time in the auton (s)
    duration: float
    samples: list        #(t, x, y, heading), t absolute
    notes: list = field(default_factory=list)
    is_async: bool = False
    skipped: str = ""
    marks: list = field(default_factory=list)  #(t0, t1, x, y, heading, text) of each drive inside a helper, t absolute


@dataclass
class PlanSim:
    steps: list
    by_path: dict
    total: float
    warnings: list       #(path or None, text)
    live_start: object = None  #((x, y, heading), why) when the code sets the start somewhere else than the plan start


INFO_NOTES = ("hands off", "chained", "pushes at", "pose re-seed", "already at the target", "lift waits",
              "keeps turning", "max_time", "max time", "still driving when it returns", "assumed")
START_TOUCH_IN = 1.0


def problems(notes):
    return [n for n in notes if not n.startswith(INFO_NOTES)]


def can_async(step):
    """Only commands can be scheduled; waits are pros::delay and custom code is pasted as-is."""
    return bool(step.kind.call)


def _wall_overshoot(samples, profile):
    """Furthest any corner of the robot outline gets past the +-WALL_IN wall face."""
    corners = [(profile.center_forward_in + fx * profile.length_in / 2, profile.center_left_in + fy * profile.width_in / 2)
               for fx in (-1, 1) for fy in (-1, 1)]
    worst = 0.0
    for _, x, y, h in samples:
        c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
        for f, l in corners:
            px, py = x + f * c - l * s, y + f * s + l * c
            worst = max(worst, abs(px) - cfg.WALL_IN, abs(py) - cfg.WALL_IN)
    return worst


def simulate_plan(plan, profile):
    lines = plan.style == "lines"
    pose = (plan.start_x, plan.start_y, plan.start_heading % 360)
    steps, warnings = [], []
    helpers.set_flags(helpers.plan_flags(plan))
    helpers._ctx["lift"], helpers._ctx["t0"] = None, 0.0
    wall = {"base": max(0.0, _wall_overshoot([(0.0, *pose)], profile))}
    stopped = None
    moved = False
    live_start = None
    branch_why = ""
    cursor = 0.0       #when the next awaited line starts
    latest = 0.0       #when the last thing (awaited or async) finishes
    busy = None        #(until, label) - an async chassis command that's still running

    def number():
        return sum(1 for s in steps if not s.skipped) + 1

    def skip(path, step, t0, why=None):
        sim = StepSim(path, 0, step, pose, pose, t0, 0.0, [(t0, *pose)], [], False, why or stopped)
        steps.append(sim)
        return sim

    def run(path, step, t0, is_async):
        nonlocal pose, stopped, moved, live_start
        if stopped:
            return skip(path, step, t0)
        helpers._ctx["t0"] = t0
        m = step.kind.simulate(pose, step.params, profile)
        start = getattr(m, "start_pose", None)
        if start is not None:
            if moved:
                warnings.append((path, f"step {number()}: the start pose is set again after the robot moved"))
            else:
                (x, y, h), why = start
                why = why or branch_why
                live_start = ((x, y, h), why)
                wall["base"] = max(0.0, _wall_overshoot([(0.0, x, y, h)], profile))
                for prior in steps:
                    prior.notes = [n for n in prior.notes if "past the wall" not in n]
                    prior.start = prior.end = (x, y, h)
                    prior.samples = [(t, x, y, h) for t, *_ in prior.samples[:1]]
                warnings.append((path, f"{why or 'the code'}: the robot starts at ({x:g}, {y:g}, {h:g}°) "
                                       f"from step {number()}, not at the plan start"))
        if getattr(m, "returns", None):
            stopped = f"not run ({branch_why if m.returns == 'return' and branch_why else m.returns})"
        if any(abs(a[1] - b[1]) > 1e-6 or abs(a[2] - b[2]) > 1e-6 or abs(a[3] - b[3]) > 1e-6
               for a, b in zip(m.samples, m.samples[1:])):
            moved = True
        sim = StepSim(path, number(), step, pose, (m.pose[0], m.pose[1], m.pose[2] % 360), t0, m.t,
                      [(t0 + t, x, y, h) for t, x, y, h in m.samples], list(m.notes), is_async,
                      marks=[(t0 + a, t0 + b, x, y, h, text) for a, b, x, y, h, text in getattr(m, "marks", [])])
        over = _wall_overshoot(sim.samples, profile)
        if over > max(wall["base"], 0.0) + 0.05:
            sim.notes.append(f"robot goes {over:.1f} in past the wall")
        steps.append(sim)
        pose = sim.end
        return sim

    def check_interrupt(path, t, uses_chassis):
        nonlocal busy
        if busy is None or not uses_chassis:
            return
        if t < busy[0] - 1e-6:
            warnings.append((path, f"step {number()} interrupts {busy[1]} (≈{busy[0] - t:.1f} s left) - "
                                   f"a new chassis command cancels the running one"))
        busy = None

    for i, item in enumerate(plan.items):
        if isinstance(item, Branch):
            value = helpers.eval_cond(item.cond, helpers._ctx["flags"])
            t = cursor
            branch_why = f"{item.cond} is true"
            for j, s in enumerate(item.steps):
                if value:
                    t += run((i, j), s, t, False).duration
                else:
                    skip((i, j), s, t, f"not run ({item.cond} is {'false' if value is False else 'unknown'})")
            branch_why = ""
            is_async = False
        elif isinstance(item, Group):
            is_async = lines and item.is_async
            uses_chassis = any(s.kind.drivetrain for s in item.steps)
            check_interrupt((i,), cursor, uses_chassis)  #a Sequence claims the chassis as soon as it starts
            t = cursor
            first = number()
            for j, s in enumerate(item.steps):
                t += run((i, j), s, t, is_async).duration
            if is_async and uses_chassis:
                busy = (t, f"async sequence (steps {first}-{number() - 1})")
        else:
            is_async = lines and item.is_async and can_async(item)
            check_interrupt((i,), cursor, item.kind.drivetrain)
            t = cursor + run((i,), item, cursor, is_async).duration
            if is_async and item.kind.drivetrain:
                busy = (t, f"async step {number() - 1}")
        latest = max(latest, t)
        if not is_async:
            cursor = t

    for why in dict.fromkeys(s.skipped for s in steps if s.skipped):
        n = sum(1 for s in steps if s.skipped == why)
        warnings.append((None, f"{n} grey step{'s' if n > 1 else ''} {why}"))
    if wall["base"] > START_TOUCH_IN:
        warnings.append((None, f"the start pose puts the robot {wall['base']:.1f} in past the wall"))
    if busy is not None and busy[0] > cursor + 1e-6:
        warnings.append((None, f"{busy[1]} is still running when the auton function returns "
                               f"(it keeps going in the scheduler)"))
    if not lines and any(it.is_async for it in plan.items):
        warnings.append((None, "async is ignored in Sequence style - everything runs in order"))
    if latest > plan.time_limit:
        warnings.append((None, f"≈{latest:.1f} s is over the {plan.time_limit:g} s limit"))
    for sim in steps:
        warnings += [(sim.path, f"step {sim.number}: {n}") for n in sim.notes if "past the wall" in n]
    return PlanSim(steps, {s.path: s for s in steps}, latest, warnings, live_start)
