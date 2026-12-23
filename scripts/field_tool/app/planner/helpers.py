import itertools
import math
import re
from types import SimpleNamespace

from app import field_config as cfg
from app.planner import parse
from app.planner.motion import Motion
from app.planner.plan import Group, Step
from app.planner.steps import num

_WAIT = re.compile(r"(?:pros::delay|wait)\(\s*(\d+)\s*\);")
_NOT_HELPERS = {"wait", "await", "delay"}
_DECL = re.compile(r"(?:auto|[\w:]+\s*\*)\s*(\w+)\s*=\s*(.+);")
_LOOP_BODY = re.compile(r"(?:\{\s*)?(?:(?:pros::delay|wait)\(\s*\d+\s*\);)?\s*\}?|;")
_NUM = r"(-?\s*\d+(?:\.\d*)?|-?\s*\.\d+)[fF]?"
_GPOS = r"\w+->gpos\(\)\s*\.\s*([xy])"
_TERM = re.compile(_GPOS + r"\s*(<=|>=|<|>)\s*" + _NUM)
_TERM_REV = re.compile(_NUM + r"\s*(<=|>=|<|>)\s*" + _GPOS)
_FLIP = {"<": ">", ">": "<", "<=": ">=", ">=": "<="}
_FLAG = re.compile(r"(?:static\s+)?(?:constexpr|const)\s+bool\s+(\w+)\s*=\s*(true|false)\s*;")
_POSE_DECL = re.compile(r"(?:const\s+)?Pose\s+(\w+)\s*=\s*(.+);")
_BRAKE = re.compile(r"brake_point\(\s*chassis\s*,([^,()]+),([^,()]+),([^,()]+)\)")
_RESEED = re.compile(r"\w+->reset_pose\(.*\);")
_MOTION = re.compile(r"\bchassis\s*->\s*(moveToPoint|moveToPointZoned|moveForward|moveForwardZoned|Tank_motion_profile|"
                     r"rotate|rotate_to_point|swing)\s*\(")
_POSE_CTOR = re.compile(r"(?:const\s+)?Pose\s+(\w+)\s*\(([^()]*)\)\s*;")
_POSE_LIT = re.compile(r"Pose\s*\(([^()]*)\)")
_DIST = re.compile(r"\w+->gpos\(\)\s*\.\s*distance\(\s*(.+?)\s*\)\s*(<=|>=|<|>)\s*" + _NUM)
_LIFT = re.compile(r"\(?\s*lift\s*->\s*(moveTo|moveBy)\s*\((.*)\)\s*\)?")
_NUMVAR = re.compile(r"(?:const\s+|constexpr\s+|static\s+)*(?:double|float|int)\s+(\w+)\s*=\s*" + _NUM + r"\s*;")
_CHOICE = re.compile(r"(?:const\s+)?(?:double|float|int)\s+(\w+)\s*=\s*([^?;]+)\?\s*" + _NUM + r"\s*:\s*" + _NUM + r"\s*;")
_CONST = re.compile(r"constexpr\s+(?:double|float|int)\s+(\w+)\s*=\s*(-?\s*[\d.]+)[fF]?\s*;")
LIFT_BASE_S = 0.42
LIFT_S_PER_DEG = 0.00036
LIFT_EXIT_DEG = 5.0
LIFT_MAX_TIME = 3.0
_uids = itertools.count(1)
_ctx = {"flags": {}, "lift": None, "t0": 0.0}

_PROTO = re.compile(r"\b(\w+)\s*\(([^()]*)\)\s*;")

_cache = {"sig": None, "funcs": {}, "consts": {}, "protos": {}}


def _functions():
    files = sorted(cfg.EXPORT_SRC_DIR.glob("*.cpp")) if cfg.EXPORT_SRC_DIR.exists() else []
    headers = sorted(cfg.EXPORT_INC_DIR.glob("*.h")) if cfg.EXPORT_INC_DIR.exists() else []
    sig = []
    for f in files + headers:
        try:
            sig.append((f.name, f.stat().st_mtime_ns))
        except OSError:
            pass
    sig = tuple(sig)
    if sig == _cache["sig"]:
        return _cache["funcs"]
    funcs, consts = {}, {}
    for f in files:
        try:
            text = f.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        for c in _CONST.finditer(text):
            consts.setdefault(c.group(1), float(c.group(2).replace(" ", "")))
        for m in parse._FUNC.finditer(text):
            try:
                body, _ = parse._function_end(text, m.end())
            except parse.ParseError:
                continue
            funcs.setdefault(m.group(2), (re.sub(r"\s+", "", m.group(1)), m.group(3), "".join(t for _, t in body), f))
    protos = {}
    for f in headers:
        try:
            text = _masked(f.read_text(encoding="utf-8", errors="replace"))
        except OSError:
            continue
        for c in _CONST.finditer(text):
            consts.setdefault(c.group(1), float(c.group(2).replace(" ", "")))
        for m in _PROTO.finditer(text):
            protos.setdefault(m.group(1), m.group(2))
    _cache["sig"], _cache["funcs"], _cache["consts"], _cache["protos"] = sig, funcs, consts, protos
    return funcs


def _value(arg, default=None):
    a = arg.strip()
    if a in ("Units::AUTO", "Units::AUTO_TIME"):
        return default
    if a in _cache.get("consts", {}):
        return _cache["consts"][a]
    try:
        return parse._float(a)
    except ValueError:
        return None


def _lift_spec(expr):
    m = _LIFT.fullmatch(expr.strip())
    if m is None or not parse._balanced(m.group(2)):
        return None
    args = parse._split_args(m.group(2))
    get = lambda i, d: d if i >= len(args) else _value(args[i], d)
    return {"rel": m.group(1) == "moveBy", "arg": get(0, None), "max_time": get(2, LIFT_MAX_TIME) or LIFT_MAX_TIME,
            "speed": get(3, 127) or 127, "text": f"lift->{m.group(1)}({args[0].strip() if args else ''})"}


def lift_time(delta, speed=127, max_time=LIFT_MAX_TIME):
    if abs(delta) <= LIFT_EXIT_DEG:
        return 0.0
    slow = max(1.0, (127.0 / max(abs(speed), 1.0)) ** 0.7)
    return min(LIFT_BASE_S + abs(delta) * LIFT_S_PER_DEG * slow, max_time)


def _lift_markers(spec, name=None, wait=False, **extra):
    uid = next(_uids)
    out = [_marker("lift", uid=uid, spec=spec)]
    if wait:
        out.append(_marker("lift_wait", uid=uid, **extra))
    return out, uid


def call_name(text):
    code = parse._squash(re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S)).rstrip(";").strip()
    m = re.fullmatch(r"await\((.*)\)", code)
    if m and parse._balanced(m.group(1)):
        code = m.group(1).strip()
    m = re.fullmatch(r"(\w+)\s*\((.*)\)", code)
    if m is None or m.group(1) in _NOT_HELPERS or not parse._balanced(m.group(2)):
        return None
    return m.group(1)


def _call_args(text):
    code = parse._squash(_masked(text)).rstrip(";").strip()
    m = re.fullmatch(r"await\((.*)\)", code)
    if m and parse._balanced(m.group(1)):
        code = m.group(1).strip()
    m = re.fullmatch(r"\w+\s*\((.*)\)", code)
    return parse._split_args(m.group(1)) if m else []


def _bind_params(name, params, body, args):
    """Puts the numbers a call passes (or the header's defaults) in place of the helper's number parameters."""
    defaults = {}
    for part in parse._split_args(_cache["protos"].get(name, "")):
        left, eq, right = part.partition("=")
        if eq and left.split():
            defaults[len(defaults), left.split()[-1]] = right
    defaults = {k[1]: v for k, v in defaults.items()}
    for i, part in enumerate(parse._split_args(params)):
        m = re.fullmatch(r"(?:const\s+)?(?:double|float|int)\s+(\w+)", part.strip())
        if m is None or re.search(r"\b" + m.group(1) + r"\s*[-+*/]?=(?!=)", body):
            continue
        value = _value(args[i] if i < len(args) else defaults.get(m.group(1), ""))
        if value is not None:
            body = re.sub(r"(?<![\w.>])" + m.group(1) + r"\b(?!\s*[.(])", num(value), body)
    return body


def _compare(cond):
    m = re.fullmatch(r"(.+?)\s*(<=|>=|<|>)\s*(.+)", cond.strip())
    a, b = (_value(m.group(1)), _value(m.group(3))) if m else (None, None)
    if a is None or b is None:
        return None
    return {"<": a < b, ">": a > b, "<=": a <= b, ">=": a >= b}[m.group(2)]


def _list_elements(raw, marker):
    at = raw.find(marker)
    if at < 0:
        return None
    return parse._sequence_elements("new Sequence({" + raw[at + len(marker):])


def _element_steps(el, stack):
    code = el["code"]
    m = re.fullmatch(r"new WaitCommand\(\s*(\d+)\s*\)", code)
    if m:
        return [parse._wait(m.group(1))]
    if code.startswith("new Sequence({"):
        found = _list_elements(el["raw"], "new Sequence({")
        return None if found is None else _elements_steps(found[1], stack)
    if code.startswith("new Parallel({"):
        found = _list_elements(el["raw"], "new Parallel({")
        if found is None:
            return None
        branches = []
        for child in found[1]:
            if not child["code"]:
                continue
            steps = _element_steps(child, stack)
            if steps is None:
                return None
            branches.append(steps)
        moving = [b for b in branches if any(s.kind.drivetrain for s in b)]
        if len(moving) > 1:
            return None
        others = [b for b in branches if b and not any(s.kind.drivetrain for s in b)]
        forks = [_marker("fork", uid=next(_uids), steps=b) for b in others]
        out = forks + (moving[0] if moving else [])
        if forks:
            out.append(_marker("join", uids=[f.params["uid"] for f in forks]))
        return out
    spec = _lift_spec(code)
    if spec is not None:
        return _lift_markers(spec, wait=True)[0]
    step = parse._step_from_call(code)
    if step is not None:
        return [step]
    name = call_name(code)
    if name is not None and name in _functions():
        return _expand(name, stack, args=_call_args(code))
    return []


def _elements_steps(elements, stack):
    out = []
    for el in elements:
        if not el["code"]:
            continue
        steps = _element_steps(el, stack)
        if steps is None:
            return None
        out += steps
    return out


def _time_step(seconds, note="", **extra):
    return Step("helper_time", {"s": seconds, "note": note, **extra}, False, "")


def _marker(kind, of=None, **extra):
    step = _time_step(0.0, **{kind: True}, **extra)
    step.of = of
    return step


def set_flags(flags):
    _ctx["flags"] = dict(flags)


def plan_flags(plan):
    flags = {}
    for _, step in plan.flat():
        if step.type in ("code", "helper"):
            flags.update(flags_in(step.params["text"]))
    return flags


def flags_in(text):
    return {m.group(1): m.group(2) == "true" for m in _FLAG.finditer(parse._squash(_masked(text)))}


def eval_cond(cond, flags):
    """Value of an if() condition made only of known bool flags, true/false, !, && and ||; None otherwise."""
    out, used = [], False
    for tok in re.findall(r"\w+|&&|\|\||\S", cond):
        if tok in flags:
            out.append(str(flags[tok]))
            used = True
        elif tok in ("true", "false"):
            out.append(tok.capitalize())
        elif tok in ("!", "&&", "||", "(", ")"):
            out.append({"!": " not ", "&&": " and ", "||": " or "}.get(tok, tok))
        else:
            return None
    if not used:
        return None
    try:
        return bool(eval("".join(out), {"__builtins__": {}}, {}))
    except Exception:
        return None


def _close(s, open_at):
    depth = 0
    for i in range(open_at, len(s)):
        if s[i] in "([{":
            depth += 1
        elif s[i] in ")]}":
            depth -= 1
            if depth == 0:
                return i
    return None


def _body(raw, s, at):
    i = at + len(s[at:]) - len(s[at:].lstrip())
    if i < len(s) and s[i] == "{":
        j = _close(s, i)
        return (None, at) if j is None else (raw[i + 1:j], j + 1)
    first = next((x for x in parse._split(parse._lex(raw[i:]), "stmt") if x["code"]), None)
    k = -1 if first is None else raw.find(first["raw"], i)
    return (None, at) if k < 0 else (first["raw"], k + len(first["raw"]))


def branch_parts(text):
    """'if(cond){ a; b; }' text -> (cond, head, [(pre, statement text)], end) with every byte of text kept, or None."""
    s = _masked(text)
    m = re.match(r"\s*if\s*\(", s)
    if m is None:
        return None
    close = _close(s, m.end() - 1)
    if close is None:
        return None
    i = close + 1 + len(s[close + 1:]) - len(s[close + 1:].lstrip())
    if i >= len(s) or s[i] != "{":
        return None
    j = _close(s, i)
    if j is None or re.match(r"\s*else\b", s[j + 1:]):
        return None
    body, pos, parts = text[i + 1:j], 0, []
    for st in parse._split(parse._lex(body), "stmt"):
        if not st["code"]:
            continue
        k = body.find(st["raw"], pos)
        if k < 0:
            return None
        stop = k + len(st["raw"])
        if st["trail"]:
            t = body.find(st["trail"], stop)
            if t < 0 or body[stop:t].strip() or "\n" in body[stop:t]:
                return None
            stop = t + len(st["trail"])
        seg = body[pos:stop]
        pre = seg[:len(seg) - len(seg.lstrip())]
        parts.append((pre, seg[len(pre):]))
        pos = stop
    if "".join(p + t for p, t in parts) + body[pos:] != body:
        return None
    return parse._squash(s[m.end():close]), text[:i + 1], parts, body[pos:] + text[j:]


def branch(raw):
    """'if(cond){...} else {...}' -> (cond, then text, else text or None), or None."""
    s = _masked(raw)
    m = re.match(r"\s*if\s*\(", s)
    if m is None:
        return None
    close = _close(s, m.end() - 1)
    if close is None:
        return None
    then, rest = _body(raw, s, close + 1)
    if then is None:
        return None
    other = None
    m2 = re.match(r"\s*else\b", s[rest:])
    if m2:
        other, rest = _body(raw, s, rest + m2.end())
        if other is None:
            return None
    if s[rest:].strip():
        return None
    return parse._squash(s[m.end():close]), then, other


def _loop(code):
    if not code.startswith("while"):
        return None
    at = code.find("(")
    if at < 0 or code[5:at].strip():
        return None
    depth = 0
    for i in range(at, len(code)):
        depth += (code[i] == "(") - (code[i] == ")")
        if depth == 0:
            body = code[i + 1:].strip()
            if _LOOP_BODY.fullmatch(body) or _side_work(body):
                return code[at + 1:i].strip()
            return None
    return None


def _side_work(body):
    return (body.startswith("{") and _close(body, 0) == len(body) - 1
            and not re.search(r"\b(break|return|goto)\b|->\s*cancel\s*\(|\bchassis\s*->\s*set\s*\(", body)
            and not moves_robot(body))


def _top_split(cond, op):
    parts, depth, start, i = [], 0, 0, 0
    while i < len(cond):
        ch = cond[i]
        depth += (ch == "(") - (ch == ")")
        if depth == 0 and cond.startswith(op, i):
            parts.append(cond[start:i].strip())
            i += len(op)
            start = i
            continue
        i += 1
    parts.append(cond[start:].strip())
    return parts


def _dist_target(arg, poses):
    a = arg.strip()
    if poses and a in poses and poses[a] is not None:
        return poses[a][:2]
    m = _POSE_LIT.fullmatch(a)
    if m:
        vals = [_value(v) for v in parse._split_args(m.group(1))]
        if len(vals) >= 2 and None not in vals[:2]:
            return tuple(vals[:2])
    return None


def _cut(cond, name, poses=None):
    terms, unknown = [], []
    if len(_top_split(cond, "||")) > 1:
        return [], [cond]
    for term in _top_split(cond, "&&"):
        if re.fullmatch(re.escape(name) + r"\s*->\s*scheduled\(\s*\)", term):
            continue
        m = _TERM.fullmatch(term)
        if m:
            terms.append((m.group(1), m.group(2), float(m.group(3).replace(" ", ""))))
            continue
        m = _TERM_REV.fullmatch(term)
        if m:
            terms.append((m.group(3), _FLIP[m.group(2)], float(m.group(1).replace(" ", ""))))
            continue
        m = _DIST.fullmatch(term)
        at = _dist_target(m.group(1), poses) if m else None
        if at is not None:
            terms.append(("dist", m.group(2), float(m.group(3).replace(" ", "")), at))
            continue
        unknown.append(term)
    return terms, unknown


def _refs(code, name):
    return re.search(r"\b" + re.escape(name) + r"\b", code) is not None


def _is_cancel(code, name):
    n = re.escape(name)
    return re.fullmatch(r"(?:if\s*\(\s*" + n + r"\s*->\s*scheduled\(\s*\)\s*\)\s*\{?\s*)?" + n
                        + r"\s*->\s*cancel\(\s*\);\s*\}?", code) is not None


def _subsystem_await(code):
    m = re.fullmatch(r"await\((.*)\);", code)
    if m is None or not parse._balanced(m.group(1)):
        return None
    args = parse._split_args(m.group(1))
    if not args or len(args) > 2:
        return None
    m = re.fullmatch(r"(\w+)\s*->\s*(\w+)\s*\((.*)\)", args[0])
    if m is None or m.group(1) == "chassis" or not parse._balanced(m.group(3)):
        return None
    what = f"{m.group(1)}->{m.group(2)}"
    limits = []
    inner = parse._split_args(m.group(3))
    if m.group(2) in ("moveTo", "moveBy") and len(inner) >= 3:
        try:
            limits.append(("max_time", parse._float(inner[2])))
        except ValueError:
            pass
    if len(args) == 2:
        try:
            limits.append(("await timeout", parse._float(args[1]) / 1000.0))
        except ValueError:
            pass
    if not limits:
        return _time_step(0.0, f"{what}: time unknown (no max_time), counted as 0 s")
    label, t = min(limits, key=lambda lt: lt[1])
    return _time_step(t, f"{what}: up to {num(t)} s (its {label}, upper bound)")


def _push(code):
    m = re.fullmatch(r"chassis->set\((.*)\);", code)
    if m is None or not parse._balanced(m.group(1)):
        return None
    arg = m.group(1).strip()
    try:
        mv = parse._float(arg)
    except ValueError:
        return _time_step(0.0, push=arg)
    return _time_step(0.0, push=num(mv) if mv else "")


class _Flow:
    def __init__(self, stack, flags=None):
        self.stack, self.out, self.cmds, self.pending, self.live = stack, [], {}, {}, set()
        self.poses, self.flags, self.branches, self.returned = {}, dict(_ctx["flags"] if flags is None else flags), [], None
        self.cmd_pose, self.lifts, self.lift_uid, self.nums = {}, {}, {}, {}
        self.locked, self.cmd_lock = False, {}

    def _new(self, name):
        step = parse._step_from_call(self.cmds[name])
        if step is not None and self.cmd_lock.get(name):
            step.locked = True
        v = self.cmd_pose.get(name)
        if v is not None and step is not None:
            self._tag(step, v)
        return step

    def _tag(self, step, v):
        x, y, d = self.poses[v]
        if d is None:
            step.pose_lit = v
        else:
            step.brake = (x, y, d)

    def _lift(self, code):
        m = _DECL.fullmatch(code)
        if m:
            spec = _lift_spec(m.group(2))
            if spec is not None:
                self.lifts[m.group(1)] = spec
                return []
            return None
        for name, spec in self.lifts.items():
            if not _refs(code, name):
                continue
            n = re.escape(name)
            if re.fullmatch(n + r"\s*->\s*schedule\(\s*\);", code):
                out, self.lift_uid[name] = _lift_markers(spec)
                return out
            if re.fullmatch(r"await\(\s*" + n + r"\s*\);", code):
                out, self.lift_uid[name] = _lift_markers(spec, wait=True)
                return out
            cond = _loop(code)
            if cond is not None and re.search(n + r"\s*->\s*scheduled\(", cond):
                if len(_top_split(cond, "||")) > 1:
                    return [_marker("lift_wait", uid=self.lift_uid.get(name), note=f"lift wait '{cond}' not simulated, "
                                                                                    f"waited to the end of the move")]
                angle = None
                for term in _top_split(cond, "&&"):
                    if re.fullmatch(n + r"\s*->\s*scheduled\(\s*\)", term):
                        continue
                    a = re.fullmatch(r"lift\s*->\s*getAngle\(\s*\)\s*(<=|>=|<|>)\s*(.+)", term)
                    k = _value(a.group(2)) if a else None
                    if k is None:
                        return [_marker("lift_wait", uid=self.lift_uid.get(name),
                                        note=f"lift wait '{cond}' not simulated, waited to the end of the move")]
                    angle = (a.group(1), k)
                return [_marker("lift_wait", uid=self.lift_uid.get(name), angle=angle)]
            return []
        m = re.fullmatch(r"(.*)->\s*schedule\(\s*\);", code)
        if m:
            spec = _lift_spec(m.group(1))
            if spec is not None:
                return _lift_markers(spec)[0]
        m = re.fullmatch(r"await\((.*)\);", code)
        if m:
            spec = _lift_spec(m.group(1))
            if spec is not None:
                return _lift_markers(spec, wait=True)[0]
        return None

    def flush(self, keep=()):
        for name in [n for n in self.pending if n not in keep]:
            step = self.pending.pop(name)
            step.async_ = True
            step.name = name
            self.live.add(name)
            self.out.append(step)

    def statement(self, st):
        if self.returned:
            return True
        code = st["code"]
        self.flush({n for n in self.pending if _refs(code, n)})
        self.locked = False
        steps = self._steps(code, st)
        if steps is None:
            return False
        if self.locked:
            for s in steps:
                if s.kind.drivetrain:
                    s.locked = True
        self.out += steps
        return True

    def run(self, text):
        for st in parse._split(parse._lex(text), "stmt"):
            if st["code"] and not self.statement(st):
                return False
        return True

    def _branch(self, code, st):
        found = branch(st["raw"]) if re.match(r"if\b", code) else None
        if found is None:
            return None
        cond, then, other = found
        value = eval_cond(cond, self.flags)
        if value is None:
            return None
        self.out.append(_marker("branch", cond=cond, value=value))
        body = then if value else other
        self.branches.append((cond, value))
        ok = body is None or self.run(body)
        self.branches.pop()
        return [] if ok else None

    def _cmd(self, code, name):
        n = re.escape(name)
        if re.fullmatch(n + r"\s*->\s*schedule\(\s*\);", code):
            self.pending[name] = self._new(name)
            return []
        cond = _loop(code)
        waits = cond is not None and re.search(n + r"\s*->\s*scheduled\(", cond)
        if re.fullmatch(r"await\(\s*" + n + r"\s*\);", code) or (
                waits and re.fullmatch(n + r"\s*->\s*scheduled\(\s*\)", cond)):
            if name in self.pending:
                return [self.pending.pop(name)]
            if name in self.live:
                self.live.discard(name)
                return [_marker("wait_for")]
            return [] if waits else [self._new(name)]
        if _is_cancel(code, name):
            self.pending.pop(name, None)
            if name in self.live:
                self.live.discard(name)
                for s in reversed(self.out):
                    if getattr(s, "name", None) == name:
                        s.cancelled = True
                        break
                return [_marker("cancel")]
            return []
        if waits:
            step = self.pending.pop(name, None)
            if step is None and name in self.live:
                running = next((s for s in reversed(self.out) if getattr(s, "name", None) == name), None)
                if running is not None and getattr(running, "cut", None) is None:
                    running.cut = _cut(cond, name, self.poses) + (cond,)
                    return [_marker("wait_cut", name=name)]
            if step is None:
                return [_marker("wait_for", note=f"cutoff on an already running move not simulated: {cond}")]
            terms, unknown = _cut(cond, name, self.poses)
            step.cut = (terms, unknown, cond)
            step.name = name
            self.live.add(name)
            return [step]
        return None

    def _with_nums(self, code):
        for v, k in self.nums.items():
            code = re.sub(r"(?<![\w.>])" + re.escape(v) + r"\b(?!\s*[.(])", num(k), code)
        return code

    def _with_pose_vars(self, code):
        used = [v for v in self.poses if re.search(r"\b" + re.escape(v) + r"\s*\.\s*[xy]\b", code)]
        if not used:
            return code, None
        v = used[0]
        if len(used) > 1 or self.poses[v] is None:
            return code, v
        x, y, d = self.poses[v]
        code = re.sub(r"\b" + re.escape(v) + r"\s*\.\s*x\b", num(x), code)
        return re.sub(r"\b" + re.escape(v) + r"\s*\.\s*y\b", num(y), code), v

    def _steps(self, code, st):
        m = _WAIT.fullmatch(code)
        if m:
            return [parse._wait(m.group(1))]
        m = _FLAG.fullmatch(code)
        if m:
            self.flags[m.group(1)] = m.group(2) == "true"
            return []
        if code == "return;" or code.startswith("return "):
            reason = " and ".join(f"{c} is {'true' if v else 'false'}" for c, v in self.branches) or "return"
            self.returned = reason
            return [_marker("returns", reason=reason)]
        found = parse._start_pose(st)
        if found is not None:
            reason = " and ".join(f"{c} is {'true' if v else 'false'}" for c, v in self.branches)
            return [_time_step(0.0, pose=list(found[:3]), reason=reason)]
        done = self._branch(code, st)
        if done is not None:
            return done
        m = _NUMVAR.fullmatch(code)
        if m:
            self.nums[m.group(1)] = float(m.group(2).replace(" ", ""))
            return []
        m = _CHOICE.fullmatch(code)
        if m:
            yes = _compare(m.group(2))
            pick = m.group(3) if yes else m.group(4)
            self.nums[m.group(1)] = float(pick.replace(" ", ""))
            return [] if yes is not None else [
                _time_step(0.0, f"assumed {m.group(1)} = {pick} (the value after the ':')")]
        if self.nums and _MOTION.search(code):
            fixed = self._with_nums(code)
            if fixed != code:
                st = dict(st, code=fixed, raw=self._with_nums(st["raw"]))
                code = fixed
                self.locked = True
        m = _POSE_CTOR.fullmatch(code)
        if m:
            vals = [_value(v) for v in parse._split_args(m.group(2))]
            self.poses[m.group(1)] = (vals[0], vals[1], None) if len(vals) >= 2 and None not in vals[:2] else None
            return []
        m = _POSE_DECL.fullmatch(code)
        if m:
            rhs = m.group(2).strip()
            b, lit = _BRAKE.fullmatch(rhs), _POSE_LIT.fullmatch(rhs)
            vals = [_value(v) for v in (b.groups() if b else parse._split_args(lit.group(1)) if lit else [])]
            if b and None not in vals:
                self.poses[m.group(1)] = tuple(vals)
            elif lit and len(vals) >= 2 and None not in vals[:2]:
                self.poses[m.group(1)] = (vals[0], vals[1], None)
            else:
                self.poses[m.group(1)] = None
            return []
        done = self._lift(code)
        if done is not None:
            return done
        m = _DECL.fullmatch(code)
        if m:
            rhs = m.group(2).strip()
            if _MOTION.search(rhs):
                rhs2, v = self._with_pose_vars(rhs)
                step = parse._step_from_call(rhs2) if v is None or rhs2 != rhs else None
                if step is not None and step.kind.drivetrain:
                    self.cmds[m.group(1)], self.cmd_pose[m.group(1)] = rhs2, v
                    self.cmd_lock[m.group(1)] = self.locked
                    return []
                self.cmds[m.group(1)] = None
                why = f" (target {v} is computed by code the planner can't run)" if v is not None else ""
                return [_time_step(0.0, f"can't draw: {rhs}{why}")]
            return []
        for name in self.cmds:
            if _refs(code, name):
                return [] if self.cmds[name] is None else self._cmd(code, name)
        if _RESEED.fullmatch(code) or re.search(r"\bchassis\s*->\s*setPose\s*\(", code):
            short = code.rstrip(";") if len(code) <= 60 else code[:57] + "..."
            return [_time_step(0.0, f"pose re-seed ({short}): the pose may jump here, not drawn")]
        code2, pose_var = self._with_pose_vars(code) if _MOTION.search(code) else (code, None)
        if pose_var is not None:
            if code2 == code:
                return [_time_step(0.0, f"can't draw: {code.rstrip(';')} (target {pose_var} is computed by code "
                                        f"the planner can't run)")]
            item = parse._convert(dict(st, code=code2, raw=code2))
            if isinstance(item, Step) and item.kind.handle == "point":
                self._tag(item, pose_var)
                return [item]
            return [_time_step(0.0, f"can't draw: {code.rstrip(';')}")]
        item = parse._convert(st)
        if isinstance(item, Group):
            return list(item.steps)
        if item is not None:
            return [item]
        for parse_line in (_subsystem_await, _push):
            step = parse_line(code)
            if step is not None:
                return [step]
        name = call_name(code)
        if name is not None and name in _functions():
            return _expand(name, self.stack, self.flags, _call_args(code))
        if re.match(r"(if|for|while|switch|do|else)\b", code) and re.search(r"\bchassis->", code):
            return None
        if _MOTION.search(code):
            return [_time_step(0.0, f"can't draw: {code.rstrip(';')}")]
        return []


def _statements_steps(statements, stack, flags=None):
    flow = _Flow(stack, flags)
    for st in statements:
        if st["code"] and not flow.statement(st):
            return None
    flow.flush()
    return flow.out


def _expand(name, stack=(), flags=None, args=()):
    if name in stack or len(stack) > 8:
        return None
    found = _functions().get(name)
    if found is None:
        return None
    ret, params, body, _ = found
    body = _bind_params(name, params, body, args)
    bare = re.sub(r"//[^\n]*|/\*.*?\*/", "", body, flags=re.S)
    if not _MOTION.search(bare) and re.search(r"\b(setPose|reset_pose)\s*\(", bare):
        return [_time_step(0.0, f"pose re-seed ({name}()): the pose may jump here, not drawn")]
    m = re.search(r"drivetrain\s*\*\s*(\w+)", params)
    if m and m.group(1) != "chassis":
        body = re.sub(r"\b" + re.escape(m.group(1)) + r"\s*->", "chassis->", body)
    statements = parse._split(parse._lex(body), "stmt")
    stack = stack + (name,)
    if ret.startswith("Sequence"):
        ret_st = next((st for st in statements if st["code"].startswith("return new Sequence({")), None)
        found = None if ret_st is None else parse._sequence_elements(ret_st["raw"])
        out = None if found is None else _elements_steps(found[1], stack)
    else:
        out = _statements_steps(statements, stack, {})
    for s in out or []:
        if s.kind.handle == "point" and not hasattr(s, "src"):
            s.src = name
    return out


def _block_steps(text):
    statements = parse._split(parse._lex(text), "stmt")
    out = _statements_steps(statements, ())
    for s in out or []:
        if s.kind.handle == "point" and not hasattr(s, "src"):
            s.src = None
    return out


def _steps_for(text):
    try:
        name = call_name(text)
        return _expand(name, args=_call_args(text)) if name else _block_steps(text)
    except Exception:
        return None


def block_end(statements, i):
    """Index of the last statement of a schedule / poll / cancel block that starts with the Command* declaration
    statements[i], or None when statements[i] doesn't start one."""
    try:
        m = _DECL.fullmatch(statements[i]["code"])
        if m is None:
            return None
        step = parse._step_from_call(m.group(2).strip())
        if step is None or not step.kind.drivetrain:
            return None
        name, end, waited = m.group(1), i, False
        for k in range(i + 1, len(statements)):
            st = statements[k]
            code = st["code"]
            if not code:
                break
            if not _refs(code, name):
                if not waited or _plain(st) is False:
                    break
                continue
            cond = _loop(code)
            done = _is_cancel(code, name) or re.fullmatch(r"await\(\s*" + re.escape(name) + r"\s*\);", code) or (
                cond is not None and re.fullmatch(re.escape(name) + r"\s*->\s*scheduled\(\s*\)", cond))
            if re.fullmatch(re.escape(name) + r"\s*->\s*schedule\(\s*\);", code) or done:
                end = k
                waited = waited or bool(done and not _is_cancel(code, name))
                if done:
                    break
            elif cond is not None and re.search(re.escape(name) + r"\s*->\s*scheduled\(", cond):
                end, waited = k, True
            else:
                break
        if not waited:
            return None
        lines = [parse._dedent(st["raw"], st["indent"]) for st in statements[i:end + 1]]
        steps = _block_steps("\n".join(lines))
        if not steps or not any(s.kind.drivetrain for s in steps):
            return None
        return end
    except Exception:
        return None


def _plain(st):
    code = st["code"]
    if re.search(r"\bchassis->", code) or _DECL.fullmatch(code) or _loop(code) is not None:
        return False
    if parse._convert(st) is not None or helper_step(code) is not None:
        return False
    return True


def point_handles(text):
    steps = [s for s in _steps_for(text) or [] if hasattr(s, "src") and not getattr(s, "locked", False)]
    out = []
    for i, s in enumerate(steps):
        if getattr(s, "brake", None) and any(o.src == s.src and not getattr(o, "brake", None)
                                             and (o.params["x"], o.params["y"]) == s.brake[:2] for o in steps[i + 1:]):
            continue
        out.append(s)
    return out


def _masked(text):
    return "".join(" " * len(t) if k == "cm" else t for k, t in parse._lex(text))


def _arg_spans(masked, open_at):
    spans, depth, start = [], 0, open_at + 1
    for i in range(open_at, len(masked)):
        ch = masked[i]
        if ch in "([{":
            depth += 1
        elif ch in ")]}":
            depth -= 1
            if depth == 0:
                spans.append((start, i))
                return spans
        elif ch == "," and depth == 1:
            spans.append((start, i))
            start = i + 1
    return None


def _target_xy(s):
    return s.brake[:2] if getattr(s, "brake", None) else (s.params["x"], s.params["y"])


def _pattern_key(s):
    if getattr(s, "brake", None):
        return ("brake",)
    if getattr(s, "pose_lit", None):
        return ("pose", s.pose_lit)
    return ("call", s.type)


def _rewrite_xy(src, start, end, s, occ, x, y):
    if getattr(s, "brake", None):
        pattern, off = r"\bbrake_point\s*\(", 1
    elif getattr(s, "pose_lit", None):
        v = re.escape(s.pose_lit)
        pattern, off = r"\bPose\s+" + v + r"\s*\(|\b" + v + r"\s*=\s*Pose\s*\(", 0
    else:
        pattern, off = r"->\s*" + re.escape(s.kind.call.split("->", 1)[1]) + r"\s*\(", 0
    tx, ty = _target_xy(s)
    masked = _masked(src)
    for call in re.finditer(pattern, masked[start:end]):
        open_at = start + call.end() - 1
        spans = _arg_spans(masked, open_at)
        if not spans or len(spans) < off + 2:
            continue
        spans = spans[off:off + 2]
        try:
            cx, cy = (parse._float(src[a:b]) for a, b in spans)
        except ValueError:
            continue
        if cx != tx or cy != ty:
            continue
        if occ:
            occ -= 1
            continue
        new = src
        for (a, b), v in sorted(zip(spans, (x, y)), reverse=True):
            lead = len(src[a:b]) - len(src[a:b].lstrip())
            trail = len(src[a:b]) - len(src[a:b].rstrip())
            new = new[:a + lead] + num(v) + new[b - trail:]
        return new
    return None


def _target(text, index):
    pts = point_handles(text)
    if not 0 <= index < len(pts):
        return None, 0
    s = pts[index]
    occ = sum(1 for o in pts[:index] if o.src == s.src and _pattern_key(o) == _pattern_key(s)
              and _target_xy(o) == _target_xy(s))
    return s, occ


def is_block(text):
    return call_name(text) is None


def drag_point(text, index, x, y):
    """Moves handle `index` of a helper / block step. -> the step's new text when the point lives in the text
    itself (a block in the auton body), else None (the helper's own .cpp was rewritten, or nothing matched)."""
    try:
        s, occ = _target(text, index)
        if s is None:
            return None
        if s.src is None:
            return _rewrite_xy(text, 0, len(text), s, occ, x, y)
        _move_point(s, occ, x, y)
    except (OSError, ValueError, parse.ParseError):
        pass
    return None


def move_point_text(text, index, x, y):
    s, occ = _target(text, index)
    return None if s is None or s.src is not None else _rewrite_xy(text, 0, len(text), s, occ, x, y)


def move_point(text, index, x, y):
    try:
        s, occ = _target(text, index)
        return s is not None and s.src is not None and _move_point(s, occ, x, y)
    except (OSError, ValueError, parse.ParseError):
        return False


def pin_point(text, index):
    try:
        s, occ = _target(text, index)
    except (OSError, ValueError, parse.ParseError):
        return None
    if s is None or s.src is None or _functions().get(s.src) is None:
        return None
    path = _functions()[s.src][3]
    try:
        data = path.read_bytes()
    except OSError:
        return None
    return {"step": s, "occ": occ, "target": _target_xy(s), "path": path, "expected": data}


def _pinned(pin):
    s = pin["step"]
    tx, ty = pin["target"]
    if getattr(s, "brake", None):
        return SimpleNamespace(kind=s.kind, params=dict(s.params), brake=(tx, ty, s.brake[2]), src=s.src, type=s.type)
    return SimpleNamespace(kind=s.kind, params=dict(s.params, x=tx, y=ty), brake=None, src=s.src,
                           pose_lit=getattr(s, "pose_lit", None), type=s.type)


def move_pinned(pin, x, y):
    path, s = pin["path"], _pinned(pin)
    try:
        data = path.read_bytes()
    except OSError as e:
        return None, False, f"couldn't read {path.name}: {e}"
    outside = data != pin["expected"]
    src = data.decode("utf-8", "surrogateescape")
    m = next((m for m in parse._FUNC.finditer(src) if m.group(2) == s.src), None)
    if m is None:
        return data, outside, f"{s.src}() is gone from {path.name}"
    try:
        _, end = parse._function_end(src, m.end())
    except parse.ParseError:
        return data, outside, f"{s.src}() in {path.name} can't be read right now"
    new = _rewrite_xy(src, m.end(), end, s, pin["occ"], x, y)
    if new is None:
        tx, ty = pin["target"]
        return data, outside, (f"the point ({num(tx)}, {num(ty)}) in {s.src}() is gone from {path.name} "
                               f"(changed outside the planner)")
    out = new.encode("utf-8", "surrogateescape")
    if out != data:
        with open(path, "wb") as f:
            f.write(out)
    pin["expected"], pin["target"] = out, (float(num(x)), float(num(y)))
    _cache["sig"] = None
    return data, outside, None


def _move_point(s, occ, x, y):
    found = _functions().get(s.src)
    if found is None:
        return False
    path = found[3]
    with open(path, encoding="utf-8", errors="surrogateescape", newline="") as f:
        src = f.read()
    m = next((m for m in parse._FUNC.finditer(src) if m.group(2) == s.src), None)
    if m is None:
        return False
    _, end = parse._function_end(src, m.end())
    new = _rewrite_xy(src, m.end(), end, s, occ, x, y)
    if new is None:
        return False
    if new != src:
        with open(path, "w", encoding="utf-8", errors="surrogateescape", newline="") as f:
            f.write(new)
    return True


def helper_step(text):
    name = call_name(text)
    if name is None:
        return None
    if _steps_for(text) is None:
        return None
    return Step("helper", {"text": text}, False, "")


_NEG = {"<": "≥", ">": "≤", "<=": ">", ">=": "<"}


def _cond_text(terms):
    def one(t):
        if t[0] == "dist":
            return f"within {num(t[2])} in of ({num(t[3][0])}, {num(t[3][1])})" if t[1] in (">", ">=") else \
                f"distance to ({num(t[3][0])}, {num(t[3][1])}) {_NEG[t[1]]} {num(t[2])}"
        return f"{t[0]} {_NEG[t[1]]} {num(t[2])}"
    return " or ".join(one(t) for t in terms)


def describe(text):
    name = call_name(text)
    steps = _steps_for(text)
    if steps is None and not name:
        return "code: " + (text.strip().splitlines() or ["(empty)"])[0]
    steps = steps or []
    if name:
        notes = [s.params.get("note", "") for s in steps if s.type == "helper_time"]
        if any(s.kind.drivetrain for s in steps):
            extra = ""
        elif any(n.startswith("can't draw") for n in notes):
            extra = "   (can't draw its drive)"
        elif any(n.startswith("pose re-seed") for n in notes):
            extra = "   (pose re-seed)"
        else:
            extra = "   (no drive steps)"
        return f"helper: {name}(){extra}"
    if len(steps) == 1 and steps[0].type == "helper_time":
        q = steps[0].params
        if q.get("returns"):
            return "return"
        if q.get("pose"):
            x, y, h = q["pose"]
            return f"start ({num(x)}, {num(y)}, {num(h)}°)"
    first = next((s for s in steps if s.type == "helper_time" and s.params.get("branch")), None)
    if first is not None:
        out = f"if({first.params['cond']}): {'runs' if first.params['value'] else 'skipped'}"
        pose = next((s for s in steps if s.type == "helper_time" and s.params.get("pose")), None)
        if pose is not None:
            x, y, h = pose.params["pose"]
            out += f", starts at ({num(x)}, {num(y)}, {num(h)}°)"
        moves = sum(1 for s in steps if s.kind.drivetrain)
        if moves:
            out += f", {moves} drive steps"
        if any(s.type == "helper_time" and s.params.get("returns") for s in steps):
            out += ", then returns"
        return out
    move = next((s for s in steps if s.kind.drivetrain), None)
    if move is None:
        return "code block"
    out = move.kind.describe(move.params)
    terms, unknown, _ = getattr(move, "cut", ([], [], ""))
    if terms and not unknown:
        out += ("  stop at " if getattr(move, "cancelled", False) else "  wait for ") + _cond_text(terms)
    return out


def _term_value(term, x, y):
    if term[0] == "dist":
        return math.hypot(x - term[3][0], y - term[3][1])
    return x if term[0] == "x" else y


def _holds(term, x, y):
    op, k = term[1], term[2]
    v = _term_value(term, x, y)
    return {"<": v < k, ">": v > k, "<=": v <= k, ">=": v >= k}[op]


def _lerp(a, b, f):
    return tuple(p + (q - p) * f for p, q in zip(a, b))


def _crossing(prev, cur, terms):
    f = 1.0
    for term in terms:
        if _holds(term, cur[1], cur[2]):
            continue
        a, b = _term_value(term, prev[1], prev[2]), _term_value(term, cur[1], cur[2])
        span = b - a
        f = min(f, max(0.0, min(1.0, (term[2] - a) / span)) if span else 0.0)
    return f


def _apply_cut(samples, p, cut):
    """-> (samples up to where the poll loop exits, notes, samples of the rest of the move with times from 0)."""
    terms, unknown, cond = cut
    notes = []
    if unknown:
        notes.append(f"loop condition '{cond}' not simulated - drawn to the target, cutoff ignored")
        terms = []
    out = list(samples)
    stopped = False
    if terms:
        for k, cur in enumerate(out):
            if all(_holds(t, cur[1], cur[2]) for t in terms):
                continue
            if k == 0:
                out = out[:1]
                notes.append(f"already past {_cond_text(terms)} at the start: the loop exits at once")
            else:
                out = out[:k] + [_lerp(out[k - 1], cur, _crossing(out[k - 1], cur, terms))]
            stopped = True
            break
    if p.get("max_time") is not None:
        x0, y0 = out[0][1], out[0][2]
        moving = next((k for k, s in enumerate(out) if abs(s[1] - x0) > 1e-6 or abs(s[2] - y0) > 1e-6), None)
        drive_t0 = out[moving - 1][0] if moving else (out[-1][0] if moving is None else 0.0)
        limit = drive_t0 + p["max_time"]
        if out[-1][0] > limit + 1e-9:
            k = next(k for k, s in enumerate(out) if s[0] > limit)
            a, b = out[k - 1], out[k]
            out = out[:k] + [_lerp(a, b, (limit - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 1.0)]
            notes.append(f"max_time {num(p['max_time'])} s ends it before the cutoff")
            return out, notes, []
    if terms and not stopped:
        notes.append(f"never reaches {_cond_text(terms)}: runs to its target")
    rest = [(t - out[-1][0], x, y, h) for t, x, y, h in samples if t > out[-1][0]] if stopped else []
    return out, notes, rest


class _Track:
    """Pose samples on one clock: the auton thread's time `t`, and `free` = when the last chassis command ends
    (later than t while a scheduled move still runs next to waits and subsystem lines)."""

    def __init__(self, pose):
        self.samples, self.t, self.free = [(0.0, *pose)], 0.0, 0.0

    def stop_at(self, t):
        if self.samples[-1][0] <= t:
            return
        k = next(k for k, s in enumerate(self.samples) if s[0] > t)
        a, b = self.samples[k - 1], self.samples[k]
        self.samples = self.samples[:k] + [_lerp(a, b, (t - a[0]) / (b[0] - a[0]))]
        self.free = min(self.free, t)

    def add(self, samples, start):
        self.samples += [(start + t, x, y, h) for t, x, y, h in samples[1:] if t > 0]
        return start + (samples[-1][0] if samples else 0.0)


class _Lift:
    def __init__(self, base):
        self.base = base
        state = _ctx.get("lift") or {"pos": 0.0}
        self.move = state.get("move")
        self.pos0 = state.get("pos", 0.0)
        self.waited, self.notes = 0.0, []

    def pos(self, t):
        if self.move is None:
            return self.pos0
        t0, a, b, dur, _ = self.move
        f = 1.0 if dur <= 0 else max(0.0, min(1.0, (self.base + t - t0) / dur))
        return a + (b - a) * f

    def start(self, t, q):
        spec = q["spec"]
        cur = self.pos(t)
        if spec["arg"] is None:
            self.notes.append(f"{spec['text']}: target unknown, lift time not counted")
            self.move, self.pos0 = None, cur
            return
        target = cur + spec["arg"] if spec["rel"] else spec["arg"]
        dur = lift_time(target - cur, spec["speed"], spec["max_time"])
        self.move = (self.base + t, cur, target, dur, q["uid"])

    def wait(self, t, q):
        if q.get("note"):
            self.notes.append(q["note"])
        if self.move is None or (q.get("uid") is not None and self.move[4] != q["uid"]):
            return t
        t0, a, b, dur, _ = self.move
        end = t0 + dur - self.base
        angle = q.get("angle")
        if angle is not None and b != a:
            op, k = angle
            holds = lambda v: {"<": v < k, ">": v > k, "<=": v <= k, ">=": v >= k}[op]
            if not holds(self.pos(t)):
                return t
            f = (k - a) / (b - a)
            if 0.0 <= f <= 1.0:
                end = t0 + f * dur - self.base
        if end > t:
            self.waited += end - t
            return end
        return t

    def save(self, t):
        _ctx["lift"] = {"pos": self.pos(t), "move": self.move}


def _side(steps, t, lift, profile, pose):
    for s in steps:
        q = s.params
        if s.type == "helper_time":
            if q.get("lift"):
                lift.start(t, q)
            elif q.get("lift_wait"):
                t = lift.wait(t, q)
            else:
                t += q.get("s", 0.0)
        elif not s.kind.drivetrain:
            t += s.kind.simulate(pose, q, profile).t
    return t


def why_not(text):
    try:
        name = call_name(text)
        if name:
            found = _functions().get(name)
            if found is None:
                return f"{name}() isn't in src/Autons"
            ret, params, body, _ = found
            if ret.startswith("Sequence"):
                return f"{name}() returns a Sequence the planner can't read"
            statements = parse._split(parse._lex(body), "stmt")
            where = f" in {name}()"
        else:
            statements, where = parse._split(parse._lex(text), "stmt"), ""
        flow = _Flow((name,) if name else (), {})
        for st in statements:
            if st["code"] and not flow.statement(st):
                code = st["code"] if len(st["code"]) <= 70 else st["code"][:67] + "..."
                return f"can't follow '{code}'{where}"
        flow.flush()
        note = next((s.params["note"] for s in flow.out if s.type == "helper_time"
                     and s.params.get("note", "").startswith("can't draw")), None)
        if note:
            return note[len("can't draw: "):] if note.startswith("can't draw: ") else note
    except Exception as e:
        return f"error: {e}"
    return None


def moves_robot(text):
    code = re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S)
    if _MOTION.search(code):
        return True
    for name in re.findall(r"\b(\w+)\s*\(", code):
        if name in _functions() and name not in _NOT_HELPERS:
            body = _functions()[name][2]
            if _MOTION.search(re.sub(r"//[^\n]*|/\*.*?\*/", "", body, flags=re.S)):
                return True
    return False


def simulate(pose, p, profile):
    m = Motion(pose)
    steps = _steps_for(p["text"])
    if steps is None:
        why = why_not(p["text"]) or "the planner can't follow it"
        m.notes.append(f"can't draw this helper: {why}")
        return m
    tr, push = _Track(pose), None
    lift = _Lift(_ctx.get("t0", 0.0))
    forks, crossed = {}, {}
    m.marks = []
    try:
        for s in steps:
            q = s.params
            if s.type == "helper_time" and q.get("lift"):
                lift.start(tr.t, q)
                continue
            if s.type == "helper_time" and q.get("lift_wait"):
                tr.t = lift.wait(tr.t, q)
                continue
            if s.type == "helper_time" and q.get("wait_cut"):
                tr.t = max(tr.t, crossed.get(q["name"], tr.free))
                continue
            if s.type == "helper_time" and q.get("fork"):
                forks[q["uid"]] = _side(q["steps"], tr.t, lift, profile, tr.samples[-1][1:])
                continue
            if s.type == "helper_time" and q.get("join"):
                ends = [forks.pop(u, tr.t) for u in q["uids"]]
                tr.t = max([tr.t, tr.free] + ends)
                continue
            if s.type == "helper_time":
                if q.get("returns"):
                    m.returns = q["reason"]
                    break
                if q.get("pose"):
                    x, y, h = q["pose"]
                    if len(tr.samples) == 1 and tr.t == 0:
                        tr.samples = [(0.0, x, y, h % 360)]
                        m.start_pose = ((x, y, h % 360), q.get("reason", ""))
                    else:
                        tr.stop_at(tr.t)
                        tr.samples.append((tr.t + 1e-6, x, y, h % 360))
                        m.notes.append(f"pose set to ({num(x)}, {num(y)}, {num(h)}°) mid-route")
                    continue
                if q.get("wait_for"):
                    tr.t = max(tr.t, tr.free)
                elif q.get("cancel"):
                    tr.stop_at(tr.t)
                    tr.free = tr.t
                elif "push" in q:
                    if push is not None and push[1]:
                        m.notes.append(f"pushes at {push[1]} mV for ≈{tr.t - push[0]:.2f} s (drawn standing still)")
                    push = (tr.t, q["push"]) if q["push"] else None
                    continue
                tr.t += q.get("s", 0.0)
                if q.get("note"):
                    m.notes.append(q["note"])
                continue
            if not s.kind.drivetrain:
                tr.t += s.kind.simulate(tr.samples[-1][1:], q, profile).t
                continue
            tr.stop_at(tr.t)
            x, y, h = tr.samples[-1][1:]
            if getattr(s, "brake", None):
                bx, by, d = s.brake
                dist = ((bx - x) ** 2 + (by - y) ** 2) ** 0.5
                f = 0.0 if dist <= d else (dist - d) / dist
                q = dict(q, x=x + (bx - x) * f, y=y + (by - y) * f)
            sub = s.kind.simulate((x, y, h % 360), q, profile)
            samples, notes, rest = sub.samples, [n for n in sub.notes if "not simulated" not in n], []
            cut = getattr(s, "cut", None)
            if cut is not None:
                samples, extra, rest = _apply_cut(samples, q, cut)
                notes = [n for n in notes if not n.startswith("max time")] + extra
            start = tr.t
            end = tr.add(samples, tr.t)
            if cut is not None:
                crossed[getattr(s, "name", None)] = end
            what = s.kind.describe(s.params)
            if getattr(s, "brake", None):
                what += f"  (stops {num(s.brake[2])} in short)"
            if rest:
                tr.free = tr.add([(0.0, *samples[-1][1:])] + rest, end)
                if not getattr(s, "cancelled", False):
                    terms = cut[0] if cut else []
                    what += f"  (code goes on once {_cond_text(terms)})" if terms else ""
                    m.marks.append((start, tr.free, *tr.samples[-1][1:], what))
                elif end > start + 1e-6:
                    m.marks.append((start, end, *samples[-1][1:], what))
            else:
                tr.free = end
                if end > start + 1e-6:
                    m.marks.append((start, end, *tr.samples[-1][1:], what))
            if not getattr(s, "async_", False):
                tr.t = end
            m.notes += notes
        if push is not None and push[1]:
            m.notes.append(f"pushes at {push[1]} mV from ≈{push[0]:.2f} s until the next drive command")
        if tr.free > tr.t + 1e-6 and not getattr(m, "returns", None):
            m.notes.append("still driving when it returns: the next drive command takes over (drawn to its end here)")
    except Exception as e:
        m.notes.append(f"helper not simulated past an error: {e}")
    if lift.waited > 0.005:
        m.notes.append(f"lift waits ≈{lift.waited:.2f} s (lift model from logged runs)")
    m.notes += lift.notes
    lift.save(max(tr.t, tr.free))
    end_t = max(tr.t, tr.free, tr.samples[-1][0])
    if end_t > tr.samples[-1][0]:
        tr.samples.append((end_t, *tr.samples[-1][1:]))
    m.samples = tr.samples
    return m
