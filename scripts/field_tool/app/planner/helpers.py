import re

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

_cache = {"sig": None, "funcs": {}}


def _functions():
    files = sorted(cfg.EXPORT_SRC_DIR.glob("*.cpp")) if cfg.EXPORT_SRC_DIR.exists() else []
    sig = []
    for f in files:
        try:
            sig.append((f.name, f.stat().st_mtime_ns))
        except OSError:
            pass
    sig = tuple(sig)
    if sig == _cache["sig"]:
        return _cache["funcs"]
    funcs = {}
    for f in files:
        try:
            text = f.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        for m in parse._FUNC.finditer(text):
            try:
                body, _ = parse._function_end(text, m.end())
            except parse.ParseError:
                continue
            funcs.setdefault(m.group(2), (re.sub(r"\s+", "", m.group(1)), m.group(3), "".join(t for _, t in body), f))
    _cache["sig"], _cache["funcs"] = sig, funcs
    return funcs


def call_name(text):
    code = parse._squash(re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S)).rstrip(";").strip()
    m = re.fullmatch(r"await\((.*)\)", code)
    if m and parse._balanced(m.group(1)):
        code = m.group(1).strip()
    m = re.fullmatch(r"(\w+)\s*\((.*)\)", code)
    if m is None or m.group(1) in _NOT_HELPERS or not parse._balanced(m.group(2)):
        return None
    return m.group(1)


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
        return moving[0] if moving else []
    step = parse._step_from_call(code)
    if step is not None:
        return [step]
    name = call_name(code)
    if name is not None and name in _functions():
        return _expand(name, stack)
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
            if _LOOP_BODY.fullmatch(code[i + 1:].strip()):
                return code[at + 1:i].strip()
            return None
    return None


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


def _cut(cond, name):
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


def _tail(step, end=False):
    tail = _time_step(0.0, tail=True, end=end)
    tail.of = step
    return tail


class _Flow:
    def __init__(self, stack):
        self.stack, self.out, self.cmds, self.pending, self.running = stack, [], {}, {}, {}

    def _new(self, name):
        return parse._step_from_call(self.cmds[name])

    def _add(self, steps):
        if any(s.kind.drivetrain for s in steps):
            self.running.clear()
        self.out += steps

    def flush(self, keep=(), end=False):
        for name in [n for n in self.pending if n not in keep]:
            self._add([self.pending.pop(name)])
        if end:
            for name in list(self.running):
                self.out.append(_tail(self.running.pop(name), True))

    def statement(self, st):
        code = st["code"]
        self.flush({n for n in self.pending if _refs(code, n)})
        steps = self._steps(code, st)
        if steps is None:
            return False
        self._add(steps)
        return True

    def _steps(self, code, st):
        m = _WAIT.fullmatch(code)
        if m:
            return [parse._wait(m.group(1))]
        m = _DECL.fullmatch(code)
        if m:
            step = parse._step_from_call(m.group(2).strip())
            if step is not None and step.kind.drivetrain:
                self.cmds[m.group(1)] = m.group(2).strip()
            return []
        for name in self.cmds:
            if not _refs(code, name):
                continue
            if re.fullmatch(re.escape(name) + r"\s*->\s*schedule\(\s*\);", code):
                self.pending[name] = self._new(name)
                return []
            cond = _loop(code)
            waits = cond is not None and re.search(re.escape(name) + r"\s*->\s*scheduled\(", cond)
            if re.fullmatch(r"await\(\s*" + re.escape(name) + r"\s*\);", code) or (
                    waits and re.fullmatch(re.escape(name) + r"\s*->\s*scheduled\(\s*\)", cond)):
                if name in self.running:
                    return [_tail(self.running.pop(name))]
                step = self.pending.pop(name, None)
                if step is None and not waits:
                    step = self._new(name)
                return [step] if step is not None else []
            if _is_cancel(code, name):
                self.pending.pop(name, None)
                step = self.running.pop(name, None)
                if step is not None:
                    step.cancelled = True
                return []
            if waits:
                step = self.pending.pop(name, None)
                if step is None:
                    return []
                terms, unknown = _cut(cond, name)
                step.cut = (terms, unknown, cond)
                self.out.append(step)
                self.running[name] = step
                return []
            return None
        if self.running and re.search(r"\bchassis->", code) and not _push(code) and not parse._convert(st):
            return None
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
            return _expand(name, self.stack)
        if re.match(r"(if|for|while|switch|do|else)\b", code) and re.search(r"\bchassis->", code):
            return None
        return []


def _statements_steps(statements, stack):
    flow = _Flow(stack)
    for st in statements:
        if st["code"] and not flow.statement(st):
            return None
    flow.flush(end=True)
    return flow.out


def _expand(name, stack=()):
    if name in stack or len(stack) > 8:
        return None
    found = _functions().get(name)
    if found is None:
        return None
    ret, params, body, _ = found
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
        out = _statements_steps(statements, stack)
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
        return _expand(name) if name else _block_steps(text)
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
    return [s for s in _steps_for(text) or [] if hasattr(s, "src")]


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


def _rewrite_xy(src, start, end, s, occ, x, y):
    method = s.kind.call.split("->", 1)[1]
    masked = _masked(src)
    for call in re.finditer(r"->\s*" + re.escape(method) + r"\s*\(", masked[start:end]):
        open_at = start + call.end() - 1
        spans = _arg_spans(masked, open_at)
        if not spans or len(spans) < 2:
            continue
        try:
            cx, cy = (parse._float(src[a:b]) for a, b in spans[:2])
        except ValueError:
            continue
        if cx != s.params["x"] or cy != s.params["y"]:
            continue
        if occ:
            occ -= 1
            continue
        new = src
        for (a, b), v in sorted(zip(spans[:2], (x, y)), reverse=True):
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
    occ = sum(1 for o in pts[:index] if o.src == s.src and o.type == s.type
              and o.params["x"] == s.params["x"] and o.params["y"] == s.params["y"])
    return s, occ


def is_block(text):
    return call_name(text) is None


def move_point_text(text, index, x, y):
    """A schedule / poll block's text with handle `index` moved to (x, y), or None."""
    s, occ = _target(text, index)
    if s is None:
        return None
    return _rewrite_xy(text, 0, len(text), s, occ, x, y)


def move_point(text, index, x, y):
    try:
        return _move_point(text, index, x, y)
    except (OSError, ValueError, parse.ParseError):
        return False


def _move_point(text, index, x, y):
    s, occ = _target(text, index)
    if s is None:
        return False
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
    return " or ".join(f"{a} {_NEG[op]} {num(k)}" for a, op, k in terms)


def describe(text):
    name = call_name(text)
    steps = _steps_for(text) or []
    if name:
        extra = "" if any(s.kind.drivetrain for s in steps) else "   (no drive steps yet)"
        return f"helper: {name}(){extra}"
    move = next((s for s in steps if s.kind.drivetrain), None)
    if move is None:
        return "code block"
    out = move.kind.describe(move.params)
    terms, unknown, _ = getattr(move, "cut", ([], [], ""))
    if terms and not unknown:
        out += ("  stop at " if getattr(move, "cancelled", False) else "  wait for ") + _cond_text(terms)
    return out


def _holds(term, x, y):
    axis, op, k = term
    v = x if axis == "x" else y
    return {"<": v < k, ">": v > k, "<=": v <= k, ">=": v >= k}[op]


def _lerp(a, b, f):
    return tuple(p + (q - p) * f for p, q in zip(a, b))


def _crossing(prev, cur, terms):
    f = 1.0
    for axis, op, k in terms:
        if _holds((axis, op, k), cur[1], cur[2]):
            continue
        i = 1 if axis == "x" else 2
        span = cur[i] - prev[i]
        f = min(f, max(0.0, min(1.0, (k - prev[i]) / span)) if span else 0.0)
    return f


def _apply_cut(samples, p, cut):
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
                notes.append(f"already past {_cond_text(terms)} at the start: cancelled at once")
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
    rest = samples[len(out) - 1:] if stopped else []
    return out, notes, [(t - out[-1][0], x, y, h) for t, x, y, h in rest if t > out[-1][0]]


def simulate(pose, p, profile):
    m = Motion(pose)
    steps = _steps_for(p["text"])
    if steps is None:
        m.notes.append("custom code - not simulated")
        return m
    push = None
    try:
        for s in steps:
            if s.type == "helper_time" and s.params.get("tail"):
                rest = getattr(s.of, "rest", [])
                if rest:
                    t0 = m.t
                    m.samples += [(t0 + t, sx, sy, sh) for t, sx, sy, sh in rest]
                    if s.params.get("end"):
                        m.notes.append("its drive is still running when this code ends (drawn to the end here)")
                continue
            if s.type == "helper_time" and "push" in s.params:
                if push is not None and push[1]:
                    m.notes.append(f"pushes at {push[1]} mV for ≈{m.t - push[0]:.2f} s (drawn standing still)")
                push = (m.t, s.params["push"]) if s.params["push"] else None
                continue
            x, y, h = m.pose
            sub = s.kind.simulate((x, y, h % 360), s.params, profile)
            samples, notes = sub.samples, [n for n in sub.notes if "not simulated" not in n]
            cut = getattr(s, "cut", None)
            if cut is not None:
                samples, extra, s.rest = _apply_cut(samples, s.params, cut)
                if getattr(s, "cancelled", False):
                    s.rest = []
                notes = [n for n in notes if not n.startswith("max time")] + extra
            t0 = m.t
            m.samples += [(t0 + t, sx, sy, sh) for t, sx, sy, sh in samples[1:]]
            m.notes += notes
        if push is not None and push[1]:
            m.notes.append(f"pushes at {push[1]} mV from ≈{push[0]:.2f} s to the end (no chassis->set(0))")
    except Exception as e:
        m.notes.append(f"helper not simulated past an error: {e}")
    return m
