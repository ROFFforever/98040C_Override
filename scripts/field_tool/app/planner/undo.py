import difflib
import time
from dataclasses import dataclass, field

from app import field_config as cfg
from app.planner import store

LIMIT = 100
MERGE_S = 1.5


def tracked(plan_name):
    files = set(cfg.EXPORT_SRC_DIR.glob("*.cpp")) if cfg.EXPORT_SRC_DIR.exists() else set()
    return sorted(files | {store.cpp_path(plan_name), store.h_path(plan_name)})


def read(path):
    try:
        return path.read_bytes()
    except OSError:
        return None


def snapshot(paths):
    return {p: read(p) for p in paths}


@dataclass
class Entry:
    label: str
    files: dict
    key: object = None
    sel_before: object = None
    sel_after: object = None
    t: float = field(default_factory=time.monotonic)


class History:
    def __init__(self):
        self.undo, self.redo = [], []

    def push(self, entry):
        self.redo.clear()
        last = self.undo[-1] if self.undo else None
        if (last is not None and entry.key is not None and entry.key == last.key and entry.t - last.t < MERGE_S
                and all(last.files[p][1] == entry.files[p][0] for p in entry.files if p in last.files)):
            for p, (before, after) in entry.files.items():
                last.files[p] = (last.files[p][0] if p in last.files else before, after)
            last.files = {p: ba for p, ba in last.files.items() if ba[0] != ba[1]}
            last.t, last.sel_after = entry.t, entry.sel_after
            if not last.files:
                self.undo.pop()
            return
        self.undo.append(entry)
        del self.undo[:-LIMIT]


def _lines(data):
    return data.decode("utf-8", "surrogateescape").splitlines(keepends=True)


def _find_once(lines, needle):
    hits = [k for k in range(len(lines) - len(needle) + 1) if lines[k:k + len(needle)] == needle]
    return hits[0] if len(hits) == 1 else None


def rebase(current, src, dst):
    if current == src:
        return dst
    if current == dst:
        return dst
    if current is None or src is None or dst is None:
        raise ValueError("the file was created or deleted outside the planner")
    a, b, out = _lines(src), _lines(dst), _lines(current)
    ops = difflib.SequenceMatcher(None, a, b, autojunk=False).get_opcodes()
    for n in range(len(ops) - 1, -1, -1):
        tag, i1, i2, j1, j2 = ops[n]
        if tag == "equal":
            continue
        lo = ops[n - 1][1] if n > 0 else 0
        hi = ops[n + 1][2] if n + 1 < len(ops) else len(a)
        for ctx in (3, 2, 1, 0):
            pre, post = a[max(lo, i1 - ctx):i1], a[i2:min(hi, i2 + ctx)]
            needle = pre + a[i1:i2] + post
            k = _find_once(out, needle) if needle else None
            if k is not None:
                break
        else:
            raise ValueError("the lines it changed were edited outside the planner")
        start = k + len(pre)
        out = out[:start] + b[j1:j2] + out[start + i2 - i1:]
    return "".join(out).encode("utf-8", "surrogateescape")


def apply(entry, back):
    writes = {}
    for path, (before, after) in entry.files.items():
        frm, to = (after, before) if back else (before, after)
        try:
            writes[path] = rebase(read(path), frm, to)
        except ValueError as e:
            raise ValueError(f"{path.name} was changed outside the planner ({e})") from None
    for path, data in writes.items():
        if data is None:
            if path.exists():
                path.unlink()
        elif read(path) != data:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
    return list(writes)
