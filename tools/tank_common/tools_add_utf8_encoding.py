"""Add encoding="utf-8" to text-mode read_text / write_text / open calls (dry run unless --apply)."""
import ast, sys, pathlib
SKIP_RECV = {"wave", "sf", "soundfile", "tarfile", "zipfile", "gzip", "bz2", "lzma", "Image", "os", "h5py",
             "webbrowser", "np", "numpy", "io", "codecs", "subprocess", "urllib", "request"}
def mode_of(call, pos_index):
    for k in call.keywords:
        if k.arg == "mode":
            return k.value.value if isinstance(k.value, ast.Constant) else "?"
    if len(call.args) > pos_index:
        a = call.args[pos_index]
        return a.value if isinstance(a, ast.Constant) and isinstance(a.value, str) else "?"
    return "r"
def targets(tree):
    for n in ast.walk(tree):
        if not isinstance(n, ast.Call): continue
        if any(k.arg == "encoding" for k in n.keywords): continue
        if any(k.arg is None for k in n.keywords): continue        # **kw: leave alone, report
        f = n.func
        if isinstance(f, ast.Attribute) and f.attr in ("read_text", "write_text"):
            yield n, f.attr
        elif isinstance(f, ast.Name) and f.id == "open":
            m = mode_of(n, 1)
            if m == "?": yield n, "open?"
            elif "b" not in m: yield n, "open"
        elif isinstance(f, ast.Attribute) and f.attr == "open":
            recv = f.value
            if isinstance(recv, ast.Name) and recv.id in SKIP_RECV: continue
            m = mode_of(n, 0)
            if m == "?": yield n, "Path.open?"
            elif "b" not in m: yield n, "Path.open"
def fix(path, apply):
    raw = path.read_bytes()
    try: tree = ast.parse(raw)
    except SyntaxError as e: print("SYNTAX", path, e); return 0
    lines = raw.splitlines(keepends=True)
    edits = []
    for n, kind in targets(tree):
        if kind.endswith("?"): print("CHECK", path, n.lineno, kind); continue
        L = n.end_lineno - 1; c = n.end_col_offset - 1          # byte offset of the closing paren
        assert lines[L][c:c+1] == b")", (path, n.lineno)
        # previous non-space byte before ')' (may be on earlier lines)
        li, ci = L, c - 1
        while True:
            while ci >= 0 and lines[li][ci:ci+1] in (b" ", b"\t", b"\r", b"\n"): ci -= 1
            if ci >= 0 or li == 0: break
            li -= 1; ci = len(lines[li]) - 1
        prev = lines[li][ci:ci+1]
        ins = b'encoding="utf-8"' if prev in (b"(", b",") else b', encoding="utf-8"'
        if prev == b",": ins = b' encoding="utf-8"'
        edits.append((L, c, ins, n.lineno, kind))
    for L, c, ins, ln, kind in sorted(edits, reverse=True):
        lines[L] = lines[L][:c] + ins + lines[L][c:]
    if edits and apply:
        new = b"".join(lines); ast.parse(new); path.write_bytes(new)
    return len(edits)
apply = "--apply" in sys.argv
root = pathlib.Path("/mnt/project-files")
mods = "tank_common tank_engine_v1 tank_track_sound tank_drivetrain_sound tank_aux_sound tank_propagation_sound tank_weapon_sound tank_interior_sound tank_sound_cpp tank_hull_model".split()
tot = 0; files = 0
for m in mods:
    for p in sorted((root / m).rglob("*.py")):
        if any(x in p.parts for x in ("__pycache__", "build", "out", "cache")): continue
        k = fix(p, apply)
        if k: files += 1; tot += k; print(f"{k:3d} {p.relative_to(root)}")
print("TOTAL", tot, "in", files, "files", "(applied)" if apply else "(dry run)")
