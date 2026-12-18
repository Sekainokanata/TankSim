"""Replace the 'inlet' patch entry of field files in processor*/TIME (binary-safe).
Usage: python set_inlet_bc.py CASE TIME FIELD 'new entry body'"""
import re, sys
from pathlib import Path
SIZE = {b"scalar": 8, b"vector": 24}

def replace_entry(b, name, body):
    m = re.search(rb"\n    " + name + rb"\s*\n    \{", b)
    if not m:
        raise ValueError("no entry")
    i = m.end(); j = i
    while True:
        lm = re.compile(rb"nonuniform List<(\w+)>\s*\n?(\d+)\s*\n?\(").search(b, j)
        em = b.find(b"\n    }", j)
        if lm and lm.start() < em:
            n = int(lm.group(2)); j = lm.end() + n * SIZE[lm.group(1)] + 1
            continue
        end = em + len(b"\n    }")
        break
    return b[:m.start()] + b"\n    " + name + b"\n    {\n        " + body.encode() + b"\n    }" + b[end:]

case, time, field, body = Path(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4]
for p in sorted(case.glob(f"processor*/{time}/{field}")):
    b = p.read_bytes(); p.write_bytes(replace_entry(b, b"inlet", body)); print("ok", p)
