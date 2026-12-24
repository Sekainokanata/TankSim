"""Photographed ground, stones and plants from Poly Haven (CC0) -> data/polyhaven/. Which ones, and for what: tunisia.yaml, materials.

    python fetch_materials.py    (once, about 60 MB; each file is checked against the checksum of the site)
"""
from __future__ import annotations

import hashlib
import json
import urllib.request
from pathlib import Path

import yaml

HERE = Path(__file__).parent
DATA = HERE / "data" / "polyhaven"


def read(url: str) -> bytes:
    if not url.startswith(("https://api.polyhaven.com/", "https://dl.polyhaven.org/")):
        raise ValueError(url)
    with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "terrain-build/1.0"}), timeout=120) as answer:
        return answer.read()


def fetch(name: str, only_pictures: bool) -> int:
    files = json.loads(read(f"https://api.polyhaven.com/files/{name}"))
    if only_pictures:
        wanted = {f"{name}_{part}.jpg": files[key]["2k"]["jpg"] for part, key in (("color", "Diffuse"), ("normal", "nor_dx"), ("rough", "Rough"))}
    else:
        model = files["gltf"]["2k"]["gltf"]
        wanted = {f"{name}.gltf": model} | model["include"]
        if "Alpha" in files:                                 # not in the pictures of the model
            wanted[f"{name}_alpha.png"] = files["Alpha"]["2k"]["png"]
    total = 0
    for place, file in wanted.items():
        path = (DATA / name / place).resolve()
        if not path.is_relative_to(DATA.resolve()):
            raise ValueError(place)
        if not path.exists() or hashlib.md5(path.read_bytes()).hexdigest() != file["md5"]:
            data = read(file["url"])
            if hashlib.md5(data).hexdigest() != file["md5"]:
                raise RuntimeError(f"{file['url']}: broken")
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
        total += file["size"]
    return total


def main() -> None:
    materials = yaml.safe_load((HERE / "tunisia.yaml").read_text(encoding="utf-8"))["materials"]
    total = 0
    for group in ("ground", "models"):
        for entry in materials[group].values():
            total += fetch(entry["asset"], group == "ground")
            print(entry["asset"], f"{total / 1e6:.0f} MB")


if __name__ == "__main__":
    main()
