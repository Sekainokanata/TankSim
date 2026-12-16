"""Load dimension parameters with their provenance.

Every shape script reads dimensions only through this module, so that a
corrected value in the YAML file changes the geometry everywhere.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

PARAM_DIR = Path(__file__).resolve().parent.parent / "params"


@dataclass(frozen=True)
class Param:
    value: float
    unit: str
    status: str
    source: str


class Group:
    """Attribute access to one section of a parameter file."""

    def __init__(self, name: str, entries: dict[str, dict]):
        self._name = name
        self._entries = {k: Param(**v) for k, v in entries.items()}

    def __getattr__(self, key: str) -> float:
        try:
            return self._entries[key].value
        except KeyError as exc:
            raise AttributeError(f"{self._name}.{key} is not defined") from exc

    def param(self, key: str) -> Param:
        return self._entries[key]

    def items(self):
        return self._entries.items()


def load(name: str) -> dict[str, Group]:
    with open(PARAM_DIR / f"{name}.yaml", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    return {section: Group(section, entries) for section, entries in raw.items()}
