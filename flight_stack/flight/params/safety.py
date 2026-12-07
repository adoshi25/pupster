"""Load the safety-critical parameter list (safety_params.yaml)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional

import yaml

SAFETY_FILE = Path(__file__).resolve().parent / "safety_params.yaml"


@dataclass(frozen=True)
class SafetyParam:
    name: str
    value: float
    reason: str
    doc: str
    verify: str
    alt_name: Optional[str] = None
    alt_value: Optional[float] = None
    optional: bool = False

    def names(self) -> List[str]:
        return [self.name] + ([self.alt_name] if self.alt_name else [])


def load_safety_list(path: Path = SAFETY_FILE) -> List[SafetyParam]:
    raw = yaml.safe_load(Path(path).read_text())
    out = []
    for item in raw:
        missing = {"name", "value", "reason", "doc", "verify"} - set(item)
        if missing:
            raise ValueError(f"{path}: entry {item.get('name')!r} is missing {sorted(missing)}")
        out.append(SafetyParam(name=item["name"], value=float(item["value"]), reason=item["reason"], doc=item["doc"],
                               verify=item["verify"], alt_name=item.get("alt_name"),
                               alt_value=None if item.get("alt_value") is None else float(item["alt_value"]),
                               optional=bool(item.get("optional", False))))
    return out


def request_names(safety: List[SafetyParam]) -> List[str]:
    """Every name to ask the flight controller for: old and 4.7 names (alt_name), so either firmware answers."""
    out: List[str] = []
    for p in safety:
        for n in p.names():
            if n not in out:
                out.append(n)
    return out
