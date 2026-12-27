"""Load, validate and override the YAML configuration, and derive seeded random generators."""
import copy
import hashlib
import json
import re
import zlib
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT = ROOT / "configs" / "default.yaml"
SOURCE = re.compile(r"^(assumed|(datasheet|repo|literature|measured):.+)$")


class Config:
    """Parameters addressed as ``cfg["section.name"]``, which returns the plain value."""

    def __init__(self, data):
        self.data = data
        self._validate()

    @classmethod
    def load(cls, overrides=None, path=DEFAULT):
        """Read the defaults, then apply ``{"section.name": value}`` overrides."""
        with open(path, encoding="utf-8") as f:
            cfg = cls(yaml.safe_load(f))
        return cfg.override(overrides or {})

    def _validate(self):
        for sec, params in self.data.items():
            for name, p in params.items():
                missing = {"value", "unit", "source", "note"} - set(p)
                if missing:
                    raise ValueError(f"{sec}.{name} lacks {sorted(missing)}")
                if not SOURCE.match(p["source"]):
                    raise ValueError(f"{sec}.{name} has unknown source '{p['source']}'")

    def __getitem__(self, key):
        sec, name = key.split(".")
        return self.data[sec][name]["value"]

    def override(self, values):
        """Return a copy with some values replaced. Unknown names are errors."""
        data = copy.deepcopy(self.data)
        for key, value in values.items():
            sec, name = key.split(".")
            if name not in data.get(sec, {}):
                raise KeyError(f"Unknown parameter {key}")
            data[sec][name]["value"] = value
        return Config(data)

    def rng(self, *names):
        """Independent, reproducible generator for a named purpose, e.g. ``rng("plot", 3)``."""
        return np.random.default_rng([self["run.seed"]] + [zlib.crc32(str(n).encode()) for n in names])

    def digest(self, keys):
        """Short hash of the given sections or parameters, used in cache names."""
        picked = {}
        for k in keys:
            picked[k] = self[k] if "." in k else {n: p["value"] for n, p in self.data[k].items()}
        return hashlib.sha256(json.dumps(picked, sort_keys=True).encode()).hexdigest()[:16]


def parameters_markdown(cfg):
    """Render docs/PARAMETERS.md from the configuration."""
    out = ["# Parameters", "", "Generated from `configs/default.yaml` by `python -m forestsim.config`. Do not edit.", ""]
    todo = []
    for sec, params in cfg.data.items():
        out += [f"## {sec}", "", "| Name | Value | Unit | Source | Note |", "| --- | --- | --- | --- | --- |"]
        for name, p in params.items():
            out.append(f"| {name} | {p['value']} | {p['unit']} | {p['source']} | {p['note'].replace('|', '/')} |")
            if p["source"] == "assumed" and p.get("role") != "choice":
                todo.append(f"- `{sec}.{name}` = {p['value']} {p['unit']}: {p['note'].replace('|', '/')}")
        out.append("")
    out += ["## To be replaced by measurement", "",
            "Assumed physical values. The most important tests are ranked in `HOW_IT_WORKS.md`, Hardware test list.", ""] + todo
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    (ROOT / "docs" / "PARAMETERS.md").write_text(parameters_markdown(Config.load()), encoding="utf-8")
