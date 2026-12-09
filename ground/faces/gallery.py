"""Who's who: enrolled people as face embeddings, stored locally, never in git.

Stores ONLY embeddings (numbers), not photos. Enrol only people who agreed; delete removes everything
for that person. Location: ~/.local/share/wavelock/faces/<name>.npy (+ index.json).

Matching (cosine similarity of unit vectors):
  - best score must clear `threshold` (default 0.45: stricter than OpenCV's 0.363 for SFace, because
    a false match sends the drone to the wrong person), AND
  - beat the runner-up person by `margin` (two similar-looking people -> no answer, not a guess).
"""

from __future__ import annotations

import json
import re
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

DEFAULT_DIR = Path.home() / ".local" / "share" / "wavelock" / "faces"
NAME_RE = re.compile(r"^[a-z][a-z0-9_-]{0,31}$")


@dataclass
class Match:
    name: str | None
    score: float
    runner_up: float
    best: str | None = None          # the closest person even when not confident enough to name


def normalise_name(name: str) -> str:
    n = name.strip().lower()
    if not NAME_RE.match(n):
        raise ValueError(f"bad name {name!r}: use letters/digits, start with a letter (e.g. andy)")
    return n


class Gallery:
    def __init__(self, root: Path = DEFAULT_DIR, threshold: float = 0.45, margin: float = 0.08):
        self.root = Path(root)
        self.threshold = threshold
        self.margin = margin
        self._people: dict[str, np.ndarray] = {}
        self.load()

    # ------------------------------------------------------------------ storage
    def load(self) -> None:
        self._people = {}
        if self.root.is_dir():
            for f in sorted(self.root.glob("*.npy")):
                self._people[f.stem] = np.load(f)

    def _write_index(self) -> None:
        idx = {n: {"embeddings": int(v.shape[0])} for n, v in self._people.items()}
        (self.root / "index.json").write_text(json.dumps({"updated": time.time(), "people": idx}, indent=1))

    def enroll(self, name: str, embeddings: list[np.ndarray]) -> int:
        name = normalise_name(name)
        if not embeddings:
            raise ValueError("no usable face found in the photos")
        self.root.mkdir(parents=True, exist_ok=True)
        new = np.stack([e / (np.linalg.norm(e) + 1e-9) for e in embeddings]).astype(np.float32)
        old = self._people.get(name)
        allv = new if old is None else np.concatenate([old, new])
        np.save(self.root / f"{name}.npy", allv)
        self._people[name] = allv
        self._write_index()
        return int(allv.shape[0])

    def delete(self, name: str) -> bool:
        name = normalise_name(name)
        f = self.root / f"{name}.npy"
        existed = f.exists()
        f.unlink(missing_ok=True)
        self._people.pop(name, None)
        if self.root.is_dir():
            self._write_index()
        return existed

    def people(self) -> dict[str, int]:
        return {n: int(v.shape[0]) for n, v in self._people.items()}

    def __len__(self) -> int:
        return len(self._people)

    # ------------------------------------------------------------------ matching
    def match(self, emb: np.ndarray) -> Match:
        if not self._people:
            return Match(None, 0.0, 0.0)
        e = emb / (np.linalg.norm(emb) + 1e-9)
        scores = sorted(((float(np.max(v @ e)), n) for n, v in self._people.items()), reverse=True)
        best, name = scores[0]
        runner = scores[1][0] if len(scores) > 1 else 0.0
        if best >= self.threshold and best - runner >= self.margin:
            return Match(name, best, runner, name)
        return Match(None, best, runner, name)
