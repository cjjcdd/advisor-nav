"""Load the sample runs in data/runs/ and score them against their reference path."""
import json
from dataclasses import dataclass
from pathlib import Path as FsPath

import numpy as np

from .path import Path, wrap

ROOT = FsPath(__file__).resolve().parents[1]


@dataclass
class Run:
    name: str
    info: dict
    log: dict          # column -> np.ndarray, see tools/export_runs.py
    path: Path

    @property
    def label(self):
        return f"{self.info['date']} {self.info['start_local'][:5]}"


def load_run(d):
    d = FsPath(d)
    info = json.loads((d / "run.json").read_text())
    arr = np.genfromtxt(d / "log.csv", delimiter=",", names=True)
    log = {k: np.asarray(arr[k], float) for k in arr.dtype.names}
    return Run(d.name, info, log, Path(info["path"]))


def load_runs(root=ROOT / "data" / "runs"):
    return [load_run(d) for d in sorted(FsPath(root).iterdir()) if (d / "run.json").exists()]


def score(t, x, y, psi, path, duty=None, accept_radius=1.5):
    """Path-following metrics of one trajectory.

    xte        signed cross-track error to the progress-aware projection [m]
    progress   furthest arc length reached / path length (the run stops with < accept_radius of path left)
    e_psi      heading minus path tangent [deg]
    """
    i, idx, xte, tan = 0, [], [], []
    for xk, yk in zip(x, y):
        i, e, tk = path.project(xk, yk, i)
        idx.append(i); xte.append(e); tan.append(tk)
    idx, xte, tan = np.array(idx), np.array(xte), np.array(tan)
    e_psi = np.degrees(wrap(np.asarray(psi) - tan))
    reached = path.S[idx].max() / path.length
    moving = np.ones_like(t, bool) if duty is None else np.asarray(duty) > 0.5
    return dict(
        duration_s=float(t[-1] - t[0]),
        path_m=path.length,
        progress=float(reached),
        completed=bool((1.0 - reached) * path.length <= accept_radius + 0.1),   # the run stops with < 1.5 m of path left
        xte_rms=float(np.sqrt(np.mean(xte[moving] ** 2))),
        xte_p95=float(np.percentile(np.abs(xte[moving]), 95)),
        xte_max=float(np.abs(xte[moving]).max()),
        within_1m=float(np.mean(np.abs(xte[moving]) <= 1.0)),
        heading_rms_deg=float(np.sqrt(np.mean(e_psi[moving] ** 2))),
        heading_med_deg=float(np.median(np.abs(e_psi[moving]))),
    ), dict(xte=xte, e_psi=e_psi, idx=idx)
