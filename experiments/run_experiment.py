"""Run experiments in parallel. Finished trials are kept, so an interrupted run continues where it stopped.

Run: python -m experiments.run_experiment E8 E9          (or: all)
Per-tree results go to results/<id>/trees.csv. Then run: python -m experiments.report
"""
import argparse
import csv
import itertools
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from forestsim.config import ROOT, Config

PLOTS, SEEDS = 10, 10
ORDER = ("E8", "E9", "E4", "E5", "E3", "E6", "E2", "E1", "E7")      # order agreed with the team
TRIALS = ROOT / "cache" / "trials"
FIELDS = ("plot", "seed", "tree", "found", "false", "true_tape_mm", "true_area_mm", "dbh_mm", "dbh_a_mm", "dbh_b_mm",
          "arc_deg", "points", "mean_range_m", "low_coverage")
SHORT = {"pipeline.registration": {True: "alignment on", False: "alignment off"}}


@dataclass
class Entry:
    """One configuration of an experiment."""
    name: str
    overrides: dict
    seeds: int = SEEDS
    label: str = ""         # block or comparison it belongs to
    param: str = ""         # swept parameter, if any
    value: object = None

    def digest(self):
        """Identifies the simulated trial; equal configurations share results between experiments."""
        cfg = Config.load(self.overrides)
        return cfg.digest([s for s in cfg.data if s != "cache"])


@dataclass
class Job:
    """Work for one process: one plot, and configurations that share the same ray-cast scan."""
    plot: int
    keep_scan: bool
    runs: list = field(default_factory=list)        # (digest, overrides, seeds)


def load_spec(path):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def expand(spec):
    """All configurations of an experiment."""
    out = []
    for block in [spec, *spec.get("blocks", [])]:
        inherit = block is not spec and block.get("inherit", True)
        base = {**(spec.get("overrides") or {} if inherit else {}), **(block.get("overrides") or {})}
        seeds, label = block.get("seeds", spec.get("seeds", SEEDS)), block.get("label", "")
        for name, over in (block.get("cases") or {}).items():
            out.append(Entry(name, {**base, **over}, seeds, label))
        compare = block.get("compare") or {}
        for combo in itertools.product(*compare.values()):
            extra = dict(zip(compare, combo))
            tag = ", ".join([label] * bool(label) + [SHORT.get(k, {}).get(v, f"{k}={v}") for k, v in extra.items()])
            for param, values in (block.get("sweeps") or {}).items():
                for v in values:
                    name = f"{param}={v}" + (f", {tag}" if tag else "")
                    out.append(Entry(name, {**base, **extra, param: v}, seeds, tag, param, v))
    return out


def trial_file(digest, plot, seeds):
    return TRIALS / f"{digest}_p{plot}_n{seeds}.csv"


def find_trials(digest, plot, seeds):
    """Finished file with at least this many walks, or None. A walk is the same however many are run."""
    sizes = sorted(int(p.stem.rsplit("_n", 1)[1]) for p in TRIALS.glob(f"{digest}_p{plot}_n*.csv"))
    return next((trial_file(digest, plot, n) for n in sizes if n >= seeds), None)


def plan_jobs(entries, done=lambda d, p, n: find_trials(d, p, n) is not None):
    """Split all missing trials into jobs, running each distinct configuration once."""
    from forestsim.raycache import KEYS
    base = Config.load().digest([*KEYS, "layers.pointing"])
    unique, jobs, shared = {}, [], {}
    for e in entries:
        digest = e.digest()
        if digest not in unique or unique[digest].seeds < e.seeds:
            unique[digest] = e
    for digest, e in unique.items():
        seeds = e.seeds
        scan = Config.load(e.overrides).digest([*KEYS, "layers.pointing"])
        for plot in range(PLOTS):
            if done(digest, plot, seeds):
                continue
            if scan == base:
                jobs.append(Job(plot, True, [(digest, e.overrides, seeds)]))
            else:
                key = (scan, plot)
                if key not in shared:
                    shared[key] = Job(plot, False)
                    jobs.append(shared[key])
                shared[key].runs.append((digest, e.overrides, seeds))
    return jobs


def _start_worker():
    """Keep the laptop usable: run at low priority on Windows."""
    if sys.platform == "win32":
        import ctypes
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)


def _stay_awake():
    """Stop Windows from sleeping while this program runs; the screen may still turn off."""
    if sys.platform == "win32":
        import ctypes
        ctypes.windll.kernel32.SetThreadExecutionState(0x80000001)


def run_job(job):
    """Simulate and measure every walk of one job, then save the per-tree rows."""
    from forestsim.metrics import per_tree
    from forestsim.pipeline.run import measure_trees
    from forestsim.raycache import cast_scan
    from forestsim.sensor import draw_device, subray_directions
    from forestsim.simulate import make_device_output, scan_plot
    configs = [Config.load({**over, "cache.threads": 1}) for _, over, _ in job.runs]
    trees, traj, scan = scan_plot(configs[0], job.plot, keep=job.keep_scan)
    rows = {digest: [] for digest, _, _ in job.runs}
    for seed in range(max(n for _, _, n in job.runs)):
        this = scan
        if this is None:                # the scan depends on the individual sensor
            device = draw_device(configs[0], configs[0].rng("device", job.plot, seed))
            this = cast_scan(configs[0], trees, traj, directions=subray_directions(configs[0], device))[0]
        for cfg, (digest, _, seeds) in zip(configs, job.runs):
            if seed < seeds:
                out, truth = make_device_output(cfg, trees, traj, this, job.plot, seed)
                rows[digest] += per_tree(cfg, measure_trees(cfg, out), truth.trees, plot=job.plot, seed=seed)
    TRIALS.mkdir(parents=True, exist_ok=True)
    for digest, _, seeds in job.runs:
        path = trial_file(digest, job.plot, seeds)
        part = path.with_suffix(".part")
        with open(part, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(FIELDS)
            w.writerows([_cell(r, k) for k in FIELDS] for r in rows[digest])
        os.replace(part, path)
    return sum(n for _, _, n in job.runs)


def _cell(row, key):
    name, scale, digits = (key[:-3], 1e3, 2) if key.endswith("_mm") else (key[:-2], 1, 3) if key.endswith("_m") else (key, 1, None)
    v = row.get(name)
    return "" if v is None else int(v) if isinstance(v, bool) else round(v * scale, digits) if digits else v


def collect(name):
    """Join the trials of one experiment into results/<id>/trees.csv."""
    entries = expand(load_spec(ROOT / "configs" / "experiments" / f"{name}.yaml"))
    folder = ROOT / "results" / name
    folder.mkdir(parents=True, exist_ok=True)
    with open(folder / "trees.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(("config", "label", "param", "value", *FIELDS))
        for e in entries:
            digest = e.digest()
            for plot in range(PLOTS):
                with open(find_trials(digest, plot, e.seeds), newline="", encoding="utf-8") as g:
                    w.writerows([e.name, e.label, e.param, e.value, *r] for r in list(csv.reader(g))[1:]
                                if int(r[FIELDS.index("seed")]) < e.seeds)


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("experiments", nargs="+", help="E1 to E9, or all")
    p.add_argument("--workers", type=int, default=2, help="parallel processes; each needs about 1 GB of memory")
    p.add_argument("--plan", action="store_true", help="only show how many walks are left")
    a = p.parse_args()
    names = [n for n in ORDER if "all" in a.experiments or n in a.experiments]
    if not names or set(a.experiments) - set(ORDER) - {"all"}:
        p.error("experiments are E1 to E9, or all")
    for v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ[v] = "1"             # one core per process, so processes do not fight each other
    specs = {n: load_spec(ROOT / "configs" / "experiments" / f"{n}.yaml") for n in names}
    if a.plan:
        for n, spec in specs.items():
            jobs = plan_jobs(expand(spec))
            print(f"{n}: {len(expand(spec))} configurations, {sum(r[2] for j in jobs for r in j.runs)} walks left in {len(jobs)} jobs")
        return
    _stay_awake()
    start = time.time()
    for name, spec in specs.items():
        jobs = plan_jobs(expand(spec))
        total, count = sum(n for j in jobs for _, _, n in j.runs), 0
        workers = min(a.workers, spec.get("max_workers", a.workers))
        print(f"{name}: {total} walks to run in {len(jobs)} jobs, {workers} at a time", flush=True)
        with ProcessPoolExecutor(workers, initializer=_start_worker, max_tasks_per_child=25) as pool:
            for i, fut in enumerate(as_completed([pool.submit(run_job, j) for j in jobs]), 1):
                count += fut.result()
                if i % 5 == 0 or i == len(jobs):
                    print(f"{name}: {count}/{total} walks, {(time.time() - start) / 3600:.1f} h since start", flush=True)
        collect(name)
        print(f"{name}: done", flush=True)


if __name__ == "__main__":
    main()
