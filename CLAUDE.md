# ForestSim: rules for Claude Code

Read `SIMULATION_PLAN.md` fully before writing any code. It is the specification; follow it.

## Non-negotiable rules
1. **The pipeline (`forestsim/pipeline/`) must never read ground truth**: true tree positions, radii, hit IDs or true pose. Ground truth is used only in `forestsim/metrics.py`. A test in `tests/test_verification.py` must check this.
2. **Every parameter lives in `configs/default.yaml`** with `value`, `unit`, `source` and `note`. No magic numbers in code. Sources are `datasheet:<table>`, `repo:<file>`, `literature:<ref>`, `measured:<test>` or `assumed`. The datasheet is `docs/DS_vl53l9cx.pdf`.
3. **All randomness is seeded** from the config, so every result is reproducible.
4. **E0 verification tests must pass** before running any other experiment.
5. **The engine is headless.** No plotting or rendering inside the simulation loop; the viewer only reads exported data.
6. **Pass marks are fixed** (plan §2.1). Do not tune parameters or change the truth definition to pass. Report failures honestly in `results/SUMMARY.md`.
7. **Ground truth DBH = girth/π at 1.3 m.**

## Working style
- Windows laptop, Python 3.11, virtual environment in `.venv`. The folder path contains spaces and is synced by OneDrive: quote paths, and keep large intermediate files (ray caches) in a `cache/` folder that is excluded from git.
- Build in the order of the schedule in plan §12. After each stage, run the relevant check and tell the user what works and what doesn't.
- Write clear docstrings. Keep `docs/HOW_IT_WORKS.md` up to date in plain language: the team must be able to explain every step to examiners.
- When a design choice is not specified in the plan, choose the simplest option that keeps the plan's intent, and record it in `docs/HOW_IT_WORKS.md` under "Design decisions".
- Initialise a git repository and commit at each working stage.
