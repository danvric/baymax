# Baymax Replica — Engineering Design and MuJoCo Simulation

An engineering design study and simulation project inspired by Baymax from *Big Hero 6* (2014). The repository explores a conceptual full-size humanoid design, a MuJoCo model, geometry assets, a bill of materials, and safety-oriented engineering documentation.

This is a **systems-integration design study**, not a new scientific result and not a completed physical robot.

## Scope

| In scope | Not implemented / out of scope |
|---|---|
| Conceptual 2.00 m full-size design | Medical diagnosis or clinical functions |
| Lightweight rigid internal frame and continuous inflatable outer shell | Physical prototype or manufacturing validation |
| 15-DOF primary model and a 17-DOF experimental ankle-roll variant | Continuous bipedal walking and closed-loop gait control |
| MuJoCo simulation, geometry assets, design notes, and safety analysis | Manipulating fingers, visual navigation, and full-body tactile sensing |

## Model baseline

| Item | Current design value |
|---|---|
| Target height | 2.00 m |
| Primary model | 15 DOF |
| Experimental variant | 17 DOF, adding ankle roll |
| Current simulated model mass | 34.2 kg (model input, not a measured physical mass) |
| Design mass ceiling | 50 kg |
| Structure concept | Lightweight rigid frame with an inflatable outer shell |
| Outer shell concept | Airtight TPU inner bladder and coated ripstop outer layer |

## Verification status

The repository includes model compilation checks, geometry checks, automated regression tests, and limited simulation tests. The two 15-DOF primary models passed the documented small-disturbance recovery tests using initial posture offsets of ±3° and angular velocities of ±0.1 rad/s over 12 seconds. The experimental 17-DOF variant has separate short-duration single-leg static-support tests.

These results are bounded to the current idealised simulation models. They do **not** establish robust balance, validated ZMP or friction-cone constraints, continuous walking, hardware performance, or real-world safety.

## Repository map

- `sim/` — MuJoCo models and simulation scripts.
- `model/` — generated geometry assets.
- `tests/` — model, geometry, and regression checks.
- `docs/` — engineering reports and design records.
- [QUICKSTART.md](QUICKSTART.md) — setup and verification commands.
- [DELIVERY.md](DELIVERY.md) — deliverables, boundaries, and limitations.
- [CHANGELOG.md](CHANGELOG.md) — recorded changes.

The detailed engineering reports are currently Chinese-language. The original Chinese overview is preserved in [README.zh-CN.md](README.zh-CN.md).

## Reproduce checks

```bash
make setup-dev
make verify
make diagnostics
```

Run the commands from the repository root. See [QUICKSTART.md](QUICKSTART.md) for the complete environment and workflow.

## Design integrity

The current work integrates and evaluates established methods and public references. It does not claim a novel robot architecture, a working physical system, or validated autonomous locomotion. Simulation outputs must not be presented as physical test results.
