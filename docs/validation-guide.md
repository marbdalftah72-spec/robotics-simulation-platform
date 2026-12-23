# Validation Guide

This guide complements the README and existing documentation for **Robotics Simulation Platform** (2-D wheeled robot simulation: kinematics, lidar/camera/IMU sensors, A* pathfinding and control). It records checks that keep changes safe and test scenarios worth adding next.

## Validation checklist

- Fix the simulation time step in tests so kinematics are reproducible.
- Test sensors at range limits: no obstacle, maximum range, and obstacle touching the robot.
- Assert controller commands never exceed velocity/acceleration limits; A* must avoid inflated obstacle cells.

## Suggested test additions

- Drive to a goal in an empty world and assert final pose tolerance.
- Add a noise-seeded IMU drift test within documented bounds.

## Running the existing tests

From the repository root, run the project's documented test command. For `unittest`-style suites:

```bash
python -m unittest discover -s tests -v
```

If `pytest` is available, `python -m pytest -q` runs the same suite. A change is ready when the full suite passes and new behaviour ships with a test that fails without the change.

## Contribution notes

- Keep examples synthetic and self-contained; do not commit real personal data, credentials or private documents.
- Prefer small, focused commits stating the behaviour changed.
- Update README/API documentation in the same change whenever public behaviour changes.
