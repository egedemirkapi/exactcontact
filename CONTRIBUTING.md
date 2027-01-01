# Contributing

## A new case

In `exactcontact/cases.py`, add a function that returns a `Case` and list it in
`CASES`.

- `kind="hold"`: `scene(ratio)` builds the body with `ratio` times the exact limit
  load. The exact answer is 1.
- `kind="value"`: `scene()` builds it, `value(scene, run)` reads one number, and
  `exact` is what it should be. If `exact` is 0 the table shows the value itself,
  so say its unit in the README.

The exact answer goes in `reference.py` with its derivation or a source, and with a
test that does not use a simulator.

## A new engine

Add `exactcontact/engines/<name>.py` with `SETTINGS` and
`simulate(scene, setting) -> Run`, and put the name in `NAMES`. Use the mass,
inertia, friction and loads from the scene. Say in the module what each setting is.

Before believing a surprising number: check the momentum balance, refine the mesh
and the time step, and vary the parameters you chose.

## Before a pull request

`pytest` and `ruff check .` pass. Put the new numbers and the engine versions in
the description.
