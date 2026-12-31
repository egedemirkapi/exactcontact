# exactcontact

Contact problems with exact answers, run on more than one physics engine.

A block is pushed, a face is twisted, a ball starts to roll. Rigid bodies with
Coulomb friction give each of these a known answer. This measures how far each
engine and setting is from it. Simulation only.

## Results

`python -m exactcontact`, MuJoCo 4.2.0 and Drake 1.60.0, CPU, 1 ms steps.
Each cell is measured / exact, so **1.00 is exact**.

| case | mujoco default | mujoco elliptic | drake point | drake hydroelastic | drake hydroelastic-fine |
|---|---|---|---|---|---|
| slide | 1.01 | 1.01 | 0.00 | 1.01 | 1.01 |
| slide-diagonal | **0.71** | 1.01 | **2.60** | 1.01 | 1.01 |
| twist-square | **1.71** | **1.86** | **0.00** | **0.88** | 1.01 |
| twist-disc | **1.33** | **1.51** | **0.00** | 1.01 | 1.01 |
| slide-and-twist | 1.06 | **1.24** | **>3** | **0.88** | 0.99 |
| tip | 1.00 | 0.98 | 0.97 | **0.81** | **0.83** |
| roll | 1.00 | 1.00 | 1.00 | 0.95 | 0.95 |
| coast | 1.00 | 1.00 | 1.00 | **0.81** | **0.81** |

For the first six cases the number is the largest load that leaves the body in
place, over the exact limit. A load that holds perfectly reads 1.01 (1 % is the
tolerance for "moved"). `roll` is the speed of a ball once it rolls (exact: 5/7 of
the start). `coast` is the share of that speed kept 0.4 s later (exact: all).

## What the differences are

**MuJoCo, twist.** A flat face touches at points on its rim, farther out than the
average point of the face, so it resists twisting too much. More in
[patchfriction](https://github.com/egedemirkapi/patchfriction).

**MuJoCo default, 45 degrees.** The pyramidal cone is weaker between its axes,
by 1/sqrt(2).

**Drake hydroelastic, square face.** Drake puts one friction point on each polygon
of the contact surface. It does not subdivide a `Box`, whatever `resolution_hint`
you give (the hint is documented as ignored for shapes that need no tessellation),
so the box has 16 such polygons in all and the square face reads 12 % low. The `-fine` column
gives the same box as a finely divided `Mesh`.

**Drake point contact.** One point cannot carry a flat face, so do not use it for
this. It can also break the friction limit: under a box pushed at three times the
limit, the default `lagged` approximation gives friction of 1.5 times the normal
force with mu = 0.5, and `sap` gives 0.49
(`python experiments/point_contact.py`). `lagged` bounds friction by the normal
force of the previous step, which likely explains it; we have not traced it further.

**Drake, tip, roll, coast.** These depend on how stiff the compliant floor is, and
that is our choice (1e7 Pa). Fine mesh:

| case | 1e6 Pa | 1e7 Pa | 1e8 Pa |
|---|---|---|---|
| tip | 0.69 | 0.83 | 0.91 |
| roll | 0.91 | 0.95 | 0.97 |
| coast | 0.63 | 0.81 | 0.90 |

The slide and twist cases move by at most 0.01 over that range, and so does every
number we reran with a 0.25 ms step (`python experiments/sensitivity.py`). A soft floor is a
different physical thing from a rigid one, so these three are not errors of Drake.

## What the exact answers assume

Rigid body, Coulomb friction with one coefficient, level floor, load applied
slowly. **A flat face has uniform pressure**, as on a bed of independent springs.
A hollow or curved real face does not, and then another number is right. The
derivations are in [`reference.py`](exactcontact/reference.py).

## Run it

```bash
pip install -e ".[mujoco,drake,test]"
python -m exactcontact              # all cases, about 2 minutes on one CPU core
python -m exactcontact twist-square # one case
pytest
```

One engine is enough; missing ones are skipped.

## Add a case or an engine

This is meant to grow. See [CONTRIBUTING.md](CONTRIBUTING.md).

- A **case** is one function in [`cases.py`](exactcontact/cases.py): a scene and its
  exact answer.
- An **engine** is one module with `simulate(scene, setting) -> Run`, in
  [`engines/`](exactcontact/engines).

Wanted: MuJoCo Warp, Newton, PhysX, Genesis, Bullet; an incline; impacts; a box
on two supports; a pinch grasp.

A setting that reads badly here may be fine for your task, and an engine's author
may know a better setting. Pull requests that add one are welcome.

## Related work

- [SimBenchmark](https://github.com/leggedrobotics/SimBenchmark) compares engines on
  rolling, bouncing and stability tasks. We found no flat-face twist case in it.
- [simbreak](https://github.com/rkparikh77/simbreak) checks MuJoCo against closed-form
  mechanics in 29 cases, many settings, convergence orders. MuJoCo only. Use it for
  depth on MuJoCo.
- [ContactBench](https://github.com/Simple-Robotics/ContactBench) and Le Lidec et al.,
  [Contact models in robotics](https://arxiv.org/abs/2304.06372), compare contact
  solvers on one shared back end rather than engines as shipped.
- [GAUGE](https://arxiv.org/abs/2608.05948) compares engines with measured data.

What this adds: the same exact case on engines as shipped, with flat-face friction
(twist, force with twist) included, and one function per case. That came from a
web search on 31 Dec 2026, which can miss things.
