# exactcontact

Contact problems with exact answers, run on more than one physics engine.

A block is pushed, a face is twisted, a ball starts to roll. Rigid bodies with
Coulomb friction give each of these a known answer. This measures how far each
engine and setting is from it. Simulation only.

![A square block under twist: MuJoCo, MuJoCo Warp and Newton hold 1.7 to 1.9 times the exact
Coulomb torque, Drake hydroelastic 0.88 and 1.01](docs/twist.svg)

A flat square face is twisted until it turns. MuJoCo, MuJoCo Warp and Newton's XPBD and
semi-implicit solvers need 1.7 to 1.9 times the torque that Coulomb friction allows for a face
with uniform pressure. Drake's hydroelastic contact needs 0.88, or 1.01 with a finely divided
mesh. The picture is drawn by `python experiments/figure.py`.

Try one case, with MuJoCo alone:

```bash
git clone https://github.com/egedemirkapi/exactcontact && cd exactcontact
pip install -e ".[mujoco]" && python -m exactcontact twist-square
```

## Results

`python -m exactcontact`, MuJoCo 4.2.0, MuJoCo Warp 4.2.0, Drake 1.60.0 and
Newton 1.9.0, all on CPU, 1 ms steps.
Each cell is measured / exact, so **1.00 is exact**.

| case | mujoco default | mujoco elliptic | mujoco_warp default | mujoco_warp elliptic | drake point | drake hydroelastic | drake hydroelastic-fine | newton xpbd | newton semi_implicit |
|---|---|---|---|---|---|---|---|---|---|
| slide | 1.01 | 1.01 | 1.01 | 1.01 | **>3** | 1.01 | 1.01 | 1.01 | 1.01 |
| slide-diagonal | **0.71** | 1.01 | **0.71** | 1.01 | **2.60** | 1.01 | 1.01 | 1.01 | 1.01 |
| twist-square | **1.71** | **1.86** | **1.71** | **1.86** | **0.00** | **0.88** | 1.01 | **1.86** | **1.86** |
| twist-disc | **1.33** | **1.51** | **1.33** | **1.51** | **0.00** | 1.01 | 1.01 | **1.51** | **1.51** |
| slide-and-twist | 1.07 | **1.24** | 1.07 | **1.24** | **>3** | **0.88** | 0.99 | **1.23** | **1.23** |
| tip | 1.00 | 0.98 | 1.00 | 0.98 | 0.97 | **0.81** | **0.83** | 1.00 | **0.92** |
| roll | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | 0.95 | 0.95 | 1.00 | 1.00 |
| coast | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | **0.81** | **0.81** | 1.00 | 1.00 |

For the first six cases the number is the largest load that leaves the body in
place, over the exact limit. A load that holds perfectly reads 1.01 (1 % is the
tolerance for "moved"). `roll` is the speed of a ball once it rolls (exact: 5/7 of
the start). `coast` is the share of that speed kept 0.4 s later (exact: all).

## What the differences are

**MuJoCo Warp** gives the same two-decimal number as MuJoCo in all 16 cells, with
both settings. It is not a copy of the same computation: it works in float32 with
its own collision and solver code, and the trajectories of a sliding box drift apart
in its small bouncing. So what is said about MuJoCo below also showed up in the Warp
port. We ran it on CPU only; on a GPU it may differ.

At other time steps (`python experiments/warp_steps.py 0.002 0.00025`) the two stay
close. At 2 ms all 16 cells are within 0.003 of each other. At 0.25 ms they are
within 0.015: the largest gap is slide-and-twist with the elliptic cone, 1.26 in
MuJoCo and 1.24 in Warp, so there the two-decimal numbers are not all equal.

**MuJoCo, twist.** A flat face touches at points on its rim, farther out than the
average point of the face, so it resists twisting too much. More in
[patchfriction](https://github.com/egedemirkapi/patchfriction).

**MuJoCo, twist, default cone: the number depends on how the block faces.** The
pyramidal cone is stronger along its axes than between them, and the corners of a
twisted square can use that. Turned by an angle `a` from the world axes, four evenly loaded
corners can hold 1.31 (cos `a` + sin `a`) times the exact torque: 1.31 as the table's
block starts, 1.85 at 45 degrees. So the block does not stay still at 1.71. It turns
into a direction that holds more, and counts as held there at the end of the 2 s run
(`python experiments/twist_yaw.py`, a few seconds):

| largest twist held, square | 0 deg | 15 deg | 30 deg | 45 deg |
|---|---|---|---|---|
| default | 1.71 | 1.79 | 1.83 | 1.84 |
| elliptic | 1.86 | 1.86 | 1.86 | 1.86 |

| default, starting at 0 deg: load / exact | 1.28 | 1.40 | 1.60 |
|---|---|---|---|
| angle turned after 2 s, deg | 2 | 17 | 37 |

(The 2 degrees at 1.28 are the slow creep that a held block also shows at other
angles.) Read the 1.71 in the table as "at this orientation, this load ramp and this
run length": the block gets there with some speed and turns past the angle where it
would balance. With a 4 s ramp and an 8 s run the same case reads 1.82.
The elliptic cone, and the disc in either cone, did not change with the angle. MuJoCo
Warp read the same at 0 and 45 degrees with both cones.

No option we tried removes this (`python experiments/twist_settings.py`, about half a
minute): noslip, 1000 solver iterations, the CG and PGS solvers, `impratio` 100, other
integrators and stiffer contact leave the square at 1.71 / 1.86 and the disc within
0.02 of 1.33 / 1.51 (default / elliptic). Torsional friction (`condim` 4 or 6) only
adds to it. The time step does not matter either (`experiments/sensitivity.py`).

Moving the contact points does. Make the face that collides smaller, so that its rim
sits at the mean radius of the real face, and keep mass and inertia:

| elliptic cone | twist-square | twist-disc | slide-and-twist | tip |
|---|---|---|---|---|
| face as it is | **1.86** | **1.51** | **1.24** | 0.98 |
| rim at the mean radius | 1.01 | 1.01 | 0.98 | **0.51** |

The price is the last column: the body now stands on a narrower base and tips at
about half the load (0.54 with the default cone, which is what statics gives for that
base; the elliptic cone reads a little lower, not traced). It is a demonstration of the
cause, not a fix to use for a body that can tip. With the default pyramidal cone the
smaller face reads low instead (0.92, 0.86 and 0.81 for the first three). These numbers are MuJoCo 4.2.0. On 3.17.0,
which Python 3.10 gets, the disc cells move more (1.43 to 1.51 elliptic), and with
`solref` 0.002 the disc bounces on the floor at 1 ms, so the script prints 0.00 there.

**MuJoCo default, 45 degrees.** The pyramidal cone is weaker between its axes,
by 1/sqrt(2).

**Newton, twist.** `xpbd` and `semi_implicit` are Newton's own rigid body solvers,
with default parameters and contacts from its collision pipeline. They get four
contact points at the corners of the square and three on the rim of the disc, and
read what friction at those points gives: 1.85 and 1.5. Momentum balance on a
spinning box agrees. Newton's other solvers (MuJoCo, VBD, Kamino) are not run here.

**Newton `semi_implicit`, time step.** With the default contact damping (`kd` 100)
a box pushed at 5 % of its friction limit stays put at steps up to 1.4 ms, and at
1.5 ms it flips over. At 2 ms the slide and twist cases read 0.00. With `kd` 30
they read normally again at 2 ms. `xpbd` reads the same at 0.25, 1 and 2 ms, to within 0.02.

**Newton `semi_implicit`, disc with a stiffer contact.** With `ke` 10 times the
default, `twist-disc` reads 1.14 instead of 1.51. It is not a clean breakaway:
above the exact limit the disc turns slowly and unevenly while bouncing, which
trips the "still speeding up" test, and at 1.45 times the limit it tips over. With
the default `ke` it also turns there, about 1 cm/s at the rim, under the 0.1 m/s
that counts as moving. The
other seven cases move by at most 0.07 (`python experiments/newton_sensitivity.py`
prints all variants).

**Drake hydroelastic, square face.** Drake puts one friction point on each polygon
of the contact surface. It does not subdivide a `Box`, whatever `resolution_hint`
you give (the hint is documented as ignored for shapes that need no tessellation),
so the box has 16 such polygons in all and the square face reads 12 % low. The `-fine` column
gives the same box as a finely divided `Mesh`.

**Drake point contact.** One point cannot carry a flat face, so do not use it for
this. With the default `lagged` approximation and a 1 ms step it can also hold what
should slide. A box pushed at three times its friction limit should reach 18 m/s
in 2 s (`python experiments/point_contact.py`):

| `lagged`, step | 2 ms | 1 ms | 0.5 ms | 0.25 ms | 0.1 ms |
|---|---|---|---|---|---|
| speed after 2 s, m/s | 0.00 | 0.04 | 1.8 | 15.8 | 17.4 |
| friction / normal force (mu = 0.5) | 1.50 | 1.50 | 1.38 | 0.62 | 0.53 |

At 1 ms the single contact point moves by more than 1 cm in 65 % of the steps.
Drake's documentation of `DiscreteContactApproximation` says `lagged` has a weak
coupling of friction that can matter during impacts and strong transients. That is
the likely cause; we have not traced it further. At 1 ms `sap` and `similar` keep
friction near 0.5, but the box tumbles, which a rigid flat box would not. This is
why the table's `drake point` column is far from 1 on slides and twists, and no verdict on Drake:
use hydroelastic contact for flat faces. The 0.00 in the twist rows is expected: one
point has no lever arm, so nothing resists the torque.

**Drake, tip, roll, coast.** These depend on how stiff the compliant floor is, and
that is our choice (1e7 Pa). Fine mesh:

| case | 1e6 Pa | 1e7 Pa | 1e8 Pa |
|---|---|---|---|
| tip | 0.69 | 0.83 | 0.91 |
| roll | 0.91 | 0.95 | 0.97 |
| coast | 0.63 | 0.81 | 0.90 |

The slide and twist cases move by at most 0.02 over that range, and so does every
number we reran with a 0.25 ms step (`python experiments/sensitivity.py`). A soft floor is a
different physical thing from a rigid one, so these three are not errors of Drake.

## What the exact answers assume

Rigid body, Coulomb friction with one coefficient, level floor, load applied
slowly. **A flat face has uniform pressure**, as on a bed of independent springs.
A hollow or curved real face does not, and then another number is right. The
derivations are in [`reference.py`](exactcontact/reference.py).

## Run it

```bash
pip install -e ".[mujoco,warp,drake,newton,test]"
python -m exactcontact              # all cases, about 20 minutes here, mostly MuJoCo Warp
python -m exactcontact twist-square # one case
pytest
```

One engine is enough; missing ones are skipped.

The versions change the numbers. Newton 1.9.0 needs Python 3.11, so on 3.10 the
`newton` extra installs nothing and those columns are left out. With Newton 1.8.0
`xpbd` reads 2.12 on `twist-square` (1.86 in 1.9.0), 1.81 on `twist-disc` (1.51) and
1.34 on `slide-and-twist` (1.23). On 3.10 pip also picks older MuJoCo and
MuJoCo Warp (3.17.0: `twist-disc` and `slide-and-twist` differ by up to 0.02) and
Drake (1.51.1: the same cells as above).

## Add a case or an engine

This is meant to grow. See [CONTRIBUTING.md](CONTRIBUTING.md).

- A **case** is one function in [`cases.py`](exactcontact/cases.py): a scene and its
  exact answer.
- An **engine** is one module with `simulate(scene, setting) -> Run`, in
  [`engines/`](exactcontact/engines).

Wanted: PhysX, Genesis, Bullet, Newton's other solvers; an incline; impacts; a box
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
