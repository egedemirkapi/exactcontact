"""Draw docs/twist.svg, the picture at the top of the README, from a fresh run.

    python experiments/figure.py          # about 10 minutes, mostly MuJoCo Warp

It runs the twist-square case on the engines the README compares, so all four
have to be installed. Drake point contact is left out: one point cannot resist a
twist, so its 0.00 says nothing about the friction of a face.
"""
import sys
from functools import partial
from importlib.metadata import version
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from exactcontact import engines
from exactcontact.cases import CASES
from exactcontact.measure import measure

ROWS = (
    ("mujoco", "default", "MuJoCo, default"),
    ("mujoco", "elliptic", "MuJoCo, elliptic cone"),
    ("mujoco_warp", "default", "MuJoCo Warp, default"),
    ("mujoco_warp", "elliptic", "MuJoCo Warp, elliptic cone"),
    ("newton", "xpbd", "Newton, XPBD"),
    ("newton", "semi_implicit", "Newton, semi-implicit"),
    ("drake", "hydroelastic", "Drake, hydroelastic"),
    ("drake", "hydroelastic-fine", "Drake, hydroelastic, fine mesh"),
)

WIDTH, LEFT, RIGHT, TOP, STEP, BAR = 720, 230, 660, 108, 34, 20
SCALE = (RIGHT - LEFT) / 2.0  # pixels per 1.00; the axis ends at 2.00
INK, MUTED, GRID, BLUE, PAPER = "#0b0b0b", "#52514e", "#e4e3df", "#2a78d6", "#fcfcfb"


def text(x, y, words, size=13, color=INK, anchor="start", weight=400):
    return (f'<text x="{x:g}" y="{y:g}" font-size="{size}" fill="{color}" '
            f'text-anchor="{anchor}" font-weight="{weight}">{words}</text>')


def bar(y, value):
    """Square at the baseline, rounded at the data end."""
    w, r = value * SCALE, 4
    return (f'M{LEFT} {y}h{w - r:.1f}q{r} 0 {r} {r}v{BAR - 2 * r}q0 {r} -{r} {r}'
            f'h-{w - r:.1f}z')


def render(values, versions):
    end = TOP + STEP * len(values)
    height = end + 78
    out = [
        (f'<svg xmlns="http://www.w3.org/2000/svg" width="{WIDTH}" height="{height}" '
         f'viewBox="0 0 {WIDTH} {height}" font-family="system-ui, sans-serif">'),
        f'<rect width="{WIDTH}" height="{height}" fill="{PAPER}"/>',
        text(24, 34, "How hard must you twist a flat block before it turns?", 18, weight=600),
        text(24, 56, "Torque at which each simulated square block turns, divided by the exact "
             "Coulomb answer.", color=MUTED),
        text(24, 74, "1.00 is exact. Above 1, the simulated block holds more than friction "
             "allows.", color=MUTED),
    ]
    for tick in (0.0, 0.5, 1.5, 2.0):
        x = LEFT + tick * SCALE
        out.append(f'<path d="M{x:g} {TOP - 8}V{end}" stroke="{GRID}"/>')
        out.append(text(x, end + 18, f"{tick:.1f}", 12, MUTED, "middle"))
    exact = LEFT + SCALE
    out.append(f'<path d="M{exact:g} {TOP - 12}V{end}" stroke="{INK}" stroke-width="2" '
               'stroke-dasharray="5 4"/>')
    for i, ((engine, setting, label), value) in enumerate(zip(ROWS, values)):
        y = TOP + STEP * i + (STEP - BAR) // 2
        out.append(text(LEFT - 10, y + 15, label, anchor="end"))
        out.append(f'<path d="{bar(y, value)}" fill="{BLUE}" '
                   f'data-setting="{engine} {setting}" data-value="{value:.2f}"/>')
        number = text(LEFT + value * SCALE + 8, y + 15, f"{value:.2f}", weight=600)
        # a halo in the background colour keeps the dashed line from crossing the digits
        out.append(number.replace("<text ", f'<text stroke="{PAPER}" stroke-width="6" '
                                  'paint-order="stroke" '))
    out += [
        text(exact, end + 18, "1.0 exact", 12, INK, "middle", 600),
        text(24, end + 44, "Exact answer: rigid block, uniform pressure, one friction "
             "coefficient. Simulation only.", 12, MUTED),
        text(24, end + 62, f"{versions}. CPU, 1 ms steps.", 12, MUTED),
        "</svg>",
    ]
    return "\n".join(out) + "\n"


def main():
    case = CASES["twist-square"]
    values = []
    for engine, setting, label in ROWS:
        simulate = partial(engines.load(engine).simulate, setting=setting)
        values.append(measure(case, simulate))
        print(f"{label}: {values[-1]:.2f}", flush=True)
    names = (("MuJoCo", "mujoco"), ("MuJoCo Warp", "mujoco-warp"), ("Newton", "newton"),
             ("Drake", "drake"))
    versions = ", ".join(f"{name} {version(package)}" for name, package in names)
    path = Path(__file__).resolve().parents[1] / "docs" / "twist.svg"
    path.write_text(render(values, versions))


if __name__ == "__main__":
    main()
