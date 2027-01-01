"""python -m exactcontact [case ...]: print measured / exact for every engine."""
import sys
from importlib.metadata import version

from . import engines
from .cases import CASES
from .measure import HIGH, measure


def cell(case, value):
    if value == float("inf"):
        return f">{HIGH:g}"
    if not case.exact:  # no ratio to an exact zero: the value itself
        return f"{value:.2f}"
    return f"{value / case.exact:.2f}"


def main(names):
    cases = [CASES[n] for n in names] if names else list(CASES.values())
    runners = list(engines.available())
    if not runners:
        sys.exit("no engine installed: pip install mujoco and/or drake")
    found = []
    for package in ("mujoco", "mujoco-warp", "drake", "newton"):
        try:
            found.append(f"{package} {version(package)}")
        except ImportError:
            pass
    print("Measured / exact, 1.00 is exact; grip-creep is in mm/s, 0.00 is exact. "
          + ", ".join(found) + ".\n")
    print("| case | " + " | ".join(label for label, _ in runners) + " |")
    print("|---" * (len(runners) + 1) + "|")
    for case in cases:
        row = []
        for _, simulate in runners:
            try:
                row.append(cell(case, measure(case, simulate)))
            except RuntimeError as error:
                print(f"{case.name}: {error}", file=sys.stderr)
                row.append("failed")
        print(f"| {case.name} | " + " | ".join(row) + " |", flush=True)


if __name__ == "__main__":
    main(sys.argv[1:])
