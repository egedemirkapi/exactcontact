"""Which numbers depend on choices we made? Time step and hydroelastic modulus."""
from functools import partial

from exactcontact import CASES, measure
from exactcontact.engines import drake, mujoco

RUNS = {
    "mujoco default 1 ms": partial(mujoco.simulate, setting="default"),
    "mujoco default 0.25 ms": partial(mujoco.simulate, setting="default", step=0.00025),
    "mujoco elliptic 0.25 ms": partial(mujoco.simulate, setting="elliptic", step=0.00025),
    **{f"drake fine {label}": partial(drake.simulate, setting="hydroelastic-fine", **kw)
       for label, kw in [("1e6 Pa", {"modulus": 1e6}), ("1e7 Pa", {}),
                         ("1e8 Pa", {"modulus": 1e8}), ("0.25 ms", {"step": 0.00025})]},
    "drake point sap": partial(drake.simulate, setting="point", approximation="kSap"),
}

if __name__ == "__main__":
    print("| case | " + " | ".join(RUNS) + " |")
    print("|---" * (len(RUNS) + 1) + "|")
    for case in CASES.values():
        row = []
        for simulate in RUNS.values():
            try:
                value = measure(case, simulate) / case.exact
                row.append(">3" if value == float("inf") else f"{value:.2f}")
            except RuntimeError:
                row.append("failed")
        print(f"| {case.name} | " + " | ".join(row) + " |", flush=True)
