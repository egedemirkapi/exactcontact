"""The picture at the top of the README must show the same numbers as the table."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_figure_matches_table():
    lines = (ROOT / "README.md").read_text().splitlines()
    rows = [[c.strip(" *") for c in line.strip("|").split("|")]
            for line in lines if line.startswith(("| case |", "| twist-square |"))]
    table = dict(zip(rows[0][1:], rows[1][1:]))

    svg = (ROOT / "docs" / "twist.svg").read_text()
    bars = dict(re.findall(r'data-setting="([^"]+)" data-value="([^"]+)"', svg))

    assert set(table) - set(bars) == {"drake point"}  # left out on purpose
    assert bars == {name: table[name] for name in bars}
