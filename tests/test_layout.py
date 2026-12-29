import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
import layout as L  # noqa: E402


def solid(hand, p, R):
    """Points along every edge and diagonal of every piece."""
    w = L.outline(hand, p, R).reshape(-1, 8, 3); return np.concatenate([w[:, i] + (w[:, j] - w[:, i]) * t for i in range(8) for j in range(i, 8) for t in np.linspace(0, 1, 5)])


@pytest.mark.parametrize("hand", L.HANDS)
@pytest.mark.parametrize("turned", [False, True])
def test_rest_in_rack(hand, turned):
    """Inside the slot, on the shelf, not in it."""
    p, R = L.rest_in_rack(hand, 1, 3, turned); q = solid(hand, p, R) - L.rack_slot(1, 3); assert np.linalg.det(R) == pytest.approx(1)
    assert q[:, 0].min() > 0 and q[:, 0].max() < L.RACK_D and np.abs(q[:, 1]).max() < L.RACK_W / 2 and abs(q[:, 2].min()) < 1e-4 and q[:, 2].max() < L.RACK_H


@pytest.mark.parametrize("hand", L.HANDS)
def test_rest_in_dolly(hand):
    p, R = L.rest_in_dolly(hand, 2); q = solid(hand, p, R) - L.dolly_slot(2); assert np.linalg.det(R) == pytest.approx(1)
    assert q[:, 0].min() == pytest.approx(.06) and q[:, 0].max() < L.SLOT_D and np.abs(q[:, 1]).max() == pytest.approx(L.THICK / 2, abs=1e-3) and q[:, 2].min() == pytest.approx(0, abs=1e-9)


def test_hands_mirror():
    assert np.allclose(L.POINTS["L"] * [1, 1, -1], L.POINTS["R"])


@pytest.mark.parametrize("hand", L.HANDS)
def test_label_faces_out(hand):
    o, up, right, n = L.label(hand); assert np.allclose([up @ right, up @ n, right @ n], 0, atol=1e-9) and np.dot(np.cross(right, up), n) == pytest.approx(1)
    assert n[2] * L.side(hand)[2] < -.9 and up[0] > .9


def test_stock():
    for seed in range(200):
        P = L.stock(seed); assert len({p["code"] for p in P}) == 48 == len({(p["rack"], p["col"], p["row"]) for p in P}); assert set(Counter((p["hand"], p["colour"]) for p in P).values()) == {8}
        wrong = [p for p in P if (p["hand"], p["colour"]) != p["rack"]]; assert len(wrong) == 2 and all(p.get("stray") for p in wrong); assert all(p["row"] < L.RACKS[p["rack"]]["rows"] for p in P)


def test_supply():
    """Parts in their own rack cover any order and two drops of any one part number."""
    right = min(min(Counter(p["rack"] for p in L.stock(s) if (p["hand"], p["colour"]) == p["rack"]).values()) for s in range(1000))
    worst = max(max(Counter(L.order(s)).values()) for s in range(1000)); assert worst == L.MAX_SAME and right >= worst + L.SPARE


def test_orders_repeat_and_vary():
    assert L.order(4) == L.order(4) and len({tuple(L.order(s)) for s in range(50)}) > 40


def test_machine_json_is_generated():
    root = Path(__file__).resolve().parents[1]; out = subprocess.run([sys.executable, root / "scripts/build_config.py"], capture_output=True, text=True, check=True).stdout; assert out == (root / "machine.json").read_text()


def test_the_config_names_no_organization():
    text = (Path(__file__).resolve().parents[1] / "machine.json").read_text(); assert "YOUR_ORG_ID" in text and not re.search(r"[0-9a-f]{8}-[0-9a-f]{4}-", text)
