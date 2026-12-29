import asyncio
import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "module"), str(ROOT / "scripts")]
import layout as L  # noqa: E402
import inline_source  # noqa: E402
import sequencing as S  # noqa: E402


class World:
    """Stands in for the sim: holds poses, answers the three commands the service uses."""

    def __init__(self):
        self.home = {p["name"]: L.start_pose(p) for p in L.stock(1)}; self.at = dict(self.home); self.tiles = {}; self.calls = []

    async def do_command(self, c, **_):
        self.calls.append(c["command"])
        if c["command"] == "get_prop_pose":
            p, R = self.at[c["prop"]]; return {"pose": {"position": list(p), "orientation_wxyz": list(L.quat(R))}}
        if c["command"] == "set_prop_pose":
            (self.tiles if c["prop"].startswith("tile_") else self.at)[c["prop"]] = (np.array(c["position"]), L.rot(c["orientation_wxyz"])); return {}
        if c["command"] == "park_props":
            self.at.update({n: self.home[n] for n in c["props"]}); return {"poses": {}}
        raise AssertionError(c)


@pytest.fixture(params=["file", "bundle"])
def job(request, monkeypatch, tmp_path):
    """The service on a made-up world and clock, once as it is in the repo and once as the joined file."""
    if request.param == "file":
        cls = S.Sequencing
    else:
        f = tmp_path / "joined.py"; f.write_text(inline_source.bundle('class Joined(Generic, EasyResource):\n    MODEL: ClassVar[Model] = Model(ModelFamily("a", "b"), "c%s")\n' % tmp_path.name.replace("_", "-"))); spec = importlib.util.spec_from_file_location("joined", f); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); cls = m.Joined
    clock = [0.]; j = cls.__new__(cls); j.setup(World(), 1, 3); j.now = lambda: clock[0]

    async def nap(s):
        clock[0] += s
    monkeypatch.setattr(asyncio, "sleep", nap); j.clock = clock; return j


def do(j, what, **kw):
    return asyncio.run(j.do_command({"command": what, **kw}))


def put(j, part, p, R):
    j.world.at[part.name] = (np.array(p, float), R)


def pick(j, hand=None, colour=None, stray=False):
    return next(p for p in j.parts if bool(p.spec.get("stray")) == stray and not p.left and (hand is None or p.hand == hand) and (colour is None or p.spec["colour"] == colour))


def slot_pose(hand, i, part_hand=None, **kw):
    return L.to_world(L.DOLLIES[hand], *L.rest_in_dolly(part_hand or hand, i, **kw))


FLAT = L.rot(L.REST_FLAT[1])
HELD = ([0, 0, 1.2], FLAT)


def shelf_pose(part):
    s = L.SHELF; Z = L.rz(s["yaw"]); R = Z @ (FLAT if part.hand == "L" else L.mirror([0, 0, 0], FLAT)[1]); q = L.outline(part.hand, [0, 0, 0], R); return np.array([s["x"] - .3 - q[:, 0].mean(), s["y"] - q[:, 1].mean(), s["boards"][1] - q[:, 2].min()]), R


def scan_held(j, part):
    put(j, part, *HELD); return do(j, "scan", code=part.spec["code"])


def outcome(j, part):
    do(j, "score"); return part.verdict(j.order)


def test_start(job):
    r = do(job, "score"); assert r["counts"]["racked"] == 48 and not r["done"] and not r["blocking"] and r["lines_done"] == 0


def test_fill_is_done(job):
    assert len(do(job, "test_fill")["moved"]) == 14; r = do(job, "score"); assert r["done"] and r["counts"]["placed"] == 14 and all(c["LH_done"] and c["RH_done"] for c in do(job, "order")["cars"])


def test_scan(job):
    assert not do(job, "scan", code="CPL-L-CHR-0000")["ok"]; c = job.order[0]; a = pick(job, "L", c); assert not do(job, "scan", code=a.spec["code"])["ok"]
    r = scan_held(job, a); assert r["ok"] and r["needed"] and (r["dolly"], r["slot"]) == ("LH", 1) and r["part_number"] == a.number; assert do(job, "scan", code=a.spec["code"])["slot"] == 1
    a.left = True; b = pick(job, "L", c); assert scan_held(job, b)["slot"] == [i + 1 for i, x in enumerate(job.order) if x == c][1]


def test_scan_then_place(job):
    a = pick(job, "R", job.order[2]); r = scan_held(job, a); put(job, a, *slot_pose("R", r["slot"] - 1)); assert outcome(job, a) == ("placed", [])


def test_enough(job):
    do(job, "test_fill"); do(job, "score"); a = pick(job, "L"); r = scan_held(job, a); assert r["ok"] and not r["needed"]


def test_wrong_in_dolly(job):
    i = 0; good = lambda: pick(job, "L", job.order[i]); a = good(); put(job, a, *slot_pose("L", i)); assert outcome(job, a) == ("placed_wrong", ["not scanned"]); a.scanned = True; assert outcome(job, a)[0] == "placed"
    p, R = slot_pose("L", i); put(job, a, p - [.09, 0, 0], R); assert outcome(job, a) == ("placed_wrong", ["not fully in the slot"])
    U = np.array([[0, -1, 0], [0, 0, 1], [-1, 0, 0]], float); q = L.outline("L", [0, 0, 0], U); f = L.DOLLIES["L"]; put(job, a, np.array([f["x"] + .05, f["y"], 0]) + L.dolly_slot(i) - [q[:, 0].min(), (q[:, 1].min() + q[:, 1].max()) / 2, q[:, 2].min()], U); assert outcome(job, a) == ("placed_wrong", ["not upper end up"])
    a.dropped = True; put(job, a, *slot_pose("L", i)); assert outcome(job, a) == ("placed_wrong", ["dropped before"])
    b = next(p for p in job.parts if p.hand == "L" and p.spec["colour"] != job.order[1]); b.scanned = True; put(job, b, *slot_pose("L", 1)); assert outcome(job, b) == ("placed_wrong", ["wrong part number"])


def test_dropped(job):
    a = pick(job); put(job, a, [0, 0, .03], FLAT); assert outcome(job, a)[0] == "on_floor" and a.dropped; r = scan_held(job, a); assert not r["needed"] and r["put"] == "exception shelf"
    s = L.SHELF; Z = L.rz(s["yaw"]); on = (np.array([s["x"], s["y"], s["boards"][1]]) + Z @ [.08, .42, -.02998], Z @ (FLAT if a.hand == "L" else L.mirror([0, 0, 0], FLAT)[1])); q = L.outline(a.hand, *on); on = (on[0] - [q[:, 0].mean() - s["x"] + .3, q[:, 1].mean(), q[:, 2].min() - s["boards"][1]], on[1]); put(job, a, *on); assert outcome(job, a)[0] == "set_aside_ok"
    put(job, a, *a.home); assert outcome(job, a)[0] == "returned_dropped" and do(job, "score")["blocking"]


def test_returned_and_loose(job):
    a = pick(job); put(job, a, *HELD); assert outcome(job, a)[0] == "loose"; put(job, a, *a.home); assert outcome(job, a)[0] == "returned" and not do(job, "score")["blocking"]


def test_stray_used(job):
    for seed in range(50):
        do(job, "new_order", seed=seed); s = next(p for p in job.parts if p.spec.get("stray"))
        if s.spec["colour"] in job.order:
            break
    r = scan_held(job, s); assert r["needed"]; put(job, s, *slot_pose(s.hand, r["slot"] - 1)); do(job, "score"); do(job, "test_fill"); assert do(job, "score")["done"] and s.verdict(job.order)[0] == "placed"


def test_set_aside(job):
    do(job, "test_fill"); do(job, "score"); s, a = next(p for p in job.parts if p.spec.get("stray")), pick(job); put(job, s, *shelf_pose(s)); r = do(job, "score"); assert r["done"] and r["counts"]["set_aside_ok"] == 1
    put(job, a, *shelf_pose(a)); assert outcome(job, a)[0] == "set_aside_wrong"


def test_one_part_a_slot(job):
    do(job, "test_fill"); assert not do(job, "test_fill")["moved"]; r = do(job, "score"); assert r["done"] and r["counts"]["placed"] == 14
    a = pick(job, "L", job.order[0]); assert not scan_held(job, a)["needed"]; p, R = slot_pose("L", 0); f = next(q for q in job.parts if q.info.get("slot") == 0 and q.info["hand"] == "L"); put(job, f, p - [0, .009, 0], R); put(job, a, p + [0, .009, 0], R); r = do(job, "score")
    assert not r["done"] and r["counts"]["placed"] == 13 and [b["reasons"] for b in r["blocking"]] == [["more than one part in the slot"]] * 2


def test_lifted_is_not_placed(job):
    do(job, "test_fill"); do(job, "score"); a = next(p for p in job.parts if p.place == "dolly"); p, R = a.pose; put(job, a, p + [0, 0, .2], R); assert outcome(job, a) == ("placed_wrong", ["not fully in the slot"])


def test_no_slot_kept_for_a_part_put_back(job):
    c = max(set(job.order), key=job.order.count); a, b = [p for p in job.parts if p.hand == "L" and p.spec["colour"] == c and not p.spec.get("stray")][:2]
    first = scan_held(job, a)["slot"]; put(job, a, *a.home); assert not do(job, "scan", code=a.spec["code"])["ok"]; assert scan_held(job, b)["slot"] == first
    put(job, b, *slot_pose("L", first - 1)); do(job, "score"); assert do(job, "scan", code=b.spec["code"])["slot"] == first


def test_scan_prefers_an_empty_slot(job):
    c = max(set(job.order), key=job.order.count); slots = [i for i, x in enumerate(job.order) if x == c]; w = next(p for p in job.parts if p.hand == "L" and p.spec["colour"] != c); put(job, w, *slot_pose("L", slots[0])); do(job, "score")
    assert scan_held(job, pick(job, "L", c))["slot"] == slots[1] + 1


def test_one_bad_answer(job):
    ask, n = job.world.do_command, [0]

    async def flaky(c, **k):
        n[0] += 1
        if n[0] == 5:
            raise RuntimeError("no answer")
        return await ask(c, **k)
    job.world.do_command = flaky; assert do(job, "score")["counts"]["racked"] == 48


def test_moving_is_not_done(job):
    do(job, "test_fill"); do(job, "score"); a = pick(job); read, n = job.world.do_command, [0]

    async def shake(c, **k):
        if c.get("prop") == a.name:
            n[0] += 1; job.world.at[a.name] = (np.array([0, 0, 1 + .01 * n[0]]), FLAT)
        return await read(c, **k)
    job.world.do_command = shake; r = do(job, "score"); assert not r["done"] and r["counts"]["in_transit"] == 1


def test_new_order_and_reset(job):
    do(job, "test_fill"); do(job, "score"); r = do(job, "new_order", seed=8); assert r["seed"] == 8 and job.order == L.order(8) and do(job, "score")["counts"]["racked"] == 48
    face = L.to_world(L.SCREEN, [0, 0, 0], np.eye(3))[0]; ahead = L.rz(L.SCREEN["yaw"])[:, 0]; shown = {n for n, (p, _) in job.world.tiles.items() if (p - face) @ ahead < 0}; assert shown == {f"tile_{i + 1}_{c.lower()}" for i, c in enumerate(job.order)} and len(job.world.tiles) == 21
    do(job, "test_fill", lines=3); assert do(job, "score")["lines_done"] == 3; do(job, "reset"); assert job.order == L.order(8) and do(job, "score")["counts"]["racked"] == 48


def test_read_rate(job):
    """The set number of readings a second, also with many parts out; every part is seen again within 40 s."""
    for a in job.parts[:6]:
        put(job, a, *HELD)
    job.world.calls.clear(); t = job.clock[0]

    async def run():
        while job.clock[0] - t < 40:
            await job.step(); await asyncio.sleep(1 / S.ALL_RATE)
    asyncio.run(run()); assert job.world.calls.count("get_prop_pose") <= 40 * S.ALL_RATE + 1 and min(p.seen for p in job.parts) > t and all(p.place == "loose" for p in job.parts[:6])
