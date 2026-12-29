"""The sequencing service: knows the build order, books scanned labels, watches the parts and scores the job.

It only reads part poses, puts parts back, and sets the order screen. scripts/inline_source.py joins this file and layout.py into the one file an inline module needs."""
import asyncio
import time
from collections import Counter
from typing import ClassVar, Mapping, Sequence, Tuple

import numpy as np
from typing_extensions import Self
from viam.components.generic import Generic as GenericComponent
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.generic import Generic
from viam.utils import ValueTypes, struct_to_dict

import layout as L

HOT, SAME_MM, SAME_DEG, REST_S, ALL_RATE, HOT_RATE, SCORE_RATE = 2, 1., .5, 1., 6., 2., 12.   # parts watched closely; what counts as not moving; reads a second (the world answers about 15)
OUT_OF_SLOT, EDGE, LIFTED, FLOOR_Z, UPRIGHT = .015, .006, .02, .10, np.cos(np.radians(15))  # metres past the front; tolerance at the walls; off the slot floor; on the floor below this; lean allowed
CALL_S = 10.                                                           # longest wait for one answer of the world


def where(part, p, R):
    """Which place a resting part is in: (kind, details). Works from its outline points, in the frame of each place."""
    q = L.outline(part["hand"], p, R); low, mid = q[:, 2].min(), (q.min(0) + q.max(0)) / 2
    for hand, f in L.DOLLIES.items():
        w = (q - [f["x"], f["y"], 0]) @ L.rz(f["yaw"]); m = (w.min(0) + w.max(0)) / 2
        for i in range(L.N_SLOTS):
            a = w - L.dolly_slot(i)
            if abs(m[1] - L.dolly_slot(i)[1]) < L.SLOT_PITCH / 2 and -.05 < m[0] < L.SLOT_D and a[:, 2].min() > -.03 and a[:, 2].max() < L.SLOT_H + .03:
                inside = np.abs(a[:, 1]).max() < L.SLOT_W / 2 + EDGE and a[:, 0].min() > -OUT_OF_SLOT and a[:, 0].max() < L.SLOT_D + EDGE and -EDGE < a[:, 2].min() < LIFTED
                return "dolly", dict(hand=hand, slot=i, inside=bool(inside), upright=bool(R[2, 0] > UPRIGHT))
    for k, f in L.RACKS.items():
        w = (q - [f["x"], f["y"], 0]) @ L.rz(f["yaw"])
        if w[:, 0].min() > -.05 and w[:, 0].max() < L.RACK_D + EDGE and np.abs(w[:, 1]).max() < L.RACK_W + 2 * L.WALL:
            row = int(np.floor((w[:, 2].min() - L.RACK_Z0 + .01) / L.RACK_PITCH)); col = int(w[:, 1].mean() > 0); a = w - L.rack_slot(col, row)
            if 0 <= row < f["rows"] and np.abs(a[:, 1]).max() < L.RACK_W / 2 + EDGE and a[:, 2].max() < L.RACK_H + EDGE:
                return "rack", dict(rack=k, col=col, row=row)
    s, t = L.SHELF, (mid - [L.SHELF["x"], L.SHELF["y"], 0]) @ L.rz(L.SHELF["yaw"])
    if 0 < t[0] < s["d"] and abs(t[1]) < s["w"] / 2 and any(-.01 < low - z < .30 for z in s["boards"]):
        return "shelf", {}
    return ("floor" if low < FLOOR_Z else "loose"), {}


class Part:
    """What is known about one trim."""

    def __init__(self, spec):
        self.spec, self.name, self.hand, self.number = spec, spec["name"], spec["hand"], L.part_number(spec["hand"], spec["colour"]); self.home = L.start_pose(spec); self.clear()

    def clear(self):
        self.pose, self.anchor, self.since, self.seen = None, None, 0., 0.; self.scanned = self.dropped = self.left = False; self.place, self.info, self.target = "rack", {}, None

    def see(self, p, R, now):
        """Take in one reading. A part rests when it keeps its pose, within 1 mm and 0.5 degrees, for a second."""
        turn = lambda A, B: np.degrees(np.arccos(np.clip((np.trace(A.T @ B) - 1) / 2, -1, 1))); self.pose, self.seen = (p, R), now
        if self.anchor is None or np.linalg.norm(p - self.anchor[0]) * 1e3 > SAME_MM or turn(self.anchor[1], R) > SAME_DEG:
            self.anchor, self.since = (p, R), now
        kind, info = where(self.spec, p, R); own = kind == "rack" and (info["rack"], info["col"], info["row"]) == (self.spec["rack"], self.spec["col"], self.spec["row"])
        if not own:
            self.left = True
        self.info = info; self.place = kind if own or now - self.since >= REST_S else "moving"
        if self.place == "floor":
            self.dropped = True
        if self.place in ("floor", "shelf", "rack", "dolly"):          # it is somewhere now: no slot is kept for it
            self.target = None

    def verdict(self, order):
        """Outcome and, for a wrong one, the reasons."""
        if not self.left:
            return "racked", []
        if self.place == "moving":
            return "in_transit", []
        if self.place == "dolly":
            i = self.info; want = L.part_number(i["hand"], order[i["slot"]]); bad = [t for t, no in (("wrong part number", self.number != want), ("not scanned", not self.scanned), ("dropped before", self.dropped), ("not upper end up", not i["upright"]), ("not fully in the slot", not i["inside"])) if no]; return ("placed_wrong" if bad else "placed"), bad
        if self.place == "shelf":
            return ("set_aside_ok" if self.dropped or self.spec.get("stray") else "set_aside_wrong"), []
        if self.place == "rack":
            return ("returned_dropped" if self.dropped else "returned"), []
        return ("on_floor" if self.place == "floor" else "loose"), []


class Sequencing(Generic, EasyResource):
    """Commands: order | scan {"code"} | status | score | new_order {"seed"} | reset | test_fill {"lines"}"""
    MODEL: ClassVar[Model] = Model(ModelFamily("example", "sequencing"), "sequencing")

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        a = struct_to_dict(config.attributes); return [str(a.get("world", "sim-world"))], []

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        self = super().new(config, dependencies); a = struct_to_dict(config.attributes); self.setup(dependencies[GenericComponent.get_resource_name(str(a.get("world", "sim-world")))], int(a.get("stray_seed", 1)), int(a.get("order_seed", 1))); self.task = asyncio.ensure_future(self.watch()); return self

    def setup(self, world, stray_seed, seed):
        self.world, self.seed, self.order = world, seed, L.order(seed); self.parts = [Part(s) for s in L.stock(stray_seed)]; self.by_name = {p.name: p for p in self.parts}; self.by_code = {p.spec["code"]: p for p in self.parts}
        self.lock, self.task, self.last_scan, self.error, self.screen_set, self.turn, self.now = asyncio.Lock(), None, None, None, False, 0, time.monotonic

    async def close(self):
        if self.task:
            self.task.cancel()

    # --- talking to the world
    async def ask(self, command):
        """One command, with a time limit and a second try."""
        try:
            return await asyncio.wait_for(self.world.do_command(command), CALL_S)
        except Exception:  # noqa: BLE001
            await asyncio.sleep(.2); return await asyncio.wait_for(self.world.do_command(command), CALL_S)

    async def move(self, name, p, R):
        await self.ask({"command": "set_prop_pose", "prop": name, "position": [round(float(v), 5) for v in p], "orientation_wxyz": [round(float(v), 7) for v in L.quat(R)]})

    async def read(self, part):
        r = (await self.ask({"command": "get_prop_pose", "prop": part.name}))["pose"]; part.see(np.array(r["position"], float), L.rot(r["orientation_wxyz"]), self.now())

    async def draw_screen(self):
        for row, want in enumerate(self.order):
            for c in L.COLOURS:
                await self.move(f"tile_{row + 1}_{c.lower()}", *L.tile_pose(row, c, c == want))
        self.screen_set = True

    async def round(self, rate):
        for p in self.parts:
            t = self.now(); await self.read(p); await asyncio.sleep(max(0., 1 / rate - (self.now() - t)))

    def hot(self):
        """Parts to watch closely: out of their slot, or scanned, and not yet at rest."""
        return [p for p in self.parts if (p.left or p.scanned) and p.place == "moving"]

    async def step(self):
        """One reading: a moving part if one is due, otherwise the next part in turn."""
        hot, now = self.hot(), self.now(); due = min(hot, key=lambda p: p.seen, default=None)
        if due and now - due.seen >= max(1 / HOT_RATE, len(hot) / (HOT * HOT_RATE)):
            await self.read(due)
        else:
            self.turn = (self.turn + 1) % len(self.parts); await self.read(self.parts[self.turn])

    async def watch(self):
        while True:
            try:
                async with self.lock:
                    if not self.screen_set:
                        await self.draw_screen()
                    await self.step()
                self.error = None; await asyncio.sleep(1 / ALL_RATE)
            except asyncio.CancelledError:
                raise
            except Exception as x:  # noqa: BLE001   the world may still be starting; keep trying
                self.error = f"{type(x).__name__}: {x}"[:200]; await asyncio.sleep(2)

    # --- the job
    def occupied(self):
        """How many parts rest in each dolly slot, right or wrong."""
        return Counter((p.info["hand"], p.info["slot"]) for p in self.parts if p.place == "dolly")

    def verdicts(self):
        """Part, outcome and reasons for all parts. A slot is for one part: two in one slot are both wrong."""
        n, out = self.occupied(), []
        for p in self.parts:
            k, bad = p.verdict(self.order)
            if p.place == "dolly" and n[p.info["hand"], p.info["slot"]] > 1:
                k, bad = "placed_wrong", [*bad, "more than one part in the slot"]
            out.append((p, k, bad))
        return out

    def filled(self):
        """Dolly slots that hold the right part."""
        return {(p.info["hand"], p.info["slot"]) for p, k, _ in self.verdicts() if k == "placed"}

    def report(self):
        v = self.verdicts(); n = Counter(k for _, k, _ in v); filled = self.filled(); block = [dict(part=p.name, number=p.number, outcome=k, **({"reasons": bad} if bad else {})) for p, k, bad in v if k in ("placed_wrong", "returned_dropped", "on_floor", "loose", "in_transit")]
        return dict(done=len(filled) == 2 * L.N_CARS and not block, lines_done=len(filled), lines_total=2 * L.N_CARS, counts={k: n[k] for k in ("racked", "placed", "placed_wrong", "set_aside_ok", "set_aside_wrong", "returned", "returned_dropped", "on_floor", "loose", "in_transit")}, blocking=block)

    def build_list(self):
        f = self.filled(); return [dict(slot=i + 1, colour=L.COLOURS[c], LH=L.part_number("L", c), RH=L.part_number("R", c), LH_done=("L", i) in f, RH_done=("R", i) in f) for i, c in enumerate(self.order)]

    async def scan(self, code):
        part = self.by_code.get(code)
        if part is None:
            return dict(ok=False, reason="no part has this code")
        await self.read(part)
        if part.place == "rack":
            return dict(ok=False, reason="this part is in a rack slot")
        for p in self.parts:                                           # is a slot still kept for a part that was put away?
            if p.target and p is not part:
                await self.read(p)
        part.scanned = True; self.last_scan = code; out = dict(ok=True, code=code, part_number=part.number, colour=L.COLOURS[part.spec["colour"]], hand=part.hand + "H")
        if part.dropped:
            part.target = None; return dict(**out, needed=False, reason="dropped before", put="exception shelf")
        here = (part.info["hand"], part.info["slot"]) if part.place == "dolly" else part.target; others = self.occupied(); others[here] -= part.place == "dolly"
        taken = {x for x in self.filled() if x != here} | {p.target for p in self.parts if p.target and p is not part}; free = [(part.hand, i) for i, c in enumerate(self.order) if c == part.spec["colour"] and (part.hand, i) not in taken]
        part.target = here if here in free else min(free, key=lambda x: others[x] > 0, default=None)      # its own slot, else an empty one, else one with a wrong part in it
        if part.target is None:
            return dict(**out, needed=False, reason="the order has enough of this part number", put="exception shelf" if part.spec.get("stray") else "a rack slot")
        return dict(**out, needed=True, dolly=part.hand + "H", slot=part.target[1] + 1)

    async def put_back(self):
        """All parts back where they started, all bookings cleared, order screen set again."""
        await self.ask({"command": "park_props", "props": [p.name for p in self.parts]}); [p.clear() for p in self.parts]; self.last_scan = None; await self.draw_screen()

    async def do_command(self, command, *, timeout=None, **kwargs) -> Mapping[str, ValueTypes]:
        c = dict(command); what = c.get("command")
        if what == "order":
            return dict(seed=self.seed, cars=self.build_list())
        if what == "status":
            r = self.report(); r.pop("done"); return dict(**r, last_scan=self.last_scan, error=self.error, note="from the last readings; score reads every part again")
        async with self.lock:
            if what == "scan":
                return await self.scan(str(c.get("code", "")).strip())
            if what == "score":
                t = self.now(); await self.round(SCORE_RATE); await asyncio.sleep(max(0., REST_S + .1 - (self.now() - t))); await self.round(SCORE_RATE); return self.report()
            if what in ("reset", "new_order"):
                if what == "new_order":
                    self.seed = int(c.get("seed", self.seed + 1)); self.order = L.order(self.seed)
                await self.put_back(); return dict(ok=True, seed=self.seed, cars=self.build_list())
            if what == "test_fill":
                taken = set(self.occupied()) | {p.target for p in self.parts if p.target}; free = [(h, i) for h in L.HANDS for i in range(L.N_CARS) if (h, i) not in taken][:int(c.get("lines", 2 * L.N_CARS))]; done = []
                for h, i in free:
                    p = next((p for p in self.parts if not p.left and p.hand == h and p.spec["colour"] == self.order[i] and not p.spec.get("stray")), None)
                    if p:
                        a, R = L.to_world(L.DOLLIES[h], *L.rest_in_dolly(h, i)); await self.move(p.name, a + [0, 0, .001], R); p.scanned = p.left = True; p.anchor = None; p.place = "moving"; p.target = (h, i); done.append(p.name)
                return dict(ok=True, moved=done)
        return dict(ok=False, reason="unknown command", commands=["order", "scan", "status", "score", "new_order", "reset", "test_fill"])
