#!/usr/bin/env python3
"""Print the machine config. Without arguments it holds placeholders, as in machine.json.
usage: build_config.py [--scene ORG_ID/PACKAGE] [--version V] [--service MODULE_ID:MODEL] [--stray-seed N] [--order-seed N]
The stray seed has to be the one the scene was built with."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import layout as L  # noqa: E402

VIEWS = {"view-cell": ((9.2, -5.9, 4.3), (-1.2, .8, .4), 78), "view-aisle": ((-4.9, -.2, 2.2), (4., 0, .8), 74), "view-dollies": ((3.3, .3, 1.75), (6., .55, 1.2), 80), "view-rack": ((1.55, -.35, 1.95), (3.2, 1.6, 1.05), 62), "view-shelf": ((-3.7, .7, 1.7), (-5.9, 0, .85), 62)}


def config(scene="YOUR_ORG_ID/auto-parts-sequencing-scene", version="YOUR_VERSION", service="YOUR_NAMESPACE:YOUR_MODULE:sequencing", stray_seed=1, order_seed=1, hz=120):
    name = scene.split("/")[1]; pk = "${packages.archive.%s}" % name; order = L.order(order_seed); mod = ":".join(service.split(":")[:2])
    pose = lambda p, R: {"position": [round(float(v), 5) for v in p], "orientation_wxyz": [round(float(v), 7) for v in L.quat(R)]}; prop = lambda n, f, p, R: {"name": n, "type": "usd", "usd_path": f"{pk}/{f}", **pose(p, R), "world_state": False}
    props = [prop(p["name"], p["name"] + ".usdc", *L.start_pose(p)) for p in L.stock(stray_seed)] + [prop(f"tile_{i + 1}_{c.lower()}", f"tile_{c}.usdc", *L.tile_pose(i, c, c == want)) for i, want in enumerate(order) for c in L.COLOURS]
    cams = [{"name": n, "api": "rdk:component:camera", "model": "viam-labs:isaac-sim:camera", "frame": {"parent": "world", "translation": {k: round(v * 1e3, 1) for k, v in zip("xyz", at)}}, "attributes": {"world": "sim-world", "target": list(to), "fov_deg": fov, "width": 1280, "height": 720}} for n, (at, to, fov) in VIEWS.items()]
    world = {"headless": True, "livestream": False, "world_state_store": "", "camera_idle_sec": .5, "real_time": True, "physics_dt": 1 / hz, "rendering_dt": 1 / 15, "usd_stage": f"{pk}/stage.usdc", "props": props}
    return {"modules": [{"type": "registry", "name": "isaac-sim", "module_id": "viam-labs:isaac-sim", "version": "0.0.8", "first_run_timeout": "2h0m0s"}, {"type": "registry", "name": mod.split(":")[1], "module_id": mod, "version": "latest"}],
            "packages": [{"name": name, "package": scene, "type": "archive", "version": version}], "components": [{"name": "sim-world", "api": "rdk:component:generic", "model": "viam-labs:isaac-sim:world", "attributes": world}, *cams],
            "services": [{"name": "sequencing", "api": "rdk:service:generic", "model": service, "attributes": {"world": "sim-world", "stray_seed": stray_seed, "order_seed": order_seed}}]}


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--scene", default="YOUR_ORG_ID/auto-parts-sequencing-scene"); ap.add_argument("--version", default="YOUR_VERSION"); ap.add_argument("--service", default="YOUR_NAMESPACE:YOUR_MODULE:sequencing"); ap.add_argument("--stray-seed", type=int, default=1); ap.add_argument("--order-seed", type=int, default=1); ap.add_argument("--hz", type=int, default=120); ap.add_argument("--compact", action="store_true")
    a = ap.parse_args(); c = config(a.scene, a.version, a.service, a.stray_seed, a.order_seed, a.hz); print(json.dumps(c, separators=(",", ":")) if a.compact else json.dumps(c, indent=1))
