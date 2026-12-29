"""Builds the scene into dist/scene: stage.usdc (room, racks, dollies, shelf, screen, lights), 48 trims, 21 order tiles, textures.
usage: build_assets.py [--stray-seed N] [--out DIR]"""
import argparse
import shutil
import sys
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

sys.path.insert(0, str(Path(__file__).resolve().parent))
import textures  # noqa: E402
import usd as D  # noqa: E402
from usd import L, Shape  # noqa: E402

NU, NT, WALL_T = 86, 45, .0025                     # drawn grid of a trim, and its wall thickness


# --- trim ---------------------------------------------------------------------------------------------------------
def facets(u, t):
    """Height of the hollow side of the collision pieces at length u and fraction t across."""
    s = min(int(np.searchsorted(L.U, u, "right")) - 1, len(L.U) - 2); n = L.ACROSS[s]; j = min(int(t * n), n - 1); a = (u - L.U[s]) / (L.U[s + 1] - L.U[s]); b = t * n - j
    h = lambda k, m: L.mid(k, m / n)[2]; return (1 - a) * ((1 - b) * h(s, j) + b * h(s, j + 1)) + a * ((1 - b) * h(s + 1, j) + b * h(s + 1, j + 1))


def smooth(a, sigma, axis):
    k = np.exp(-.5 * (np.arange(-3 * sigma, 3 * sigma + 1) / sigma) ** 2); k /= k.sum(); pad = [(0, 0)] * a.ndim; pad[axis] = (3 * sigma,) * 2
    return np.apply_along_axis(lambda v: np.convolve(v, k, "valid"), axis, np.pad(a, pad, "reflect", reflect_type="odd"))


def skin():
    """Grid of the hollow side (left trim): the collision shape with its creases rounded off."""
    u, t = np.linspace(0, L.LENGTH, NU), np.linspace(0, 1, NT); z = smooth(smooth(np.array([[facets(a, b) for b in t] for a in u]), 2, 0), 2, 1); v0, v1 = (smooth(np.interp(u, L.U, v), 2, 0) for v in (L.V0, L.V1))
    v0, v1 = np.maximum(v0, np.interp(u, L.U, L.V0)), np.minimum(v1, np.interp(u, L.U, L.V1)); return np.dstack([np.repeat(u[:, None], NT, 1), v0[:, None] + t * (v1 - v0)[:, None], z])


def trim_shape(colour):
    """The left trim: skin with a turned-in edge, ribs, clips, belt slot, label pad."""
    s, look = Shape(), f"trim_{colour}"; P = skin(); up = lambda d: P + [0, 0, d]; top, inner = up(L.SHELL), up(L.SHELL - WALL_T); s.sheet(look, top); s.sheet(look, inner, flip=True)
    rim = [(slice(None), 0, False), (slice(None), -1, True), (0, slice(None), True), (-1, slice(None), False)]
    for i, j, flip in rim:                         # turned-in edge, as deep as the collision shape
        s.sheet(look, np.stack([up(0)[i, j], top[i, j]], 1), flip=not flip)
    e = 2
    s.sheet(look, np.stack([up(0)[:, 0], inner[:, 0] + [0, .0022, 0]], 1)); s.sheet(look, np.stack([up(0)[:, -1], inner[:, -1] - [0, .0022, 0]], 1), flip=True)
    for i in range(8, NU - 4, 8):                  # ribs across, 1.5 mm thick, and three along
        for d, f in ((-.00075, False), (.00075, True)):
            s.sheet(look, np.stack([up(.001)[i, e:-e], inner[i, e:-e]], 1) + [d, 0, 0], flip=f)
        s.sheet(look, np.stack([up(.001)[i, e:-e] - [.00075, 0, 0], up(.001)[i, e:-e] + [.00075, 0, 0]], 1))
    for j in (NT // 4, NT // 2, 3 * NT // 4):
        for d, f in ((-.00075, True), (.00075, False)):
            s.sheet(look, np.stack([up(.001)[4:-4, j], inner[4:-4, j]], 1) + [0, d, 0], flip=f)
        s.sheet(look, np.stack([up(.001)[4:-4, j] - [0, .00075, 0], up(.001)[4:-4, j] + [0, .00075, 0]], 1), flip=True)
    for i, j in ((9, 14), (9, 31), (30, 17), (30, 28), (52, 22), (70, 14)):      # clip towers with metal clips, inside the hollow
        c = P[i, j]; s.box(look, c + [-.011, -.008, -.004], c + [.011, .008, .008]); s.box("clip", c + [-.006, -.0045, -.015], c + [.006, .0045, -.004]); s.box("clip", c + [-.003, -.006, -.011], c + [.003, .006, -.007])
    i, j = 63, NT // 2; c, a = top[i, j], D.unit(top[i + 6, j] - top[i - 6, j]); n = D.unit(np.cross(a, top[i, j + 5] - top[i, j - 5])); R = np.column_stack([a, np.cross(n, a), n])   # belt outlet near the upper end
    s.box(look, (-.042, -.019, -.004), (.042, .019, .0012), R, c); s.box("slot_dark", (-.034, -.0065, 0), (.034, .0065, .0016), R, c)
    s.box("foam", P[20, 10] + [-.03, -.012, .002], P[20, 10] + [.03, .012, .008]); o, x, y, n = L.label("L"); R = np.column_stack([x, y, n]); s.box(look, (-.027, -.027, -.012), (.027, .027, -.0003), R, o); return s


def trim(path, part, shapes):
    st = D.new(path, "/trim"); root = st.GetDefaultPrim(); mat = D.grip(st, "/trim/grip"); UsdPhysics.RigidBodyAPI.Apply(root); UsdPhysics.MassAPI.Apply(root).CreateMassAttr(L.MASS); Usd.ModelAPI(root).SetKind("component")   # measured in its own frame: else a part lying at an angle gets too large a bounding box
    D.physx(root, "PhysxRigidBodyAPI", "physxRigidBody:enableCCD", D.T.Bool, True)
    for k in ("sleepThreshold", "stabilizationThreshold"):                       # 0: a part never sleeps, or it can hang in the air when it is let go
        D.physx(root, "PhysxRigidBodyAPI", f"physxRigidBody:{k}", D.T.Float, 0.)
    for i, p in enumerate(L.hulls(part["hand"])):
        D.hull(st, f"/trim/piece_{i:02d}", p, mat)
    D.draw(st, "/trim", shapes[part["hand"], part["colour"]]); o, up, right, _ = L.label(part["hand"]); e = .023
    D.picture(st, "/trim/label", [o - right * e - up * e, o + right * e - up * e, o + right * e + up * e, o - right * e + up * e], f"codes/{part['code']}.png", "/trim/looks", .75); st.GetRootLayer().Save()


# --- furniture, each in its own frame: front in the plane x = 0, open towards -x ---------------------------------------
def caster(s, x, y, top, lock=False):
    s.rod("rubber", (x, y - .018, .06), (x, y + .018, .06), .06, 20); s.rod("zinc", (x, y - .024, .06), (x, y + .024, .06), .018, 12)
    for d in (-.024, .021):
        s.box("zinc", (x - .02, y + d, .05), (x + .02, y + d + .003, top - .01))
    s.box("zinc", (x - .045, y - .04, top - .012), (x + .045, y + .04, top))
    if lock:
        s.box("red", (x - .10, y - .02, .085), (x - .055, y + .02, .10))


def sign(s, x, y0, y1, z0, z1):
    s.box("sign_back", (x, y0, z0), (x + .006, y1, z1)); x -= .0008; return [(x, y1, z0), (x, y0, z0), (x, y0, z1), (x, y1, z1)]


def hem(s, look, x0, y0, y1, z, depth, sag=0.):
    """A fabric shelf: its surface hangs a little between its sides, the front edge is sewn round a rod."""
    x, y = np.linspace(x0, x0 + depth, 6), np.linspace(y0, y1, 15); b = 1 - (2 * (y - y0) / (y1 - y0) - 1) ** 2; Z = z - .0006 - sag * np.outer(np.linspace(1, .4, 6), b); P = np.dstack([np.repeat(x[:, None], 15, 1), np.repeat(y[None], 6, 0), Z]); s.sheet(look, P); s.sheet(look, P - [0, 0, .004], flip=True)
    a = np.linspace(-np.pi / 2, np.pi * 1.0, 10); r = .0085; s.sheet("webbing", np.array([[(x0 + .001 + r - r * np.sin(q + np.pi / 2) * 1., yy, zz - r + r * np.cos(q + np.pi / 2)) for yy, zz in zip(y, Z[0])] for q in a]))


def rack(hand, colour, f):
    s, solids = Shape(), []; W, e = L.WALL, L.RACK_W + 1.5 * L.WALL; z0, top, back, fab = L.RACK_Z0, L.RACK_Z0 + f["rows"] * L.RACK_PITCH, 1.0, "fabric_grey"
    for r in range(f["rows"] + 1):
        z = z0 + r * L.RACK_PITCH; solids.append(((0, -e, z - W), (L.RACK_D, e, z)))
        for k in (0, 1):
            m = L.rack_slot(k, 0)[1]; hem(s, fab, 0, m - L.RACK_W / 2, m + L.RACK_W / 2, z, L.RACK_D, .004 if r < f["rows"] else 0)
    for c in (-L.RACK_W - W, 0, L.RACK_W + W):
        solids.append(((0, c - W / 2, z0), (L.RACK_D, c + W / 2, top)))
    s.box(fab, (.002, -W / 2, z0), (L.RACK_D, W / 2, top)); s.box("webbing", (-.002, -W / 2 - .001, z0), (.004, W / 2 + .001, top))
    for q in (-1, 1):
        y = sorted((q * (L.RACK_W + W / 2), q * e)); s.box(fab, (.002, y[0], z0), (back, y[1], top))
        for x in (.0, .48, back - .036):
            y = sorted((q * e, q * (e + .036))); s.box("aluminium", (x, y[0], .13), (x + .036, y[1], top + (.24 if x == 0 else .03)))
        for z in np.arange(z0 + .02, top, .31):
            y = sorted((q * (e + .0005), q * (e + .004))); s.box("webbing", (.036, y[0], z), (.48, y[1], z + .025))
    s.box(fab, (L.RACK_D, -e, z0), (L.RACK_D + W, e, top)); s.box(fab, (back - .01, -e, z0), (back, e, top)); s.box(fab, (0, -e, top + .001), (back, e, top + .010))
    for x in (0, .48, back - .036):
        s.box("aluminium", (x, -e, top + .010), (x + .036, e, top + .034)); s.box("aluminium", (x, -e, z0 - .09), (x + .036, e, z0 - .036))
    for y in (-e, e - .036):
        s.box("aluminium", (.036, y, z0 - .09), (back - .036, y + .036, z0 - .036))
    s.box("steel_dark", (0, -e, z0 - .034), (back, e, z0 - .020)); [caster(s, x, y, z0 - .09, x < .5) for x in (.10, back - .10) for y in (-e + .06, e - .06)]
    solids += [((L.RACK_D, -e, z0 - W), (back, e, top)), ((0, -e - .036, top), (back, e + .036, top + .034)), ((0, -e - .036, .0), (back, e + .036, z0 - W))]
    for q in (-1, 1):
        y = sorted((q * e, q * (e + .036))); solids.append(((0, y[0], z0 - W), (back, y[1], top)))
    return s, solids, [("header", sign(s, -.002, -.45, .45, top + .055, top + .215), f"rack_{hand}_{colour}.png")]


def dolly(hand):
    s, solids = Shape(), []; W, z0, z1, fab = L.WALL, L.SLOT_Z, L.SLOT_Z + L.SLOT_H, "fabric_blue"; e = L.N_SLOTS * L.SLOT_PITCH / 2 + W / 2; back = L.SLOT_D + W
    solids += [((0, -e, z0 - .05), (back, e, z0)), ((L.SLOT_D, -e, z0), (back, e, z1)), ((0, -e, z1), (back, e, z1 + W))]; s.box("fabric_grey", (0, -e, z0 - .02), (back, e, z0)); s.box("steel_dark", (0, -e, z0 - .05), (back, e, z0 - .0205)); s.box(fab, (L.SLOT_D, -e, z0), (back, e, z1)); s.box(fab, (0, -e, z1), (back, e, z1 + W))
    for i in range(L.N_SLOTS + 1):
        c = (i - L.N_SLOTS / 2) * L.SLOT_PITCH; solids.append(((0, c - W / 2, z0), (L.SLOT_D, c + W / 2, z1))); s.box(fab, (.008, c - W / 2, z0), (L.SLOT_D, c + W / 2, z1)); s.rod("fabric_pale", (.010, c, z0), (.010, c, z1), .010, 14, False)
    o, x1 = e + .04, .66
    for q in (-1, 1):
        y = sorted((q * e, q * o))
        for x in (0, x1 - .04):
            s.box("steel_dark", (x, y[0], .17), (x + .04, y[1], z1 + (.19 if x == 0 else .02)))
        s.box("steel_dark", (.04, y[0], z1 - .02), (x1 - .04, y[1], z1 + .02)); s.box("steel_dark", (.04, y[0], 1.05), (x1 - .04, y[1], 1.09)); solids.append(((0, y[0], .17), (x1, y[1], z1 + W)))
    for x in (0, x1 - .04):
        s.box("steel_dark", (x, -o, .17), (x + .04, o, .23)); s.box("steel_dark", (x, -e, z0 - .09), (x + .04, e, z0 - .05))
    for y in (-o, o - .04):
        s.box("steel_dark", (.04, y, .17), (x1 - .04, y + .04, .23))
    s.box("steel_dark", (0, -o, .23), (x1, o, .245)); [caster(s, x, y, .17) for x in (.09, x1 - .09) for y in (-o + .06, o - .06)]
    for y in (-.2, .2):                            # floor locks
        s.rod("zinc", (.10, y, .012), (.10, y, .17), .014, 12); s.rod("rubber", (.10, y, 0), (.10, y, .014), .045, 18); s.box("red", (-.05, y - .025, .16), (.09, y + .025, .172))
    s.rod("yellow", (x1 + .03, -.3, .95), (x1 + .03, .3, .95), .016); [s.rod("yellow", (x1 - .01, y, .95), (x1 + .03, y, .95), .012) for y in (-.28, .28)]      # push bar
    solids += [((0, -o, 0), (x1, o, .245)), ((.04, -e, .245), (back, e, z0 - .05))]; w = L.N_SLOTS * L.SLOT_PITCH / 2; return s, solids, [("header", sign(s, -.002, -w, w, z1 + .035, z1 + .165), f"dolly_{hand}.png")]


def shelf():
    s, solids = Shape(), []; w, d, top = L.SHELF["w"] / 2, L.SHELF["d"], 1.62
    for z in L.SHELF["boards"]:
        solids.append(((0, -w, z - .02), (d, w, z))); s.box("board", (.004, -w, z - .018), (d, w, z)); s.box("red", (0, -w, z - .05), (.004, w, z + .0)); s.box("steel_dark", (.004, -w, z - .05), (d, w, z - .0185))
    for x in (0, d - .04):
        for y in (-w - .04, w):
            s.box("steel_dark", (x, y, 0), (x + .04, y + .04, top)); solids.append(((x, y, 0), (x + .04, y + .04, top)))
    for z in (.55, 1.05):
        s.box("steel_dark", (d - .006, -w, z), (d, w, z + .04))
    return s, solids, [("header", sign(s, -.002, -.45, .45, 1.49, 1.61), "exceptions.png")]


def screen():
    s = Shape(); w, h, z, b = L.SCREEN["w"] / 2, L.SCREEN["h"] / 2, L.SCREEN["z"], L.SCREEN["body"]; s.box("bezel", (.001, -w - .02, z - h - .02), (b, w + .02, z + h + .02))
    for y in (-w - .02, w):
        s.box("bezel", (-.008, y, z - h - .02), (.001, y + .02, z + h + .02))
    for q in (z - h - .02, z + h):
        s.box("bezel", (-.008, -w, q), (.001, w, q + .02))
    s.box("steel_dark", (b, -.04, .03), (b + .08, .04, z + .2)); s.box("steel_dark", (-.25, -.35, 0), (b + .35, .35, .03)); s.box("steel_dark", (b, -.2, z - .15), (b + .02, .2, z + .15))
    return s, [((0, -w - .02, z - h - .02), (b, w + .02, z + h + .02)), ((b, -.04, .03), (b + .08, .04, z)), ((-.25, -.35, 0), (b + .35, .35, .03))], [("face", [(-.0005, w, z - h), (-.0005, -w, z - h), (-.0005, -w, z + h), (-.0005, w, z + h)], "screen.png")]


# --- room -----------------------------------------------------------------------------------------------------------
def room():
    s, solids = Shape(), []; X, Y, Z = L.ROOM["x"], L.ROOM["y"], L.ROOM["z"]; r = np.random.default_rng(5)
    solids += [((-X - .5, -Y - .5, -.5), (X + .5, Y + .5, 0))] + [((-X - .3, q * Y + min(q, 0) * .3, 0), (X + .3, q * Y + max(q, 0) * .3, Z)) for q in (-1, 1)] + [((q * X + min(q, 0) * .3, -Y, 0), (q * X + max(q, 0) * .3, Y, Z)) for q in (-1, 1)]
    s.box("wall", (-X - .3, -Y - .3, -.02), (X + .3, -Y - .1, Z)); s.box("wall", (-X - .3, Y + .1, -.02), (X + .3, Y + .3, Z)); s.box("wall", (-X - .3, -Y, -.02), (-X - .1, Y, Z)); s.box("wall", (X + .1, -Y, -.02), (X + .3, Y, Z))
    for a, b, at in ((X, Y, lambda t, z, d: (t, d, z)), (Y, X, lambda t, z, d: (d, t, z))):          # insulated panels, 1.1 m wide, darker plinth, small gaps between them
        for q in (-1, 1):
            n = int(round(2 * a / 1.1)); g = 2 * a / n
            for i in range(n):
                t0, t1 = -a + i * g + .004, -a + (i + 1) * g - .004
                for z0, z1, look, d in ((0, 1.1, "wall_low", .012), (1.11, Z, "wall", 0)):
                    p, m = at(t0, z0, q * (b - d)), at(t1, z1, q * (b + .1)); s.box(look, np.minimum(p, m), np.maximum(p, m))
            p, m = at(-a, 1.095, q * (b - .016)), at(a, 1.115, q * (b + .05)); s.box("joint", np.minimum(p, m), np.maximum(p, m))
    s.box("deck", (-X - .3, -Y - .3, Z + .30), (X + .3, Y + .3, Z + .34))
    for x in np.arange(-X, X, .4):
        s.box("deck", (x, -Y, Z + .24), (x + .2, Y, Z + .30))
    for x in (-X + .1, -5., 0., 5., X - .1):       # portal frames with foot guards
        for z0, z1, h in ((Z - .30, Z - .285, .09), (Z - .285, Z + .225, .006), (Z + .225, Z + .24, .09)):
            s.box("beam", (x - h, -Y, z0), (x + h, Y, z1))
        for q in (-1, 1):
            y0, y1 = sorted((q * (Y - .02), q * (Y - .30))); s.box("beam", (x - .10, y0, 0), (x + .10, y0 + .014, Z - .3)); s.box("beam", (x - .10, y1 - .014, 0), (x + .10, y1, Z - .3)); s.box("beam", (x - .006, y0, 0), (x + .006, y1, Z - .3)); solids.append(((x - .10, y0, 0), (x + .10, y1, 3)))
            g0, g1 = sorted((q * (Y - .31), q * (Y - .37))); s.box("yellow", (x - .20, g0, 0), (x + .20, g1, .75))
    for y in np.arange(-Y + 1.4, Y, 1.4):
        s.box("beam", (-X, y - .03, Z + .16), (X, y + .03, Z + .24))
    for x0 in (-8.6, -5.9, -3.2, .3, 3.0):         # pallet racking along the north wall
        y0, y1 = Y - 1.55, Y - .45
        for x in (x0, x0 + 2.6):
            for y in (y0, y1 - .08):
                s.box("blue", (x, y, 0), (x + .09, y + .08, 4.6))
            for z in np.arange(.3, 4.4, .6):
                s.box("blue", (x + .03, y0 + .08, z), (x + .06, y1 - .08, z + .04))
        solids.append(((x0, y0, 0), (x0 + 2.69, y1, 4.6)))
        for z in (.0, 1.55, 3.05):
            if z:
                [s.box("orange", (x0 + .09, y, z - .11), (x0 + 2.6, y + .05, z)) for y in (y0, y1 - .05)]
            for k in (0, 1):
                if r.random() < .12:
                    continue
                px, py = x0 + .16 + k * 1.24, y0 - .02
                for q in range(5):
                    s.box("wood", (px, py + q * .225, z + .11), (px + 1.15, py + q * .225 + .10, z + .132))
                for q in (0, .52, 1.05):
                    s.box("wood", (px + q, py, z), (px + q + .10, py + 1.0, z + .11))
                look = ("carton_a", "carton_b")[int(r.integers(2))]; nz = int(r.integers(2, 4)); cw, cd, ch = 1.12 / 3, .49, .30
                for a in range(3):
                    for b in range(2):
                        for c in range(nz):
                            j = r.uniform(-.006, .006, 2); lo = np.array([px + .015 + a * cw + j[0], py + .01 + b * cd + j[1], z + .134 + c * ch]); hi = lo + [cw - .012, cd - .012, ch - .002]; s.box(look, lo, hi)
                            if b == 0:
                                m = (lo[0] + hi[0]) / 2; s.box("tape", (m - .025, lo[1] - .0006, lo[2] + ch * .55), (m + .025, lo[1] + .001, hi[2]))
    for x in np.arange(-8.4, 8.5, 2.4):            # guard rail along the south walkway
        s.box("yellow", (x - .05, -4.35, 0), (x + .05, -4.25, 1.05)); solids.append(((x - .05, -4.35, 0), (x + .05, -4.25, 1.05)))
        if x < 7.8:
            [s.box("yellow", (x + .05, -4.32, z), (x + 2.35, -4.28, z + .11)) for z in (.42, .86)]
    solids.append(((-8.4, -4.32, .42), (8.4, -4.28, .97)))
    x0, y = 1.2, -Y + .02                          # roll-up door
    for i in range(24):
        s.box("deck", (x0, y, i * .14), (x0 + 3.2, y + .03, i * .14 + .132))
    s.box("yellow", (x0 - .12, y, 0), (x0, y + .10, 3.45)); s.box("yellow", (x0 + 3.2, y, 0), (x0 + 3.32, y + .10, 3.45)); s.box("beam", (x0 - .12, y, 3.36), (x0 + 3.32, y + .42, 3.80))
    s.rod("red", (-5.32, -Y + .42, .62), (-5.32, -Y + .42, 1.08), .075, 24); s.rod("zinc", (-5.32, -Y + .42, 1.08), (-5.32, -Y + .42, 1.16), .02); s.box("rubber", (-5.36, -Y + .34, 1.14), (-5.28, -Y + .50, 1.17)); s.box("red", (-5.52, -Y + .0, 1.5), (-5.12, -Y + .02, 1.9))
    for x, look in ((7.6, "bin"), (8.3, "steel_dark")):
        s.box(look, (x, -3.9, .06), (x + .58, -3.2, 1.0)); s.box(look, (x - .02, -3.94, 1.0), (x + .60, -3.16, 1.06)); solids.append(((x - .02, -3.94, 0), (x + .60, -3.16, 1.06))); [s.rod("rubber", (x + .04 + k * .44, -3.24, .08), (x + .10 + k * .44, -3.24, .08), .08) for k in (0, 1)]
    lamps = [(x, y) for x in (-7.2, -3.6, 0., 3.6, 7.2) for y in (-4.6, 0., 4.6)]
    for x, y in lamps:
        s.box("sign_back", (x - .72, y - .17, Z - .52), (x + .72, y + .17, Z - .46)); s.box("lamp", (x - .69, y - .14, Z - .524), (x + .69, y + .14, Z - .52)); [s.rod("zinc", (x + q, y, Z - .46), (x + q, y, Z + .2), .004, 6) for q in (-.6, .6)]
    return s, solids, lamps


def stage(path):
    st = D.new(path, "/World"); mat = D.grip(st, "/World/grip"); n = 0

    def put(name, f, shape, solids, pictures):
        nonlocal n
        g = UsdGeom.Xform.Define(st, f"/World/{name}"); g.AddTranslateOp().Set(Gf.Vec3d(f["x"], f["y"], 0)); g.AddRotateZOp().Set(float(f["yaw"])); D.draw(st, f"/World/{name}", shape)
        for i, (lo, hi) in enumerate(solids):
            D.solid(st, f"/World/{name}/solid_{i:02d}", lo, hi, mat)
        for tag, q, image in pictures:
            D.picture(st, f"/World/{name}/{tag}", q, image, f"/World/{name}/looks", .5, **({"glow": .9} if tag == "face" else {}))
    for (h, c), f in L.RACKS.items():
        put(f"rack_{h}_{c}", f, *rack(h, c, f))
    for h, f in L.DOLLIES.items():
        put(f"dolly_{h}", f, *dolly(h))
    put("exception_shelf", L.SHELF, *shelf()); put("order_screen", L.SCREEN, *screen()); s, solids, lamps = room(); put("room", dict(x=0, y=0, yaw=0), s, solids, [])
    X, Y = L.ROOM["x"], L.ROOM["y"]; D.picture(st, "/World/room/floor", [(-X, -Y, .0005), (X, -Y, .0005), (X, Y, .0005), (-X, Y, .0005)], "floor_c.jpg", "/World/room/looks", .45, rough_map="floor_r.jpg")

    def light(name, x, y, z, w, h, power, turn=(0, 0, 0)):
        q = UsdLux.RectLight.Define(st, f"/World/lights/{name}"); q.CreateWidthAttr(w); q.CreateHeightAttr(h); q.CreateIntensityAttr(power); q.CreateColorAttr(Gf.Vec3f(1, .98, .95)); q.AddTranslateOp().Set(Gf.Vec3d(x, y, z)); q.AddRotateXYZOp().Set(Gf.Vec3f(*turn)); q.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool, True).Set(name.startswith("lamp"))   # hidden with "visibility" a light is off
    for i, (x, y) in enumerate(lamps):
        light(f"lamp_{i:02d}", x, y, L.ROOM["z"] - .53, 1.38, .28, 22000.)
    light("fill_top", 0, 0, L.ROOM["z"] - .6, 18., 12., 350.); light("fill_roof", 0, 0, 4.7, 18., 12., 120., (180, 0, 0))       # soft light into the slots and on the roof; not seen by cameras
    for name, x, y, w, turn in (("west", -9.8, 0, 12., (0, -90, 0)), ("east", 9.8, 0, 12., (0, 90, 0)), ("south", 0, -6.6, 18., (90, 0, 0)), ("north", 0, 5.3, 18., (-90, 0, 0))):
        light(f"fill_{name}", x, y, 2.2, *((3.2, w) if x else (w, 3.2)), 420., turn)
    light("fill_dollies", 3.4, 0, 2.9, 2.4, .6, 5000., (0, -55, 0))
    st.GetRootLayer().Save()


def tile(path, colour):
    st = D.new(path, "/tile"); w, h = L.TILE_W / 2, L.TILE_H / 2; D.picture(st, "/tile/face", [(0, w, -h), (0, -w, -h), (0, -w, h), (0, w, h)], f"tile_{colour}.png", "/tile/looks", .4, glow=.9); st.GetRootLayer().Save()


def build(out, seed):
    shutil.rmtree(out, ignore_errors=True); parts = L.stock(seed); textures.build(out / "tex", parts); shapes = {}
    for c in L.COLOURS:
        shapes["L", c] = trim_shape(c); shapes["R", c] = shapes["L", c].mirrored()
    for p in parts:
        trim(out / f"{p['name']}.usdc", p, shapes)
    [tile(out / f"tile_{c}.usdc", c) for c in L.COLOURS]; stage(out / "stage.usdc"); return shapes


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--stray-seed", type=int, default=1); ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[1] / "dist" / "scene"); a = ap.parse_args(); build(a.out, a.stray_seed)
    root = Path(__file__).resolve().parents[1]
    for f in ("LICENSE", "NOTICE.md", "assets/DEJAVU-LICENSE.txt"):
        shutil.copy(root / f, a.out)
    files = [p for p in a.out.rglob("*") if p.is_file()]; print(len(files), "files,", round(sum(p.stat().st_size for p in files) / 1e6, 1), "MB in", a.out)
