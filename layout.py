"""Every size, slot frame and start pose of the cell, in one place. Assets, config, scoring and tests all read this file.

World: z up, metres. A slot frame has its mouth in the plane x = 0 and runs to +x; y is across, z is up.
A trim's own frame: u along its length with the foot at 0, v across its width with the rear edge at 0, w through its thickness.
Left trims have their hollow side (B-side) towards -w. Right trims are the mirror image in w."""
import random

import numpy as np

# Trim: collision shape. Changing anything in this block changes how parts fit; the sandbox tests have to be run again.
LENGTH, THICK, SHELL, MASS = .850, .085, .013, .8
FRICTION, CONTACT_OFFSET, REST_OFFSET = (.35, .30), .002, 0.
U = np.array([0, .12, .25, .45, .65, .85])          # stations along the trim
V0 = np.array([0, .010, .035, .040, .040, .040])    # rear edge
V1 = np.array([.430, .360, .245, .225, .220, .220]) # front edge
BOW = np.array([.030, .036, .040, .030, .015, 0])   # curve along the length
CROWN = .032                                        # curve across the width
ACROSS = [3, 3, 2, 2, 2]                            # convex pieces across each span

# Dolly slots (upright) and rack slots (flat), clear sizes
SLOT_W, SLOT_D, SLOT_H, SLOT_PITCH, WALL, SLOT_Z, N_SLOTS = .105, .560, 1.250, .125, .020, .480, 7
RACK_W, RACK_D, RACK_H, RACK_PITCH, RACK_Z0 = .920, .480, .135, .155, .250
SHORT, TALL = 7, 11

HANDS = ("L", "R")
COLOURS = {"CHR": "charcoal", "GRY": "grey", "BGE": "beige"}
AISLE = 1.5
RACKS = {(h, c): dict(x=x, y=s * AISLE, yaw=s * 90., rows=SHORT if (i + (s < 0)) % 2 else TALL) for s, h in ((1, "L"), (-1, "R")) for i, (c, x) in enumerate((("CHR", -3.15), ("GRY", 0.), ("BGE", 3.15)))}
DOLLIES = {"L": dict(x=5.6, y=.7, yaw=0.), "R": dict(x=5.6, y=-.7, yaw=0.)}
SHELF = dict(x=-5.6, y=0., yaw=180., w=1.2, d=.6, boards=(.30, .80, 1.30))
SCREEN = dict(x=5.9, y=2.15, yaw=30., w=.96, h=1.16, z=1.55, body=.06)      # its face looks towards -x of its own frame
TILE_W, TILE_H, TILE_PITCH, TILE_Y, TILE_TOP = .66, .105, .125, -.12, .300  # order tiles; y of their middle; height of row 1 over the screen's middle
ROOM = dict(x=10., y=7., z=6.2)                                             # half length, half width, height

PER_RACK, N_CARS, MAX_SAME, SPARE = 8, 7, 5, 2      # parts of a number; cars in an order; most cars of one colour; right-rack spares left in the worst case

# Poses of a left trim at rest, recorded in the sandbox (module 0.0.8, 120 Hz), in the slot's frame:
# offset from the middle of the shelf edge, then w, x, y, z. A right trim's pose is the mirror image across the slot.
REST_FLAT = ((.02517, .42434, -.02998), (.706997, -.012474, -.012471, -.706995))
REST_TURNED = ((.01523, .40402, -.02998), (.737106, -.011917, -.013004, -.675542))


def mid(k, t):
    """Point on the hollow face at station k, fraction t across."""
    v = V0[k] + t * (V1[k] - V0[k]); return np.array([U[k], v, BOW[k] + CROWN * (1 - (2 * t - 1) ** 2)])


def side(hand):
    return np.array([1., 1., 1. if hand == "L" else -1.])


def hulls(hand):
    """The 12 convex pieces of a trim, 8 points each: four on the hollow face, then the same four on the visible face."""
    out = []
    for s, n in enumerate(ACROSS):
        for j in range(n):
            q = [mid(k, t) for k in (s, s + 1) for t in (j / n, (j + 1) / n)]
            out.append(np.array([p + [0, 0, d] for d in (0, SHELL) for p in q]) * side(hand))
    return out


POINTS = {h: np.concatenate(hulls(h)) for h in HANDS}


def quat(R):
    """w, x, y, z of a rotation matrix."""
    K = np.array([[R[0, 0] - R[1, 1] - R[2, 2], 0, 0, 0], [R[0, 1] + R[1, 0], R[1, 1] - R[0, 0] - R[2, 2], 0, 0],
                  [R[0, 2] + R[2, 0], R[1, 2] + R[2, 1], R[2, 2] - R[0, 0] - R[1, 1], 0],
                  [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], R.trace()]]) / 3
    q = np.linalg.eigh(K)[1][:, -1][[3, 0, 1, 2]]; return q if q[0] >= 0 else -q


def rot(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rz(deg):
    a = np.radians(deg); c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])


def mirror(p, R):
    """The same pose for the other hand, mirrored across the slot (y)."""
    M = np.diag([1., -1., 1.]); return M @ np.asarray(p, float), M @ R @ np.diag([1., 1., -1.])


def to_world(frame, p, R):
    Z = rz(frame["yaw"]); return Z @ np.asarray(p, float) + [frame["x"], frame["y"], 0], Z @ R


def to_local(frame, p, R):
    Z = rz(frame["yaw"]).T; return Z @ (np.asarray(p, float) - [frame["x"], frame["y"], 0]), Z @ R


def rack_slot(col, row):
    """Middle of a rack slot's front lower edge, in the rack's frame. Column 0 or 1, row 0 lowest."""
    return np.array([0, (col - .5) * (RACK_W + WALL), RACK_Z0 + row * RACK_PITCH])


def dolly_slot(i):
    """The same for dolly slot i, counted from 0 on the left as you look into the dolly."""
    return np.array([0, ((N_SLOTS - 1) / 2 - i) * SLOT_PITCH, SLOT_Z])


def rest_in_rack(hand, col, row, turned=False):
    p, q = REST_TURNED if turned else REST_FLAT; p, R = np.array(p), rot(q)
    if hand == "R":
        p, R = mirror(p, R)
    return p + rack_slot(col, row), R


def rest_in_dolly(hand, i, x_rear=.06):
    """Standing in the middle of a dolly slot with its rear edge x_rear behind the front."""
    R = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], float); p = np.array([x_rear, -(POINTS["L"][:, 2].min() + POINTS["L"][:, 2].max()) / 2, 0])
    if hand == "R":
        p, R = mirror(p, R)
    return p + dolly_slot(i), R


def outline(hand, p, R):
    return POINTS[hand] @ np.asarray(R).T + np.asarray(p)


def part_number(hand, colour):
    return f"CPL-{hand}-{colour}"


def stock(stray_seed=1):
    """The 48 parts: name, hand, colour, code, the rack it lies in, column, row, turned. Two strays have changed places between racks."""
    r = random.Random(f"stock {stray_seed}"); parts = []
    for (h, c), rack in RACKS.items():
        slots = [(k, row) for row in range(rack["rows"]) for k in (0, 1)]; r.shuffle(slots); turned = r.randrange(PER_RACK)
        for i, (k, row) in enumerate(sorted(slots[:PER_RACK], key=lambda s: (s[1], s[0]))):
            parts.append(dict(name=f"trim_{len(parts):02d}", hand=h, colour=c, rack=(h, c), col=k, row=row, turned=i == turned))
    serials = r.sample(range(100, 1000), len(parts))
    for p, n in zip(parts, serials):
        p["code"] = f"{part_number(p['hand'], p['colour'])}-{n:04d}"
    a, b = r.sample(list(RACKS), 2); a, b = (r.choice([p for p in parts if p["rack"] == k]) for k in (a, b))
    for k in ("rack", "col", "row", "turned"):
        a[k], b[k] = b[k], a[k]
    a["stray"] = b["stray"] = True; return parts


def start_pose(part):
    """World pose of a part where it lies at the start."""
    return to_world(RACKS[part["rack"]], *rest_in_rack(part["hand"], part["col"], part["row"], part["turned"]))


def order(seed):
    """Colours of the seven cars in build order; at most MAX_SAME alike."""
    r = random.Random(f"order {seed}")
    while True:
        cars = [r.choice(list(COLOURS)) for _ in range(N_CARS)]
        if max(map(cars.count, COLOURS)) <= MAX_SAME:
            return cars


def tile_pose(row, colour, shown):
    """World pose of an order tile: on the screen's face, or hidden inside its body."""
    k = list(COLOURS).index(colour); return to_world(SCREEN, [-.004 if shown else .015 + .012 * k, TILE_Y, SCREEN["z"] + TILE_TOP - row * TILE_PITCH], np.eye(3))


def label(hand):
    """Centre, up, right and outward normal of the code label: hollow face, upper end, on one flat piece."""
    a, b, c, d = (mid(k, t) for k, t in ((4, .5), (4, 1.), (5, .5), (5, 1.))); m = (a + b + c + d) / 4
    up = c + d - a - b; up /= np.linalg.norm(up); across = b + d - a - c; across -= up * (across @ up); n = np.cross(up, across); n /= np.linalg.norm(n); n = n if n[2] < 0 else -n
    s = side(hand); up, n, o = up * s, n * s, (m + n * .0015) * s; return o, up, np.cross(up, n), n
