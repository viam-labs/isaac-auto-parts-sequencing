"""All textures of the cell, drawn by this script. Surfaces repeat; the floor, signs, labels and screen tiles do not.

Every surface has a colour map (a multiplier around 1, kept as mean 0.8 so it can go up), a normal map and a roughness map."""
import sys
from pathlib import Path

import numpy as np
import segno
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import layout as L  # noqa: E402

MEAN = .8                                                              # mean of every colour map; materials divide by it
RGB = {"CHR": (.045, .046, .050), "GRY": (.30, .31, .32), "BGE": (.66, .59, .48)}   # linear colours of the trims


def noise(n, lo, hi, seed, stretch=1.):
    """Repeating noise with waves between lo and hi per tile, mean 0, deviation 1. stretch > 1 draws it out along x."""
    r = np.random.default_rng(seed); f = np.fft.fft2(r.standard_normal((n, n))); k = np.hypot(np.fft.fftfreq(n)[:, None] * n, np.fft.fftfreq(n)[None] * n * stretch)
    a = np.fft.ifft2(f * ((k >= lo) & (k <= hi)) / np.maximum(k, 1)).real; return (a - a.mean()) / a.std()


def save(a, path, q=90):
    a = np.asarray(a); Image.fromarray((np.clip(a, 0, 1) * 255 + .5).astype(np.uint8)).save(path, **({"quality": q, "subsampling": 0} if str(path).endswith("jpg") else {}))


def normal(h, depth):
    """OpenGL normal map of a repeating height map; depth is the slope scale."""
    dx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) * depth; dy = (np.roll(h, 1, 0) - np.roll(h, -1, 0)) * depth; n = np.dstack([-dx, -dy, np.ones_like(h)]); return n / np.linalg.norm(n, axis=2, keepdims=True) * .5 + .5


def surfaces(out):
    n = 512; x = np.arange(n); weave = np.sin(x * 2 * np.pi * 32 / n); over = (np.add.outer(x // 8, x // 8) % 2) * 2 - 1
    grain = np.clip(noise(n, 24, 70, 1), -1.2, 1.2) + .35 * noise(n, 70, 160, 2)
    sets = {"grain": (grain, .05, .004 * noise(n, 2, 12, 3), .02 * grain), "paint": (noise(n, 40, 120, 4), .03, .025 * noise(n, 2, 10, 5), .05 * noise(n, 2, 20, 6)),
            "weave": (np.where(over > 0, np.abs(weave)[None], np.abs(weave)[:, None]) + .25 * noise(n, 60, 200, 7), .5, .10 * np.where(over > 0, np.abs(weave)[None], np.abs(weave)[:, None]) + .04 * noise(n, 2, 20, 8), .04 * noise(n, 4, 40, 9)),
            "metal": (noise(n, 20, 240, 10, .06), .05, .05 * noise(n, 10, 200, 11, .06), .08 * noise(n, 4, 60, 12, .1)), "card": (noise(n, 60, 250, 13) * .5 + np.sin(x * 2 * np.pi * 64 / n)[None] * .5, .06, .05 * noise(n, 2, 60, 14), .03 * noise(n, 4, 30, 15)),
            "wall": (noise(n, 8, 120, 16), .04, .03 * noise(n, 1, 8, 17), .04 * noise(n, 2, 20, 18))}
    for k, (h, depth, colour, rough) in sets.items():
        colour, rough = np.broadcast_to(colour, (n, n)), np.broadcast_to(rough, (n, n))
        save(np.repeat(np.clip(MEAN + colour - colour.mean(), 0, 1)[..., None], 3, 2), out / f"{k}_c.jpg"); save(normal(h, depth), out / f"{k}_n.jpg"); save(np.repeat((.5 + rough)[..., None], 3, 2), out / f"{k}_r.jpg")


def font(px, bold=True):
    return ImageFont.truetype("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf", px)


def srgb(c):
    c = np.asarray(c, float); return tuple(int(v) for v in np.round(255 * np.where(c <= .0031308, 12.92 * c, 1.055 * np.maximum(c, 1e-9) ** (1 / 2.4) - .055)))


def text(d, xy, s, px, fill, anchor="mm", bold=True):
    d.text(xy, s, font=font(px, bold), fill=fill, anchor=anchor)


def floor(out):
    """Sealed concrete, 5 mm a pixel, with saw-cut joints, scuffs and painted lines. Image right is +x, image top is +y."""
    s = 200; X, Y = L.ROOM["x"], L.ROOM["y"]; w, h = int(2 * X * s), int(2 * Y * s); n = 4096
    def big(lo, hi, seed): return noise(n, lo, hi, seed).astype(np.float32)[:h, :w]
    g = .47 + .013 * big(2, 12, 20) + .012 * big(12, 60, 21) + .012 * big(100, 900, 22); stain = np.clip(big(3, 16, 23) - 1.3, 0, 1); g -= .05 * stain; rough = .42 + .05 * big(2, 20, 24) + .10 * stain
    im = Image.fromarray((np.clip(np.dstack([g, g * 1.0, g * .985]), 0, 1) * 255).astype(np.uint8)); ro = Image.fromarray((np.clip(rough, 0, 1) * 255).astype(np.uint8)); d, dr = ImageDraw.Draw(im, "RGBA"), ImageDraw.Draw(ro); r = np.random.default_rng(25)
    px = lambda x, y: ((x + X) * s, (Y - y) * s)
    for x in np.arange(-X + 4, X, 4):
        d.line([px(x, -Y), px(x, Y)], fill=(48, 48, 46, 255), width=2)
    for y in (-3.5, 0, 3.5):
        d.line([px(-X, y), px(X, y)], fill=(48, 48, 46, 255), width=2)
    for _ in range(420):                                               # tyre and shoe marks, mostly along the aisle
        x, y = r.uniform(-X, X), r.normal(0, 2.2); a, l = r.normal(0, .25), r.uniform(.05, .7); d.line([px(x, y), px(x + l * np.cos(a), y + l * np.sin(a))], fill=(30, 30, 30, int(r.uniform(8, 34))), width=int(r.integers(2, 9)))
    yellow, white = (214, 164, 24, 235), (206, 206, 200, 230)
    def frame(x0, y0, x1, y1, c, t=.05):
        for a, b in (((x0, y0), (x1, y0 + t)), ((x0, y1 - t), (x1, y1)), ((x0, y0), (x0 + t, y1)), ((x1 - t, y0), (x1, y1))):
            q = [px(a[0], b[1]), px(b[0], a[1])]; d.rectangle(q, fill=c); dr.rectangle(q, fill=90)
    frame(-7.1, -3.1, 7.4, 3.1, yellow, .08)
    for f in L.DOLLIES.values():
        frame(f["x"] - .12, f["y"] - .62, f["x"] + .82, f["y"] + .62, white)
    for (hand, c), f in L.RACKS.items():
        s0 = np.sign(f["y"]); y = sorted((f["y"] - s0 * .10, f["y"] + s0 * 1.10)); frame(f["x"] - 1.08, y[0], f["x"] + 1.08, y[1], white)
    frame(L.SHELF["x"] - .72, -.72, L.SHELF["x"] + .12, .72, (176, 40, 30, 235))
    wear = big(40, 900, 26); a = np.asarray(im).astype(np.float32); base = np.dstack([g] * 3) * 255; k = np.clip((wear - 1.15) * 2, 0, .75)[..., None]; a = a * (1 - k) + base * k
    save(a / 255, out / "floor_c.jpg", 88); ro.save(out / "floor_r.jpg", quality=85)


def signs(out):
    for (hand, c) in L.RACKS:                                          # rack header, 900 x 160 mm
        im = Image.new("RGB", (1440, 256), (238, 238, 234)); d = ImageDraw.Draw(im); d.rectangle([0, 0, 230, 256], fill=(24, 62, 112) if hand == "L" else (134, 42, 32)); text(d, (115, 128), hand + "H", 130, "white")
        text(d, (270, 88), L.part_number(hand, c), 112, (20, 20, 22), "lm"); text(d, (272, 200), f"centre pillar trim, lower, {L.COLOURS[c]}", 44, (70, 70, 72), "lm", False); d.rectangle([1230, 34, 1406, 222], fill=srgb(RGB[c]), outline=(90, 90, 90), width=3); im.save(out / f"rack_{hand}_{c}.png")
    for hand in L.DOLLIES:                                             # dolly header, 7 slots wide, 875 x 130 mm
        im = Image.new("RGB", (1750, 260), (238, 238, 234)); d = ImageDraw.Draw(im); d.rectangle([0, 0, 1750, 92], fill=(24, 62, 112) if hand == "L" else (134, 42, 32)); text(d, (875, 46), f"{hand}H   SEQUENCE   {hand}H", 64, "white")
        for i in range(L.N_SLOTS):
            text(d, (125 + 250 * i, 176), str(i + 1), 130, (20, 20, 22)); d.line([(250 * i, 100), (250 * i, 260)], fill=(150, 150, 150), width=3)
        im.save(out / f"dolly_{hand}.png")
    im = Image.new("RGB", (1200, 160), (176, 40, 30)); d = ImageDraw.Draw(im); text(d, (600, 80), "EXCEPTIONS", 104, "white"); im.save(out / "exceptions.png")
    w, h = L.SCREEN["w"], L.SCREEN["h"]; s = 1400; im = Image.new("RGB", (int(w * s), int(h * s)), (16, 20, 26)); d = ImageDraw.Draw(im); X = lambda y: (w / 2 - y) * s; Y = lambda z: (h / 2 - z) * s
    d.rectangle([0, 0, w * s, .105 * s], fill=(28, 74, 122)); text(d, (w * s / 2, .054 * s), "BUILD ORDER", 88, "white")
    for t, y in (("SLOT", .36), ("LH", L.TILE_Y + L.TILE_W / 4), ("RH", L.TILE_Y - L.TILE_W / 4)):
        text(d, (X(y), Y(L.TILE_TOP + .105)), t, 58, (150, 170, 190))
    for i in range(L.N_CARS):
        z = L.TILE_TOP - i * L.TILE_PITCH; text(d, (X(.36), Y(z)), str(i + 1), 104, "white"); d.rectangle([X(L.TILE_Y + L.TILE_W / 2), Y(z + L.TILE_H / 2), X(L.TILE_Y - L.TILE_W / 2), Y(z - L.TILE_H / 2)], outline=(60, 72, 84), width=3)
    im.save(out / "screen.png")
    for c, name in L.COLOURS.items():
        im = Image.new("RGB", (1056, 168), (16, 20, 26)); d = ImageDraw.Draw(im); ink = "white" if c == "CHR" else (14, 14, 16)
        for k in (0, 1):
            d.rounded_rectangle([k * 528 + 6, 4, k * 528 + 522, 164], 18, fill=srgb(np.array(RGB[c]) * (1.5 if c != "CHR" else 1)), outline=(150, 160, 170), width=4); text(d, (k * 528 + 264, 84), name.upper(), 72, ink)
        im.save(out / f"tile_{c}.png")


def codes(out, parts):
    (out / "codes").mkdir(exist_ok=True)
    for p in parts:
        segno.make(p["code"], error="q", micro=False, boost_error=False).save(str(out / "codes" / f"{p['code']}.png"), scale=16, border=2)


def build(out, parts):
    out.mkdir(parents=True, exist_ok=True); surfaces(out); floor(out); signs(out); codes(out, parts)
