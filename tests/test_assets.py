import sys
from pathlib import Path

import cv2
import numpy as np
import pytest
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, UsdUtils

ROOT = Path(__file__).parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "assets")]
import build_assets as B  # noqa: E402
import layout as L  # noqa: E402


@pytest.fixture(scope="session")
def scene(tmp_path_factory):
    out = tmp_path_factory.mktemp("scene"); B.build(out, 1); return out


def meshes(st, drawn):
    return [p for p in st.Traverse() if p.IsA(UsdGeom.Gprim) and (UsdGeom.Imageable(p).ComputePurpose() != "guide") == drawn]


def test_trims(scene):
    """Shipped collision pieces are the ones from the layout; body, mass, grip and no-sleep are set; everything is inside the file."""
    for part in L.stock(1):
        st = Usd.Stage.Open(str(scene / f"{part['name']}.usdc")); root = st.GetDefaultPrim(); pieces = [p for p in root.GetChildren() if p.GetName().startswith("piece_")]
        assert root.HasAPI(UsdPhysics.RigidBodyAPI) and UsdPhysics.MassAPI(root).GetMassAttr().Get() == pytest.approx(L.MASS) and root.GetAttribute("physxRigidBody:enableCCD").Get() is True and root.GetAttribute("physxRigidBody:sleepThreshold").Get() == 0
        assert np.allclose([p.GetAttribute("points").Get() for p in pieces], L.hulls(part["hand"]), atol=1e-6) and len(pieces) == 12
        for p in pieces:
            assert p.HasAPI(UsdPhysics.CollisionAPI) and UsdPhysics.MeshCollisionAPI(p).GetApproximationAttr().Get() == "convexHull" and p.GetAttribute("physxCollision:contactOffset").Get() == pytest.approx(L.CONTACT_OFFSET)
            m = UsdPhysics.MaterialAPI(UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial("physics")[0].GetPrim()); assert m.GetPath().HasPrefix(root.GetPath()) and m.GetStaticFrictionAttr().Get() == pytest.approx(L.FRICTION[0])
        for p in st.Traverse():
            for r in p.GetRelationships():
                assert all(t.HasPrefix(root.GetPath()) for t in r.GetTargets())


def test_nothing_missing(scene):
    for f in scene.glob("*.usdc"):
        _, assets, missing = UsdUtils.ComputeAllDependencies(str(f)); assert not missing and all(Path(a).is_relative_to(scene) for a in assets)


@pytest.mark.parametrize("hand", L.HANDS)
def test_drawn_trim_matches_collision(scene, hand):
    """Drawn skin and collision shape differ by little, and nothing drawn leaves the outer size of the part."""
    part = next(p for p in L.stock(1) if p["hand"] == hand); st = Usd.Stage.Open(str(scene / f"{part['name']}.usdc")); P = np.concatenate([np.array(p.GetAttribute("points").Get()) for p in meshes(st, True)]); lo, hi = L.POINTS[hand].min(0), L.POINTS[hand].max(0)
    assert (P > lo - .003).all() and (P < hi + .003).all(); S = B.skin(); u, t = np.linspace(0, L.LENGTH, B.NU), np.linspace(0, 1, B.NT); d = np.abs(S[..., 2] - [[B.facets(a, b) for b in t] for a in u])
    assert d.max() < .005 and (d < .002).mean() > .9, (d.max(), (d < .002).mean())


def test_faces_point_out(scene):
    """Stored normals agree with the direction of the faces, for both hands and the stage."""
    for f in ("trim_00", "trim_47", "stage"):
        st = Usd.Stage.Open(str(scene / f"{f}.usdc"))
        for p in meshes(st, True):
            P, N, C, I = (np.array(p.GetAttribute(k).Get()) for k in ("points", "normals", "faceVertexCounts", "faceVertexIndices")); s = np.concatenate([[0], np.cumsum(C)[:-1]]); a, b, c = P[I[s]], P[I[s + 1]], P[I[s + 2]]; g = np.cross(b - a, c - a); k = np.linalg.norm(g, axis=1) > 1e-10
            assert (np.einsum("ij,ij->i", g, N[I[s]])[k] > 0).mean() > .995, (f, p.GetPath())


def test_codes_read(scene):
    for part in L.stock(1):
        assert cv2.QRCodeDetector().detectAndDecode(cv2.imread(str(scene / "tex" / "codes" / f"{part['code']}.png")))[0] == part["code"]


def test_parts_start_clear(scene):
    """No part starts inside a collision box of the stage, and every slot is as wide as the layout says."""
    st = Usd.Stage.Open(str(scene / "stage.usdc")); cache = UsdGeom.XformCache(); boxes = [np.array(cache.GetLocalToWorldTransform(p)) for p in meshes(st, False)]; assert len(boxes) > 150
    for part in L.stock(1):
        q = L.outline(part["hand"], *L.start_pose(part)).reshape(-1, 8, 3); q = np.concatenate([q[:, i] + (q[:, j] - q[:, i]) * t for i in range(8) for j in range(i, 8) for t in np.linspace(0, 1, 5)]); h = np.column_stack([q, np.ones(len(q))])
        for M in boxes:
            inside = .5 - np.abs((h @ np.linalg.inv(M))[:, :3]); depth = (inside * np.linalg.norm(M[:3, :3], axis=1)).min(1).max(); assert depth < 2e-4, (part["name"], depth)


def test_lights(scene):
    """Every light is on, and each side light points into the room."""
    st = Usd.Stage.Open(str(scene / "stage.usdc")); cache = UsdGeom.XformCache(); lights = [p for p in st.Traverse() if p.GetTypeName() == "RectLight"]; assert len(lights) == 22
    for p in lights:
        assert UsdGeom.Imageable(p).ComputeVisibility() != "invisible"; M = np.array(cache.GetLocalToWorldTransform(p)); at, ray = M[3, :3], -M[2, :3]; name = p.GetName()
        if name == "fill_dollies":
            assert ray[0] > .8 and ray[2] < 0; continue
        assert ray[2] > .9 if name == "fill_roof" else ray[2] < -.9 if name.startswith(("lamp", "fill_top")) else ray[:2] @ at[:2] < -1, (name, ray)


def test_a_part_lying_at_an_angle_is_measured_exactly(scene):
    from pxr import Gf, Usd, UsdGeom
    st = Usd.Stage.CreateInMemory()
    for i, s in enumerate(p for p in L.stock(1) if p["turned"]):
        x = UsdGeom.Xform.Define(st, f"/World/p{i}"); x.GetPrim().GetReferences().AddReference(str(scene / f"{s['name']}.usdc")); x.ClearXformOpOrder(); x.AddOrientOp().Set(Gf.Quatf(*[float(v) for v in L.quat(L.start_pose(s)[1])]))
        b = UsdGeom.BBoxCache(0, ["default", "render"]).ComputeUntransformedBound(x.GetPrim()).ComputeAlignedRange().GetSize(); assert abs(b[0] - .85) < 2e-3 and abs(b[1] - .43) < 2e-3
