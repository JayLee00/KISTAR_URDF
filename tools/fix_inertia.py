"""Repair KISTAR Hand link inertias exported from SolidWorks.

Export errors found (2026-12-21, see robots/hands/kistar_hand/INERTIA.md):
  * some parts were entered in g*mm^2 but written as if kg*mm^2  -> 1000x too large
  * other parts were taken about the link (joint) origin instead of the centre of mass
  * products of inertia carry the SolidWorks sign (+int xy dm) instead of the tensor sign (-int xy dm)
  * thumb-chain and finger-motor COMs do not match the link meshes (axes swapped / z sign flipped)

For every link with a mesh and mass > 0 the SolidWorks tensor is interpreted four ways
(as is / shifted from link origin to COM / /1000 / /1000 and shifted). Each interpretation is also tried with flipped products. The candidate closest to
the tensor of the link mesh (uniform density, scaled to the measured mass, taken about the URDF COM)
is kept when its relative error is below --tol; otherwise the mesh tensor (and mesh COM) is used.

  python tools/fix_inertia.py robots/hands/kistar_hand/kistar_hand_right.urdf -o out.urdf [--report r.csv]
"""
from __future__ import annotations

import argparse
import csv
import re
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


def read_stl(path: Path) -> np.ndarray:
    b = path.read_bytes()
    if b[:5] == b"solid" and b"facet" in b[:512]:
        v = [list(map(float, l.split()[1:4])) for l in b.decode(errors="ignore").splitlines() if l.strip().startswith("vertex")]
        return np.asarray(v, float).reshape(-1, 3, 3)
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return a["v"].reshape(-1, 3, 3).astype(float)


def solid_props(tri: np.ndarray):
    """Volume, centroid and inertia about the centroid of a closed mesh with density 1."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    d = np.einsum("ij,ij->i", a, np.cross(b, c))
    vol = d.sum() / 6.0
    com = (d[:, None] * (a + b + c)).sum(0) / (24.0 * vol)
    can = np.array([[2, 1, 1], [1, 2, 1], [1, 1, 2]]) / 120.0
    P = np.einsum("t,tki,kl,tlj->ij", d, np.stack([a, b, c], 1), can, np.stack([a, b, c], 1))   # second moments
    P -= vol * np.outer(com, com)
    I = np.trace(P) * np.eye(3) - P
    return abs(vol), com, I * np.sign(vol)


def rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def shift(I: np.ndarray, m: float, d: np.ndarray) -> np.ndarray:
    """Parallel-axis term for moving a COM tensor by d (add) — subtract it to go back to the COM."""
    return m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))


def valid(I: np.ndarray) -> bool:
    e = np.linalg.eigvalsh((I + I.T) / 2)
    return e.min() > 0 and e[0] + e[1] >= e[2] * (1 - 1e-6) and e[1] + e[2] >= e[0] and e[0] + e[2] >= e[1]


def vec(t: str | None, n: int = 3) -> np.ndarray:
    return np.asarray([float(x) for x in (t or " ".join(["0"] * n)).split()], float)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf")
    ap.add_argument("-o", "--output", required=True)
    ap.add_argument("--report", help="CSV with the decision per link")
    ap.add_argument("--tol", type=float, default=0.35, help="max relative error to keep a SolidWorks-derived tensor")
    ap.add_argument("--keep", default="right_hand_base_link,left_hand_base_link",
                    help="links left untouched (palm: its SolidWorks part does not match the mesh; fixed in hand-only sims)")
    args = ap.parse_args()
    src = Path(args.urdf)
    text = src.read_text()
    root = ET.fromstring(text)
    rows, new_inertial = [], {}
    for link in root.findall("link"):
        name, inertial = link.get("name"), link.find("inertial")
        geo = link.find("collision/geometry/mesh")
        if geo is None:
            geo = link.find("visual/geometry/mesh")
        if inertial is None or geo is None or name in args.keep.split(","):
            continue
        m = float(inertial.find("mass").get("value"))
        if m <= 0:
            continue
        org = None
        for tag in ("collision", "visual"):
            e = link.find(tag)
            if e is not None and e.find("geometry/mesh") is geo:
                org = e.find("origin")
        R_mesh = rpy_matrix(*vec(org.get("rpy") if org is not None else None))
        t_mesh = vec(org.get("xyz") if org is not None else None)
        scale = vec(geo.get("scale"), 3) if geo.get("scale") else np.ones(3)
        tri = read_stl((src.parent / geo.get("filename")).resolve()) * scale
        tri = tri @ R_mesh.T + t_mesh
        vol, c_mesh, I_mesh = solid_props(tri)
        I_mesh *= m / vol                                    # uniform density scaled to the measured mass

        o = inertial.find("origin")
        c = vec(o.get("xyz") if o is not None else None)
        R_in = rpy_matrix(*vec(o.get("rpy") if o is not None else None))
        e = inertial.find("inertia")
        g = lambda k: float(e.get(k, 0))
        I_sw = R_in @ np.array([[g("ixx"), g("ixy"), g("ixz")], [g("ixy"), g("iyy"), g("iyz")], [g("ixz"), g("iyz"), g("izz")]]) @ R_in.T
        ref = I_mesh + shift(I_mesh, m, c - c_mesh)           # mesh tensor about the URDF COM
        flip = np.diag(np.diag(I_sw)) * 2 - I_sw              # products of inertia with the SolidWorks sign (+int xy dm)
        cands = {}
        for tag, base in (("", I_sw), ("flip_products+", flip)):
            cands[tag + "as_is"] = base
            cands[tag + "origin_to_com"] = base - shift(base, m, c)
            cands[tag + "div1000"] = base / 1000
            cands[tag + "div1000+origin_to_com"] = base / 1000 - shift(base, m, c)
        err = {k: (np.linalg.norm(v - ref) / np.linalg.norm(ref) if valid(v) else np.inf) for k, v in cands.items()}
        best = min(err, key=err.get)
        if err[best] <= args.tol:
            rule, I_new, c_new = best, cands[best], c
        else:
            rule, I_new, c_new = "mesh", I_mesh, c_mesh
        I_new = R_in.T @ I_new @ R_in                        # back into the inertial frame
        new_inertial[name] = (c_new, I_new, rule)
        rows.append(dict(link=name, mass_g=round(m * 1000, 3), rule=rule, rel_err=round(min(err.values()), 3),
                         com_mm_old=" ".join(f"{x*1000:.2f}" for x in c), com_mm_new=" ".join(f"{x*1000:.2f}" for x in c_new),
                         dens_g_cm3=round(m * 1000 / (vol * 1e6), 2),
                         Imax_old=f"{np.linalg.eigvalsh(I_sw).max():.3e}", Imax_new=f"{np.linalg.eigvalsh(I_new).max():.3e}"))

    # rewrite only the <inertial> blocks, keeping the rest of the file byte-for-byte
    def repl(match: re.Match) -> str:
        block = match.group(0)
        name = match.group(1)
        if name not in new_inertial:
            return block
        c_new, I, rule = new_inertial[name]
        f = lambda v: f"{v:.6g}"
        block = re.sub(r'(<inertial>.*?<origin[^>]*?xyz=")[^"]*(")', lambda mm: mm.group(1) + " ".join(f(x) for x in c_new) + mm.group(2), block, count=1, flags=re.S)
        block = re.sub(r"<inertia\b[^>]*/>",
                       f'<inertia ixx="{f(I[0,0])}" ixy="{f(I[0,1])}" ixz="{f(I[0,2])}" iyy="{f(I[1,1])}" iyz="{f(I[1,2])}" izz="{f(I[2,2])}"/>',
                       block, count=1, flags=re.S)
        return block
    out = re.sub(r'<link name="([^"]+)">.*?</link>', repl, text, flags=re.S)
    Path(args.output).write_text(out)
    if args.report:
        with open(args.report, "w", newline="") as fo:
            w = csv.DictWriter(fo, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    for r in rows:
        print(f"{r['link']:34s} {r['mass_g']:7.2f} g  {r['rule']:22s} err {r['rel_err']:6.2f}  Imax {r['Imax_old']} -> {r['Imax_new']}")


if __name__ == "__main__":
    main()
