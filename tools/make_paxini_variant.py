"""Make the Paxini-fingertip variant of a KISTAR Hand URDF.

Replaces the visual and collision mesh of every <finger>_3_tip_link with the Paxini PX6AX cap
(01_kistar_hand_stl/paxini_tip_visuals.stl, mm) and recomputes that link's COM and inertia from the cap
mesh at the link's mass (uniform density). Everything else is copied unchanged.

  python tools/make_paxini_variant.py robots/hands/kistar_hand/kistar_hand_right.urdf \
      -o robots/hands/kistar_hand/kistar_hand_right_paxini.urdf [--tip_mass 0.00719]
"""
from __future__ import annotations

import argparse
import re
from pathlib import Path

import numpy as np

from fix_inertia import read_stl, rpy_matrix, solid_props

MESH = "01_kistar_hand_stl/paxini_tip_visuals.stl"
# cap placement in the tip-link frame (same as the Paxini twins / dex-urdf kistar_hand_right_paxini.urdf);
# the thumb tip link is oriented differently from the other three fingers
ORIGINS = {"thumb": dict(rpy="1.5708 0 1.5708", xyz="-0.0146 0.0085 -0.015"),
           "finger": dict(rpy="1.5708 -1.5708 1.5708", xyz="-0.0126 0.0146 -0.0015")}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf")
    ap.add_argument("-o", "--output", required=True)
    ap.add_argument("--tip_mass", type=float, default=None, help="cap mass in kg (default: keep the link's mass)")
    args = ap.parse_args()
    src = Path(args.urdf)
    text = src.read_text()
    cap = read_stl(src.parent / MESH) * 0.001
    props = {}
    for k, o in ORIGINS.items():
        R = rpy_matrix(*map(float, o["rpy"].split()))
        props[k] = solid_props(cap @ R.T + np.array(list(map(float, o["xyz"].split()))))

    def repl(m: re.Match) -> str:
        block = m.group(0)
        kind = "thumb" if "thumb" in m.group(1) else "finger"
        ORIGIN = ORIGINS[kind]
        vol, com, I1 = props[kind]
        mass = args.tip_mass if args.tip_mass else float(re.search(r'<mass value="([^"]+)"', block).group(1))
        block = re.sub(r'<mass value="[^"]+"', f'<mass value="{mass:.6g}"', block, count=1)
        I = I1 * mass / vol
        f = lambda v: f"{v:.6g}"
        block = re.sub(r'(<inertial>.*?<origin[^>]*?xyz=")[^"]*(")', lambda mm: mm.group(1) + " ".join(f(x) for x in com) + mm.group(2), block, count=1, flags=re.S)
        block = re.sub(r"<inertia\b[^>]*/>", f'<inertia ixx="{f(I[0,0])}" ixy="{f(I[0,1])}" ixz="{f(I[0,2])}" iyy="{f(I[1,1])}" iyz="{f(I[1,2])}" izz="{f(I[2,2])}"/>', block, count=1, flags=re.S)
        for tag in ("visual", "collision"):
            new_origin = f'<origin rpy="{ORIGIN["rpy"]}" xyz="{ORIGIN["xyz"]}"/>'
            seg = re.search(rf"<{tag}>.*?</{tag}>", block, flags=re.S).group(0)
            seg2 = re.sub(r"<origin[^>]*/>", new_origin, seg, count=1) if "<origin" in seg else seg.replace(f"<{tag}>", f"<{tag}>\n        {new_origin}", 1)
            block = block.replace(seg, seg2, 1)
            block = re.sub(rf'(<{tag}>.*?<mesh filename=")[^"]*("[^>]*?)/>', rf'\g<1>{MESH}" scale="0.001 0.001 0.001"/>', block, count=1, flags=re.S)
        return block
    out, n = re.subn(r'<link name="([^"]*_3_tip_link)">.*?</link>', repl, text, flags=re.S)
    out = re.sub(r'<robot name="([^"]+)"', lambda m: f'<robot name="{m.group(1)}_paxini"', out, count=1)
    Path(args.output).write_text(out)
    print(f"{args.output}: {n} tip links -> Paxini cap (cap volume {props['finger'][0]*1e6:.2f} cm3)")


if __name__ == "__main__":
    main()
