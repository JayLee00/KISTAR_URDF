"""Widen URDF joint limits so they cover the joint angles the real hand actually reaches.

The recorded encoder angles (and the commands the controller accepted) go beyond the CAD limits on some joints,
e.g. the distal finger joints reach about -45 deg against a 0 deg lower limit. Limits are only ever widened:
  lower = min(lower, p0.1 - margin), upper = max(upper, p99.9 + margin), measured over all given recordings.

  python tools/widen_limits_from_data.py robots/hands/kistar_hand/kistar_hand_right.urdf --hand nmi \
      --data <h5 ...> --json robots/hands/kistar_hand/sysid/joint_range_right_tactile.json -o <out.urdf>
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import h5py
import numpy as np

from sysid_servo import C2R, FINGERS, FORMATS


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf")
    ap.add_argument("--hand", choices=list(FORMATS), required=True)
    ap.add_argument("--data", nargs="+", required=True)
    ap.add_argument("--margin_deg", type=float, default=2.0)
    ap.add_argument("--json", required=True, help="where to store the observed ranges")
    ap.add_argument("-o", "--output", required=True)
    a = ap.parse_args()
    k = FORMATS[a.hand]["q"]; Q = []
    for p in a.data:
        with h5py.File(p, "r") as h:
            for dn in (d for d in h if d.startswith("Demo_")):
                q = h[dn][k][:]
                if np.ptp(q):
                    Q.append(q.astype(float) * C2R)
    Q = np.concatenate(Q)
    lo, hi = np.percentile(Q, 0.1, 0), np.percentile(Q, 99.9, 0)
    obs = {f"right_hand_{FINGERS[j // 4]}_{j % 4}_joint": [float(lo[j]), float(hi[j])] for j in range(16)}
    text = Path(a.urdf).read_text(); m = np.radians(a.margin_deg); changed = {}

    def repl(mm: re.Match) -> str:
        block, name = mm.group(0), mm.group(1)
        if name not in obs:
            return block
        L = re.search(r'lower="([^"]+)"', block); U = re.search(r'upper="([^"]+)"', block)
        l0, u0 = float(L.group(1)), float(U.group(1))
        l1, u1 = min(l0, obs[name][0] - m), max(u0, obs[name][1] + m)
        if (l1, u1) != (l0, u0):
            changed[name] = dict(old_deg=[round(np.degrees(l0), 2), round(np.degrees(u0), 2)], new_deg=[round(np.degrees(l1), 2), round(np.degrees(u1), 2)])
        block = block.replace(L.group(0), f'lower="{l1:.4f}"', 1) if l1 != l0 else block
        block = block.replace(U.group(0), f'upper="{u1:.4f}"', 1) if u1 != u0 else block
        return block
    out = re.sub(r'<joint name="([^"]+)" type="revolute">.*?</joint>', repl, text, flags=re.S)
    Path(a.output).write_text(out)
    Path(a.json).write_text(json.dumps(dict(hand_format=a.hand, files=[Path(p).name for p in a.data], margin_deg=a.margin_deg,
                                            observed_p01_p999_rad=obs, widened=changed), indent=1))
    print(f"{a.output}: widened {len(changed)} joints")
    for n, c in changed.items():
        print(f"   {n:28s} {c['old_deg']} -> {c['new_deg']} deg")


if __name__ == "__main__":
    main()
