"""Write identified servo/friction values (tools/sysid_servo.py JSON) into a KISTAR Hand URDF.

URDF has no fields for a position servo, so the values are split:
  * <dynamics damping="0" friction="frictionloss"/>   joint Coulomb friction [N m]; viscous damping lives in the servo kv
  * <limit effort="effort" .../>                       servo force limit [N m]
  * an XML comment above the joint with kp, kv, armature and the finger delay (drive gains for Isaac etc.)
MuJoCo users get all values in the MJCF via `tools/urdf_to_mjcf_hand.py --servo <json>`.

  python tools/apply_servo_to_urdf.py robots/hands/kistar_hand/kistar_hand_right.urdf \
      robots/hands/kistar_hand/sysid/servo_right_tactile.json -o robots/hands/kistar_hand/kistar_hand_right.urdf
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf")
    ap.add_argument("servo")
    ap.add_argument("-o", "--output", required=True)
    a = ap.parse_args()
    S = json.loads(Path(a.servo).read_text())
    text = Path(a.urdf).read_text()
    f = lambda v: f"{v:.4g}"
    n = 0

    def repl(m: re.Match) -> str:
        nonlocal n
        indent, block, name = m.group(1), m.group(2), m.group(3)
        if name not in S["joints"]:
            return m.group(0)
        p = S["joints"][name]; finger = name.split("_")[2]
        block = re.sub(r'(<limit\b[^>]*?effort=")[^"]*(")', lambda k: k.group(1) + f(p["effort"]) + k.group(2), block, count=1)
        dyn = f'<dynamics damping="{f(p.get("damping", 0.0))}" friction="{f(p["frictionloss"])}"/>'
        block = re.sub(r"<dynamics\b[^>]*/>", dyn, block, count=1) if "<dynamics" in block else block.replace("</joint>", f"  {dyn}\n{indent}</joint>")
        note = (f'{indent}<!-- servo identified on the real hand ({Path(a.servo).name}): kp={f(p["kp"])} N m/rad, '
                f'kv={f(p["kv"])} N m s/rad, armature={f(p["armature"])} kg m^2, delay={f(S["delay_s"][finger])} s -->\n')
        n += 1
        return note + indent + block
    text = re.sub(r"^[ \t]*<!-- servo identified[^\n]*\n", "", text, flags=re.M)          # idempotent
    out = re.sub(r'^([ \t]*)(<joint name="([^"]+)" type="revolute">.*?</joint>)', repl, text, flags=re.S | re.M)
    Path(a.output).write_text(out)
    print(f"{a.output}: {n} joints updated from {a.servo}")


if __name__ == "__main__":
    main()
