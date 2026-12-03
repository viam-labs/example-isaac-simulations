"""FK check for rail_ur5e.urdf: parses the URDF, prints link frames at zero joints."""
import sys, xml.etree.ElementTree as ET
import numpy as np
path = sys.argv[1] if len(sys.argv) > 1 else str(__import__("pathlib").Path(__file__).resolve().parents[1] / "assets/rail-ur5e/rail_ur5e.urdf")
root = ET.parse(path).getroot()
def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])
T = {"base_link": np.eye(4)}
joints = root.findall("joint")
for j in joints:  # URDF lists joints parent-first
    o = j.find("origin")
    xyz = [float(v) for v in o.get("xyz").split()]
    m = np.eye(4); m[:3, :3] = rpy(*[float(v) for v in o.get("rpy").split()]); m[:3, 3] = xyz
    T[j.find("child").get("link")] = T[j.find("parent").get("link")] @ m
base = T["ur_base_link"]; inv = np.linalg.inv(base)
np.set_printoptions(precision=4, suppress=True)
print("joint order:", [j.get("name") for j in joints])
for n, t in T.items():
    r = inv @ t
    print(f"{n:16s} pos={r[:3,3]}  x={r[:3,0]} y={r[:3,1]} z={r[:3,2]}")
tool = (inv @ T["tool0"])[:3, 3]
print("tool0 rel ur_base_link:", tool)
Rz = np.diag([-1, -1, 1.0])
uro = Rz @ tool  # ur_description base_link frame (has the pi rotation)
print("ur_description tool0 at zero (base_link, pi-rotated):", uro)
print("this tool0 == Rz(pi) @ ur_description tool0:", np.allclose(tool, Rz @ np.array([0.8172, 0.2329, 0.0628]), atol=2e-4))
print("expected DH:", np.array([-0.425-0.3922, -(0.1333+0.0996), 0.1625-0.0997]))
print("tool0 world at zero rail:", T["tool0"][:3, 3])
