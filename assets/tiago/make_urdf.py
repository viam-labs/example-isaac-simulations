"""Write tiago.urdf and meshes/ from viam-mujoco-sim's TIAGo++ MJCF.

    uv run python assets/tiago/make_urdf.py <viam-mujoco-sim>/assets/pal_tiago_dual

The source is mujoco_menagerie's pal_tiago_dual (Apache-2.0, PAL Robotics),
as split by viam-mujoco-sim into tiago_base.xml and tiago_upper.xml. See
README.md for what changes on the way to URDF.
"""

import math
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PLANAR_LIMIT_M = 50.0
VIRTUAL_MASS = 0.01
VIRTUAL_INERTIA = 1e-5
# The source's arm actuators cap at 43 (shoulder) down to 3 N m (wrist). With them the cell's moves stalled
# 1-5 degrees short (targets set directly were held exactly; saturation vs contact not isolated) on arm_left_2 (holding the outstretched
# arm up), arm_left_5 and arm_left_6. Every arm joint gets at least this much.
ARM_EFFORT_FLOOR_NM = 100.0


# ---- small maths ----


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def quat_to_rpy(q):
    """URDF rpy (fixed-axis x, then y, then z) of a wxyz quaternion, from its
    rotation matrix so a +-90 degree pitch keeps its roll and yaw."""
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    r00 = 1 - 2 * (y * y + z * z)
    r10 = 2 * (x * y + w * z)
    r20 = 2 * (x * z - w * y)
    r21 = 2 * (y * z + w * x)
    r22 = 1 - 2 * (x * x + y * y)
    r01 = 2 * (x * y - w * z)
    r11 = 1 - 2 * (x * x + z * z)
    pitch = math.atan2(-r20, math.hypot(r00, r10))
    if math.hypot(r00, r10) > 1e-9:
        roll = math.atan2(r21, r22)
        yaw = math.atan2(r10, r00)
    else:  # gimbal lock: put it all in yaw
        roll = 0.0
        yaw = math.atan2(-r01, r11) if pitch > 0 else math.atan2(r01, r11) * -1
    return roll, pitch, yaw


def fmt(v):
    return " ".join(f"{float(c):.9g}" for c in v)


def vec(el, key, default):
    s = el.get(key)
    return tuple(float(c) for c in s.split()) if s else default


def origin(el, pos_key="pos"):
    pos = vec(el, pos_key, (0.0, 0.0, 0.0))
    quat = vec(el, "quat", (1.0, 0.0, 0.0, 0.0))
    return pos, quat


def origin_xml(pos, quat):
    return f'<origin xyz="{fmt(pos)}" rpy="{fmt(quat_to_rpy(quat))}"/>'


# ---- meshes ----


def read_stl(path):
    data = Path(path).read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    if 84 + 50 * n != len(data):
        raise ValueError(f"{path}: not a binary STL")
    rec = np.frombuffer(data, dtype=np.uint8, offset=84).reshape(n, 50)
    return rec[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(np.float64)


def write_stl(path, tris):
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, lengths, out=np.zeros_like(normals), where=lengths > 0)
    out = bytearray(b"TIAGo++ mesh from mujoco_menagerie (Apache-2.0, PAL Robotics)".ljust(80, b" "))
    out += struct.pack("<I", len(tris))
    rec = np.zeros(len(tris), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"] = normals
    rec["v"] = tris
    out += rec.tobytes()
    Path(path).write_bytes(bytes(out))


def bake_meshes(src, roots, out_dir):
    """One STL per MJCF mesh name with its scale applied (a mirror flips the
    winding back), so the URDF needs no negative scales."""
    out_dir.mkdir(exist_ok=True)
    written = {}
    for root in roots:
        meshdir = src / root.find("compiler").get("meshdir", "")
        for m in root.find("asset").findall("mesh"):
            name = m.get("name")
            scale = np.array(vec(m, "scale", (1.0, 1.0, 1.0)))
            tris = read_stl(meshdir / m.get("file")) * scale
            if np.prod(scale) < 0:
                tris = tris[:, ::-1]
            write_stl(out_dir / f"{name}.stl", tris)
            written[name] = f"meshes/{name}.stl"
    return written


# ---- MJCF -> URDF ----


class Writer:
    def __init__(self, meshes, materials):
        self.meshes = meshes
        self.materials = materials
        self.links = []
        self.joints = []
        self.used_materials = set()

    def geometry(self, g):
        kind = g.get("type", "mesh")
        size = vec(g, "size", ())
        if kind == "mesh":
            return f'<mesh filename="{self.meshes[g.get("mesh")]}"/>'
        if kind == "box":
            return f'<box size="{fmt(2 * s for s in size)}"/>'
        if kind == "cylinder":
            return f'<cylinder radius="{size[0]:.9g}" length="{2 * size[1]:.9g}"/>'
        if kind == "sphere":
            return f'<sphere radius="{size[0]:.9g}"/>'
        raise ValueError(f"unsupported geom type {kind}")

    def link(self, name, body, collide_class):
        parts = [f'<link name="{name}">']
        inertial = body.find("inertial") if body is not None else None
        if inertial is not None:
            pos, quat = origin(inertial)
            ixx, iyy, izz = vec(inertial, "diaginertia", (0, 0, 0))
            parts.append(
                f'  <inertial>{origin_xml(pos, quat)}<mass value="{float(inertial.get("mass")):.9g}"/>'
                f'<inertia ixx="{ixx:.9g}" iyy="{iyy:.9g}" izz="{izz:.9g}" ixy="0" ixz="0" iyz="0"/></inertial>'
            )
        else:
            v = VIRTUAL_INERTIA
            parts.append(
                f'  <inertial><mass value="{VIRTUAL_MASS}"/>'
                f'<inertia ixx="{v}" iyy="{v}" izz="{v}" ixy="0" ixz="0" iyz="0"/></inertial>'
            )
        for g in body.findall("geom") if body is not None else []:
            pos, quat = origin(g)
            geom = self.geometry(g)
            group = g.get("group", "1")
            material = g.get("material")
            if group != "3":  # group 3 is collision-only in the source
                mat = ""
                if material:
                    self.used_materials.add(material)
                    mat = f'<material name="{material}"/>'
                parts.append(f"  <visual>{origin_xml(pos, quat)}<geometry>{geom}</geometry>{mat}</visual>")
            contype = g.get("contype", "1" if collide_class else "0")
            if group == "3" or (contype != "0" and g.get("conaffinity") != "0"):
                parts.append(f"  <collision>{origin_xml(pos, quat)}<geometry>{geom}</geometry></collision>")
        parts.append("</link>")
        self.links.append("\n".join(parts))

    def joint(self, name, kind, parent, child, pos, quat, axis=(0, 0, 1), lo=None, hi=None,
              effort=1000.0, velocity=2.0, damping=0.0):
        s = (f'<joint name="{name}" type="{kind}">{origin_xml(pos, quat)}'
             f'<parent link="{parent}"/><child link="{child}"/>')
        if kind != "fixed":
            s += f'<axis xyz="{fmt(axis)}"/>'
        if kind in ("revolute", "prismatic"):
            s += f'<limit lower="{lo:.9g}" upper="{hi:.9g}" effort="{effort:.9g}" velocity="{velocity:.9g}"/>'
        elif kind == "continuous":
            s += f'<limit effort="{effort:.9g}" velocity="{velocity:.9g}"/>'
        if kind != "fixed" and damping:
            s += f'<dynamics damping="{damping:.9g}"/>'
        self.joints.append(s + "</joint>")

    def body_tree(self, body, parent, efforts, inherited_class=False):
        """body's link and the joint that hangs it off parent, then its children."""
        name = body.get("name")
        collide = inherited_class or body.get("childclass") == "arm"
        pos, quat = origin(body)
        joints = body.findall("joint")
        if len(joints) > 1:
            raise ValueError(f"{name}: more than one joint")
        if joints:
            j = joints[0]
            kind = {"hinge": "revolute", "slide": "prismatic"}[j.get("type", "hinge")]
            rng = vec(j, "range", None)
            axis = vec(j, "axis", (0.0, 0.0, 1.0))
            if rng is None:
                kind = "continuous" if kind == "revolute" else kind
            jname = j.get("name")
            self.joint(jname, kind, parent, name, pos, quat, axis,
                       rng[0] if rng else None, rng[1] if rng else None,
                       effort=efforts.get(jname, 100.0),
                       velocity=0.5 if kind == "prismatic" else 2.0,
                       damping=float(j.get("damping", 0)))
        else:
            self.joint(f"{name}_fixed", "fixed", parent, name, pos, quat)
        self.link(name, body, collide)
        for child in body.findall("body"):
            self.body_tree(child, name, efforts, collide)

    def write(self, path):
        mats = []
        for m in sorted(self.used_materials):
            rgba = self.materials.get(m, (1, 1, 1, 1))
            mats.append(f'<material name="{m}"><color rgba="{fmt(rgba)}"/></material>')
        body = "\n".join(mats + self.links + self.joints)
        Path(path).write_text(
            '<?xml version="1.0"?>\n'
            "<!-- Generated by make_urdf.py from mujoco_menagerie pal_tiago_dual "
            "(Apache-2.0, PAL Robotics); regenerate rather than edit. -->\n"
            f'<robot name="tiago">\n{body}\n</robot>\n'
        )


def efforts_of(root):
    out = {}
    for a in root.iter("general"):
        if a.get("joint") and a.get("forcerange"):
            out[a.get("joint")] = max(abs(float(v)) for v in a.get("forcerange").split())
    return out


def main(src):
    src = Path(src)
    base = ET.parse(src / "tiago_base.xml").getroot()
    upper = ET.parse(src / "tiago_upper.xml").getroot()
    meshes = bake_meshes(src, [base, upper], HERE / "meshes")
    materials = {}
    for root in (base, upper):
        for m in root.find("asset").findall("material"):
            materials[m.get("name")] = vec(m, "rgba", (1.0, 1.0, 1.0, 1.0))
    efforts = efforts_of(base) | efforts_of(upper)
    for joint in efforts:
        if joint.startswith("arm_"):
            efforts[joint] = max(efforts[joint], ARM_EFFORT_FLOOR_NM)
    # The source drives each gripper's two fingers with one actuator on one finger joint (an equality couples
    # the other). Here each finger joint has its own drive, so both get that actuator's force: left at the
    # default (100 N against the left's 10.4 N); the two should match.
    for side in ("left", "right"):
        efforts[f"gripper_{side}_right_finger_joint"] = efforts[f"gripper_{side}_left_finger_joint"]
    w = Writer(meshes, materials)
    ident = (1.0, 0.0, 0.0, 0.0)
    zero = (0.0, 0.0, 0.0)

    # Planar drive: a world-fixed root, then x, y and yaw joints to base_link
    # (the module's planar_joints base drives them, as for RidgebackFranka).
    for link in ("odom", "base_x_link", "base_y_link"):
        w.link(link, None, False)
    w.joint("base_x_joint", "prismatic", "odom", "base_x_link", zero, ident, (1, 0, 0),
            -PLANAR_LIMIT_M, PLANAR_LIMIT_M, effort=10000.0, velocity=2.0)
    w.joint("base_y_joint", "prismatic", "base_x_link", "base_y_link", zero, ident, (0, 1, 0),
            -PLANAR_LIMIT_M, PLANAR_LIMIT_M, effort=10000.0, velocity=2.0)

    base_link = base.find("worldbody/body")
    # revolute +-2 pi rather than continuous, as ridgeback_planar.urdf: the
    # planner needs finite limits
    w.joint("base_yaw_joint", "revolute", "base_y_link", "base_link", zero, ident, (0, 0, 1),
            -2 * math.pi, 2 * math.pi, effort=10000.0, velocity=2.0)
    # The base rides its planar joints, so nothing of it touches the floor:
    # wheels are visual and fixed, and the chassis collides as a box above them.
    w.link("base_link", base_link, False)
    w.links[-1] = w.links[-1].replace(
        "</link>",
        '  <collision><origin xyz="0 0 0.2" rpy="0 0 0"/><geometry><box size="0.6 0.5 0.18"/></geometry></collision>\n</link>',
    )
    for wheel in base_link.findall("body"):
        pos, quat = origin(wheel)
        for g in wheel.findall("geom"):
            if g.get("group") == "3":
                wheel.remove(g)
        w.joint(f"{wheel.get('name')}_fixed", "fixed", "base_link", wheel.get("name"), pos, quat)
        w.link(wheel.get("name"), wheel, False)
        w.links[-1] = w.links[-1].replace("<collision>", "<!--").replace("</collision>", "-->")

    # The upper body: viam-mujoco-sim turned it +90 deg about z so +Y is
    # forward; turn it back so the robot is +X forward like base_link.
    # The rotation goes into the torso's geoms and children, so torso_fixed's
    # axes are base_link's (the torso arm's kinematics start there).
    torso = upper.find("worldbody/body")
    turn = (math.cos(-math.pi / 4), 0.0, 0.0, math.sin(-math.pi / 4))
    for el in torso.findall("geom") + torso.findall("body"):
        (x, y, z), quat = origin(el)
        c, s_ = math.cos(-math.pi / 2), math.sin(-math.pi / 2)
        el.set("pos", fmt((c * x - s_ * y, s_ * x + c * y, z)))
        el.set("quat", fmt(quat_mul(turn, quat)))
    w.joint("torso_fixed_joint", "fixed", "base_link", "torso_fixed", zero, ident)
    w.link("torso_fixed", torso, False)
    for child in torso.findall("body"):
        w.body_tree(child, "torso_fixed", efforts)
    # The torso's meshes are visual only in the source; collide as viam-mujoco-sim's planning boxes do (its
    # tiago_torso_kinematics.json, in these axes): the column on torso_fixed from just above the base, and
    # the shell on torso_lift_link narrowed side to side (+-106 mm) to clear the arms' shoulders at +-190 mm.
    # A box fitted to the shell mesh takes in the shoulders, and every plan fails on arm_left_2 vs the torso.
    for link, size, xyz in (("torso_fixed", (0.180, 0.200, 0.352), (-0.062, 0.0, 0.6452)),
                            ("torso_lift_link", (0.401, 0.212, 0.464), (0.03855, 0.0, -0.229))):
        i = next(k for k, text in enumerate(w.links) if text.startswith(f'<link name="{link}">'))
        w.links[i] = w.links[i].replace(
            "</link>",
            f'  <collision><origin xyz="{fmt(xyz)}" rpy="0 0 0"/><geometry><box size="{fmt(size)}"/></geometry></collision>\n</link>',
        )
    w.write(HERE / "tiago.urdf")
    print(f"wrote {HERE / 'tiago.urdf'}: {len(w.links)} links, {len(w.joints)} joints, {len(meshes)} meshes")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
