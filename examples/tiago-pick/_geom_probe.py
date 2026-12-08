"""Bounds of the left gripper's served geometry, in its own frame (grasp point at 0, +z out of the fingers)."""
import asyncio, sys
from pathlib import Path
import numpy as np
from viam.components.gripper import Gripper
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import connect, parser  # noqa: E402

def ply_vertices(data: bytes) -> np.ndarray:
    head, _, body = data.partition(b"end_header\n")
    lines = head.decode().splitlines()
    n = next(int(l.split()[-1]) for l in lines if l.startswith("element vertex"))
    if "binary_little_endian" in head.decode():
        return np.frombuffer(body[: n * 12], dtype="<f4").reshape(n, 3)
    return np.array([[float(v) for v in l.split()[:3]] for l in body.decode().splitlines()[:n]])

async def main():
    args = parser(__doc__).parse_args()
    robot = await connect(args, need=("left-gripper",))
    try:
        gr = Gripper.from_robot(robot, "left-gripper")
        await gr.open()
        await asyncio.sleep(2)
        print("opened")
        for g in await gr.get_geometries():
            if g.HasField("mesh"):
                v = ply_vertices(g.mesh.mesh)
                print(f"{g.label}: {len(v)} verts, min {np.round(v.min(0) * 1000)} max {np.round(v.max(0) * 1000)} (x1000)")
            else:
                print(g)
    finally:
        await robot.close()
asyncio.run(main())
