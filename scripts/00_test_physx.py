"""PhysX 동작 확인: 상자를 떨어뜨려 바닥(z≈0.05)에 멈추는지 확인.

사용법 (Isaac Sim 폴더에서):
    ./python.sh <repo>/scripts/00_test_physx.py gpu
    ./python.sh <repo>/scripts/00_test_physx.py cpu
"""
import sys

MODE = sys.argv[1] if len(sys.argv) > 1 else "gpu"

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import torch
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid

if MODE == "gpu":
    world = World(backend="torch", device="cuda:0")
    pos = torch.tensor([0.0, 0.0, 1.0], device="cuda:0")
else:
    import numpy as np

    world = World()
    pos = np.array([0.0, 0.0, 1.0])

print(f"=== MODE {MODE} ===", flush=True)
world.scene.add_default_ground_plane()
cube = world.scene.add(DynamicCuboid(prim_path="/World/Cube", name="cube", position=pos, size=0.1))
world.reset()
for i in range(200):
    world.step(render=False)
    if i % 50 == 0:
        print(f"step {i:3d}  z = {float(cube.get_world_pose()[0][2]):.3f}", flush=True)
print("FINAL z =", float(cube.get_world_pose()[0][2]), "(정상이면 약 0.05)", flush=True)
app.close()
