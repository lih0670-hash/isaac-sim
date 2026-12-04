"""UR5 엔드이펙터를 목표 큐브에 따라가게 하는 IK 테스트 (Isaac Sim 5.1).

나중에 VR 컨트롤러 자세를 이 '목표 큐브' 자리에 넣으면 원격조작이 됩니다.

사용법 (Isaac Sim 폴더에서):
    # GUI: 빨간 큐브를 마우스로 드래그하면 로봇이 따라감
    ./python.sh <repo>/scripts/01_ur5_ik.py
    # 화면 없이 자동 검증: 목표가 원을 그리고, 추종 오차를 출력
    ./python.sh <repo>/scripts/01_ur5_ik.py --headless --circle --steps 600
"""
import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--circle", action="store_true", help="목표를 자동으로 원 궤적으로 움직임")
parser.add_argument("--steps", type=int, default=0, help="0이면 창을 닫을 때까지 실행")
parser.add_argument("--robot", default="UR5", help="Lula 설정 이름 (UR5, UR5e, UR10 ...)")
args = parser.parse_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": args.headless})

import numpy as np
import omni.client
from isaacsim.core.api import World
from isaacsim.core.api.objects import VisualCuboid
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.rotations import rot_matrix_to_quat
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.robot_motion.motion_generation import (
    ArticulationKinematicsSolver,
    LulaKinematicsSolver,
    interface_config_loader,
)
from isaacsim.storage.native import get_assets_root_path

# ---------- 1. 로봇 USD 찾기 ----------
assets_root = get_assets_root_path()
name = args.robot.lower()
candidates = [
    f"{assets_root}/Isaac/Robots/UniversalRobots/{name}/{name}.usd",
    f"{assets_root}/Isaac/Robots/{args.robot}/{name}.usd",
]
usd_path = next((p for p in candidates if omni.client.stat(p)[0] == omni.client.Result.OK), None)
if usd_path is None:
    raise RuntimeError(f"{args.robot} USD를 찾지 못함. 확인한 경로: {candidates}")
print("[ur5_ik] robot usd:", usd_path, flush=True)

# ---------- 2. 장면 구성 ----------
world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
add_reference_to_stage(usd_path=usd_path, prim_path="/World/robot")
robot = world.scene.add(SingleArticulation(prim_path="/World/robot", name="robot"))
target = world.scene.add(
    VisualCuboid(prim_path="/World/target", name="target", size=0.08, color=np.array([1.0, 0.0, 0.0]))
)
world.reset()

# 그리퍼가 아래를 향하는 기본 자세
home = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
if robot.num_dof >= 6:
    q0 = np.zeros(robot.num_dof)
    q0[:6] = home
    robot.set_joints_default_state(positions=q0)
    robot.set_joint_positions(q0)
print("[ur5_ik] dof names:", robot.dof_names, flush=True)

# ---------- 3. IK 솔버 (Lula) ----------
cfg = interface_config_loader.load_supported_lula_kinematics_solver_config(args.robot)
lula = LulaKinematicsSolver(**cfg)
frames = lula.get_all_frame_names()
ee_frame = next((f for f in ("tool0", "ee_link", "tool_link", "wrist_3_link") if f in frames), frames[-1])
print("[ur5_ik] end-effector frame:", ee_frame, flush=True)
ik = ArticulationKinematicsSolver(robot, lula, ee_frame)
controller = robot.get_articulation_controller()

# 시작 목표 = 현재 엔드이펙터 위치/자세 (자세를 추측하지 않기 위해 FK로 구함)
for _ in range(5):
    world.step(render=not args.headless)
ee_pos, ee_rot = ik.compute_end_effector_pose()
ee_quat = rot_matrix_to_quat(ee_rot)
center = ee_pos.copy()
if not args.headless and not args.circle:
    # 손목 안에 묻히지 않도록 큐브를 앞쪽·위로 10cm 띄워서 시작 → 로봇이 그쪽으로 이동
    ee_pos = ee_pos + np.array([0.10, 0.0, 0.10])
target.set_world_pose(ee_pos, ee_quat)
if not args.headless:
    # 시작하자마자 목표 큐브가 선택되도록 → 바로 화살표(기즈모)로 끌 수 있음
    import omni.usd

    omni.usd.get_context().get_selection().set_selected_prim_paths(["/World/target"], True)
    print("[ur5_ik] 빨간 큐브(/World/target)가 선택됨: 화살표를 끌면 로봇이 따라옵니다. (W키 = 이동 도구)", flush=True)
print(f"[ur5_ik] start ee pos = {np.round(ee_pos, 3)}", flush=True)

# ---------- 4. 루프 ----------
step, fails, errs = 0, 0, []
while app.is_running():
    if args.circle:
        t = step * world.get_physics_dt()
        p = center + np.array([0.0, 0.15 * np.sin(0.5 * t), 0.10 * (np.cos(0.5 * t) - 1.0)])
        target.set_world_pose(p, ee_quat)

    t_pos, t_quat = target.get_world_pose()
    action, ok = ik.compute_inverse_kinematics(target_position=t_pos, target_orientation=t_quat)
    if ok:
        controller.apply_action(action)
    else:
        fails += 1

    world.step(render=not args.headless)
    step += 1

    cur_pos, _ = ik.compute_end_effector_pose()
    errs.append(np.linalg.norm(cur_pos - t_pos))
    if step % 100 == 0:
        print(f"step {step:5d}  err = {errs[-1]*1000:6.1f} mm  ik_fail = {fails}", flush=True)
    if args.steps and step >= args.steps:
        break

if errs:
    tail = errs[len(errs) // 4 :]
    print(f"RESULT  mean err = {np.mean(tail)*1000:.1f} mm, max err = {np.max(tail)*1000:.1f} mm, ik_fail = {fails}/{step}", flush=True)
app.close()
