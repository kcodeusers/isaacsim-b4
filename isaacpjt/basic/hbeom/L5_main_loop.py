"""[L5 예제] 메인 루프와 Play / Pause / Stop

큐브가 1 m 에서 떨어지다가 시작 높이보다 0.15 m 내려가면 다시 시작 위치로 올린다 (반복).
    Pause -> Play : 멈춘 자리에서 이어서 떨어짐, drop_count 계속 증가
    Stop  -> Play : world.reset() + 내 변수 초기화 -> 1 m 에서 다시, count·시간 0 부터

실행: isaac_python L5_main_loop.py
"""
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

START = np.array([0.0, 0.0, 1.0])
DROP = 0.15  # 시작 높이보다 이만큼 내려가면 다시 올림

cube = world.scene.add(DynamicCuboid(prim_path="/World/Cube", name="cube", position=START,
                                     scale=np.array([0.1, 0.1, 0.1]), size=1.0, color=np.array([0.0, 0.4, 1.0])))
world.reset()

drop_count = 0  # 내 변수: world.reset() 이 되돌려 주지 않는다
reset_needed = False

while simulation_app.is_running():
    world.step(render=True)

    # 1. Stop 감지: 표시만 해 둔다 (멈춘 동안은 물리 데이터가 없음)
    if world.is_stopped() and not reset_needed:
        reset_needed = True
        print("Stop: 다음 Play 때 처음부터 다시 시작", flush=True)

    # 2. 다시 Play: 장면 reset + 내 변수 초기화
    if world.is_playing():
        if reset_needed:
            world.reset()
            drop_count = 0
            reset_needed = False
            print("reset 완료: 1 m 에서 다시, count·시간 0 부터", flush=True)

        # 3. 평소 동작
        pos, _ = cube.get_world_pose()
        if pos[2] < START[2] - DROP:
            drop_count += 1
            print(f"drop_count {drop_count:3d} | 시각 {world.current_time:6.2f} s", flush=True)
            cube.set_world_pose(position=START)
            cube.set_linear_velocity(np.zeros(3))  # 위치만 바꾸면 속도가 남아 점점 빨리 떨어짐

simulation_app.close()
