from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})   # 1. 앱 시작

from isaacsim.core.api import World                   # 2. 앱을 켠 뒤 import
world = World()
print("World 생성 성공")

frame = 0
while simulation_app.is_running():                    # 3. 메인 루프
    simulation_app.update()
    frame += 1
    if frame % 60 == 0:
        print(f"{frame} 프레임")
    if frame >= 300:
        print("300 프레임이 지나 종료합니다")
        break

simulation_app.close()