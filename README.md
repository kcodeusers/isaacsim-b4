# FabFlow-Twin

<div>

200mm 반도체 팹 물류 디지털 트윈 **FabFlow-Twin** 프로젝트 입니다.<br/>
모바일 매니퓰레이터 2대가 공정 장비 3대 사이에서 SMIF Pod를 나르고, 통합 스케줄러가 장비가 빌 시점을 예측해 로봇을 미리 출발시키는 **예측 배차 물류** 시스템을 Isaac Sim에서 사전 검증합니다.

</div>

<br/>

## SKILLS

![NVIDIA Isaac Sim](https://img.shields.io/badge/Isaac_Sim_5.1-76B900?style=flat-square&logo=nvidia&logoColor=white)
![OpenUSD](https://img.shields.io/badge/OpenUSD-76B900?style=flat-square&logo=nvidia&logoColor=white)
![PhysX](https://img.shields.io/badge/PhysX_5-76B900?style=flat-square&logo=nvidia&logoColor=white)
![ROS2 Jazzy](https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white)
![Doosan Robotics](https://img.shields.io/badge/Doosan_Robotics-0055A4?style=flat-square&logoColor=white)
![Doosan M0609](https://img.shields.io/badge/Doosan_M0609-0055A4?style=flat-square&logoColor=white)
![OnRobot RG2](https://img.shields.io/badge/OnRobot_RG2-333333?style=flat-square)
![Nova Carter](https://img.shields.io/badge/Nova_Carter-76B900?style=flat-square&logo=nvidia&logoColor=white)
![RealSense](https://img.shields.io/badge/RealSense_D455-0071C5?style=flat-square)
![YOLO11](https://img.shields.io/badge/YOLO11-111F68?style=flat-square&logo=ultralytics&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![Ubuntu](https://img.shields.io/badge/Ubuntu-E95420?style=flat-square&logo=ubuntu&logoColor=white)

<br/>

## 🏭 프로젝트 소개

```
- 스토커에서 출발한 SMIF Pod가 공정 장비 3대를 차례로 거쳐 출하 버퍼에 쌓이기까지 전 과정을 재현합니다.
- 모바일 매니퓰레이터 2대(Nova Carter + M0609 + RG2)가 Pod를 운반하고 로드포트에 적재·회수합니다.
- 통합 스케줄러가 장비의 남은 처리 시간으로 빈 시점을 예측해 로봇을 미리 출발시킵니다.
- 같은 조건에서 요청 후 출발(A안)과 예측 출발(B안)을 반복 비교해 처리량·장비 공회전을 검증합니다.
```

- **기간**: 2026.12.__ ~ 2026.12.__
- **목표**:
  1. 스토커 → Tool 1 → Tool 2(병목) → Tool 3 → 출하 버퍼까지 무인 물류를 디지털 트윈으로 재현
  2. 예측 배차(B안)가 요청 배차(A안) 대비 **처리량(WPH) 10% 이상 향상, 장비 공회전 절반 이하**인지 검증
  3. 로봇 2대 충돌 0건, 핸드오프 오류 0건, Pod 적재 오차 ±2 mm
  4. 장비 정지·로봇 고장·운반 지연 상황에서도 라인이 멈추지 않는지 시나리오 검증
  5. 손목 카메라(RealSense D455) 비전으로 Pod 위치·ID 확인과 적재 위치 보정

<br/>

### ✨ 핵심 기술 포인트

| 포인트 | 내용 |
|---|---|
| ⏱️ 예측 배차 | 장비가 "가져가라"고 요청한 뒤 출발하지 않고, (빈 시점 − 이동 시간 − 여유)에 로봇을 미리 출발시켜 처리가 끝나는 순간 교환한다. |
| 🔁 교환 작업 | 한 번 방문에 "새 Pod 놓기 + 완료 Pod 회수"를 묶어 빈 주행을 줄이고, 병목 장비(Tool 2)가 쉬지 않도록 우선 배정한다. |
| 🤝 핸드오프 인터록 | SEMI E84를 단순화해 로봇 DOCKED · 포트 READY · 비전 위치 확인이 모두 맞을 때만 놓기·집기를 한다. |
| 📐 실제 치수 디지털 트윈 | Entegris A200 Pod, Fortrend PLM-200W 로드포트, Evatec CLUSTERLINE 200 장비를 데이터시트 치수로 USD 모델링하고 키네마틱 핀 3점 지지까지 물리로 재현한다. |
| 🧪 같은 시드 A/B 비교 | 설정 하나로 A안/B안을 바꾸고 같은 시드로 반복 실행해, 실제 라인에서는 할 수 없는 동일 조건 비교를 한다. |

<br/>

### 작업 구역 구성
- **로봇**: 모바일 매니퓰레이터 2대 — NVIDIA Nova Carter + Doosan M0609 + OnRobot RG2 (RealSense D455 손목 카메라)
- **공정 장비**: 3대 — Evatec CLUSTERLINE 200 (3.2 × 3.8 m), 처리 시간 4분 / **6분(병목)** / 3분, 내부 처리는 타이머·상태 신호
- **로드포트**: 장비당 1개 — Fortrend PLM-200W (431 × 421 × 770 mm), 투입·배출 겸용
- **SMIF Pod**: 8개 — Entegris A200 (282 × 292 × 279 mm), 웨이퍼 25장 단위
- **보관**: 스토커 · 출하 버퍼 각 8칸 (선반형)
- **통로**: 순환 통로 + 좁은 구간 S2 (한 번에 1대, 예약)

<div align="center">

<img src="assets/images/layout_overview.png" width="700"/>

</div>

<br/>
<br/>

## 🧊 주요 기능

| 기능 | 설명 |
|---|---|
| 📡 상태 수집 | 장비 3대 · 로봇 2대 · 선반 · 통로 상태를 0.5초 이하 주기로 수집 |
| ⏱️ 빈 시점 예측 | 장비 남은 처리 시간으로 각 로드포트가 비고 다시 채워져야 할 시점 계산 |
| 🚚 예측 배차 (B안) | 교환 시점 − 이동 시간에 맞춰 AMR #1 · #2에 미리 출발 지시 |
| 📞 요청 배차 (A안) | 장비가 UNLOAD_READY를 보낸 뒤 가장 가까운 빈 로봇 출발 (비교 기준) |
| 🎯 병목 우선 | 병목 장비(Tool 2)가 쉬지 않도록 공급·회수를 우선 배정 |
| 🚦 통로 예약 | 좁은 구간은 한 번에 한 대만, 겹치면 우선순위가 낮은 로봇이 대기점에서 대기 |
| 🦾 픽업 · 적재 | RG2로 Pod 윗면 AK 손잡이를 잡아 데크 · 선반 · 로드포트의 키네마틱 핀 위에 놓기 |
| 👁️ 비전 확인 | 스토커 칸별 Pod 유무 · ID · 손잡이 3D 위치 확인, 로드포트 적재 전후 위치 확인 |
| 📊 KPI 기록 | WPH, 장비별 공회전, 병목 가동률, 리드타임, 로봇 가동률, 빈 주행 거리를 CSV로 저장 |
| 🎮 관제 화면 | 장비 상태(색), 로봇 위치 · 작업, 예정 작업, KPI를 한 화면에 표시 |

<br/>
<br/>

## 🚨 예외 처리

| 상황 | 처리 |
|---|---|
| 장비 정지 (DOWN) | 그 장비로 가는 공급을 멈추고 Pod를 스토커에 대기시킨 뒤, 복구되면 다시 배정 |
| 로봇 고장 (FAULT) | 남은 로봇 1대에 작업을 다시 배정하고 처리량 하락 폭을 기록 |
| 운반 지연 | 이동 시간이 늘어나도 B안이 미리 출발해 공회전을 막는지 확인 |
| 인터록 미충족 | DOCKED · READY · 비전 확인 중 하나라도 없으면 놓기·집기를 하지 않고 대기 |
| 비전 이상 | Pod 삐뚤어짐 · 문 열림 · 위치 오차 ±2 mm 초과 시 집기를 멈추고 알람 |
| 통로 교착 | 구간 예약으로 한 번에 한 대만 진입, 교착이 생기지 않게 대기점 지정 |

<br/>

### 장비 · 로드포트 상태 흐름

```
Tool    : IDLE ──Pod 투입──▶ PROCESSING(남은 시간) ──처리 완료──▶ DONE ──회수──▶ IDLE
          (어느 상태에서든) ──고장──▶ DOWN ──복구──▶ IDLE
LoadPort: EMPTY ──▶ LOAD_READY(놓아도 됨) ──적재──▶ OCCUPIED ──처리 완료──▶ UNLOAD_READY(가져가도 됨) ──회수──▶ EMPTY
AMR     : IDLE ─▶ MOVING ─▶ (WAITING: 통로 대기) ─▶ DOCKED ─▶ PICKING / PLACING ─▶ IDLE   (이상 시 FAULT)
```

<br/>
<br/>

## 🧩 시스템 구조

```
 [GPU PC A: Isaac Sim]                         [GPU PC B: 비전]
  장비 3대 · 로드포트 · Pod 8개                   손목 D455 rgb + depth
  AMR #1 · #2 (Nova Carter + M0609 + RG2)  ──▶   Pod 위치 · ID · 이상 · 적재 오차
        │  ▲                                           │
        │  │ ROS2 토픽 (상태)  /  서비스 · 액션 (명령)     │
        ▼  │                                           ▼
 [개인 PC: 통합 스케줄러] ◀────────────────────────────────┘
  상태 수집 → 빈 시점 예측 → 배차(A/B) → 통로 예약 → 핸드오프 인터록
  좌표 변환(카메라 → world → 로봇 base) · KPI CSV · 관제 대시보드
```

| 폴더 | 내용 | 실행 |
|---|---|---|
| `isaacpjt/` | Isaac Sim 장면 · 에셋 USD · 시뮬레이션 스크립트 | `isaac_python 파일.py` |
| `src/manipulator_ctrl` | M0609 + RG2 픽업 · 적재 동작 | `ros2 run` |
| `src/amr_ctrl` | Nova Carter 주행 · 도킹 | `ros2 run` |

<details>
<summary>📦 디렉터리 구성 펼쳐보기</summary>

```
cobot3_ws/                  ← 저장소 루트
├── src/                    ROS2 패키지 (colcon build, ros2 run)
│   ├── m0609/              이론 기간: 개인 폴더
│   ├── manipulator_ctrl/   프로젝트 기간: 매니퓰레이터 제어
│   └── amr_ctrl/           프로젝트 기간: AMR 제어
├── isaacpjt/               Isaac Sim 스크립트 (빌드 안 함, isaac_python)
│   ├── M0609/robot/        M0609 + RG2 + D455 조립 USD
│   └── basic/              이론 기간: 개인 폴더 (lsj, hoyeon, hbeom)
├── docs/                   팀 규칙 문서
└── build/ install/ log/    (.gitignore 로 제외)
```

</details>

<br/>
<br/>

## 🚀 시작하기

### 요구 사항
| 항목 | 버전 |
|---|---|
| Ubuntu | 24.04 |
| NVIDIA 드라이버 | 580.196.07 (고정) |
| Isaac Sim | 5.1.0 (`~/isaacsim`) |
| ROS 2 | Jazzy |
| Python | ROS 3.12 / Isaac 내장 3.11 |
| ROS_DOMAIN_ID | 150 |
| RMW | rmw_fastrtps_cpp |

### 터미널 사용 규칙
- ROS 터미널: `ros_set` → `ros2 run ...`
- Isaac 터미널: `isaac_ros` → `isaac` 또는 `isaac_python 파일.py`
- 한 터미널에 ROS와 Isaac을 같이 쓰지 않는다 (Python 3.12 / 3.11 충돌).

### 실행
```bash
cd ~/cobot3_ws
colcon build && source install/setup.bash
# Isaac 터미널
isaac_python isaacpjt/파일.py
```

### 작업 흐름
```bash
cd ~/cobot3_ws
git pull origin main --rebase
# 내 폴더에서 작업
git add 경로
git commit -m "타입: 내용"
git pull origin main --rebase
git push
```
- `build/`, `install/`, `log/` 는 절대 커밋하지 않는다 (`.gitignore` 로 제외됨, add 전 `git status` 확인).
- 자세한 규칙: [docs/git-규칙.md](docs/git-규칙.md), [docs/한글_깃허브_규칙.md](docs/한글_깃허브_규칙.md), [docs/포트폴리오_규칙.md](docs/포트폴리오_규칙.md)

<br/>
<br/>

## 📋 남은 일

- [ ] AMR 위 M0609 차체 고정, AMR 데크(Pod 2칸)
- [ ] RG2로 Pod(약 4.8 kg) 파지 가능 여부 확인
- [ ] 장비 · 로드포트 상태 머신, 상태등
- [ ] 통합 스케줄러 A안 / B안, KPI CSV
- [ ] 손목 비전 Pod 인식 · 적재 오차 보정
- [ ] 시나리오 S1 ~ S6 반복 실험

<br/>
<br/>

## 🤝 팀원 소개

| 이름 | 역할 | 주요 업무 |
|---|---|---|
| lsj | | |
| hoyeon | | |
| [최희범](https://github.com/kcodeusers) | | |
| | | |

<br/>

<div align="center">

**⭐ 감사합니다!**

</div>
