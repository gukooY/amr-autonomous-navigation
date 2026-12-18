# AMR Autonomous Navigation — 서버실 자산실사 로봇 주행 SW

서버실 랙 사이를 스스로 주행해 지정된 랙 앞에 정렬하고, 작업이 끝나면 충전기로 돌아오는 자산실사 AMR의 **SLAM·내비게이션·주행 제어 소프트웨어**입니다. 한양대학교 ERICA 로봇공학과 캡스톤디자인 팀 프로젝트에서 제가 맡은 주행 파트입니다.

`ROS 2 Humble` `Nav2` `Cartographer` `RPLiDAR S2` `Python` `OpenCV`

## 내 역할

팀 프로젝트에서 **주행 SW 전체(이 저장소의 `cap_bot` 패키지)** 를 담당했습니다.

| 이 저장소에 포함 (본인 작업) | 포함하지 않음 (팀원 작업) |
| --- | --- |
| LiDAR 실행·스캔 필터, TF, Cartographer SLAM | STM32 펌웨어 (모터 제어·IMU·EKF) |
| SLAM 맵 직선화 후처리 (`straighten_map.py`) | PC ↔ STM32 시리얼 브리지 `stm32_bridge` |
| Nav2 구성·튜닝 (플래너·컨트롤러·코스트맵·AMCL) | |
| 자율주행 통합 노드 `drive_node` (랙 도킹·충전기 복귀) | |
| 코스트맵 자동 정리 노드, 회전 보정 도구 | |

모터 쪽은 STM32 보드가 바퀴 제어와 오도메트리 계산을 맡고, `stm32_bridge` 노드가 ROS 2와 STM32 사이를 시리얼로 중계합니다. 이 저장소는 `/cmd_vel`을 보내고, 모터 쪽은 `/odom`과 `odom → base_link` TF를 돌려줍니다. launch 파일이 `stm32_bridge`를 실행하므로, 이 저장소만으로는 실제 로봇이 움직이지 않습니다.

## 시스템 구성

```mermaid
flowchart LR
    L[RPLiDAR S2] -->|/scan_raw| F[laser_filters<br/>사각지대·근거리 제거]
    F -->|/scan| C[Cartographer<br/>SLAM]
    F -->|/scan| A[AMCL<br/>위치 추정]
    C -->|map| M[(SLAM 맵)]
    M -->|straighten_map.py| R[(보정 맵)]
    M -->|/map| A
    R -->|/map_rectified| G[Global Costmap<br/>SmacPlanner2D]
    G --> P[Regulated Pure Pursuit<br/>+ Velocity Smoother]
    T[작업 명령<br/>/robot/task_info] --> D[drive_node<br/>상태 기계]
    D -->|NavigateToPose<br/>ComputePathToPose| G
    D -->|/cmd_vel 직접 제어<br/>도킹·정렬| MOT
    P -->|/cmd_vel| MOT[stm32_bridge + STM32<br/>팀원 작업]
    MOT -->|/odom, TF| A
```

TF 트리는 `map → odom → base_link → laser_frame`입니다. 실제 로봇에서 뽑은 TF 트리는 [docs/tf_frames.pdf](docs/tf_frames.pdf)에 있습니다.

## 주요 구현

### 1. LiDAR SLAM (Cartographer)
- 로봇 기둥이 LiDAR를 가리는 4개 구간(±38°~52°, ±127°~145°)과 0.36 m 이내 반사를 `laser_filters`로 제거했습니다 (`config/scan_filter.yaml`).
- 오도메트리가 미끄러져도 스캔끼리 맞추도록 online correlative scan matching을 켜고, RPLiDAR S2의 고밀도 점을 voxel filter로 솎았습니다 (`config/cartographer.lua`).

### 2. 이중 맵 구조 — 통로 중앙 주행
SLAM 맵은 벽이 울퉁불퉁해서, 글로벌 플래너가 통로 한쪽으로 치우치거나 지그재그 경로를 만들었습니다. 그래서 맵을 두 개로 나눴습니다.
- **원본 맵 → AMCL:** 실제 스캔과 맞춰야 하므로 그대로 사용합니다.
- **보정 맵 → 글로벌 코스트맵:** `straighten_map.py`가 벽과 랙을 직사각형으로 맞춰 다시 그립니다. 양쪽 벽의 inflation이 통로 중앙에서 만나서 플래너가 자연스럽게 중앙 경로를 고릅니다.
- `straighten_map.py`는 테스트 서버실 구조(직사각형 방 안에 직사각형 랙 열이 놓인 형태)를 전제로 벽과 랙을 검출합니다. 이 서버실 전용 후처리라, 구조가 다른 공간에는 그대로 쓸 수 없습니다.

![SLAM 맵과 보정 맵](docs/map_rectify.png)

### 3. 푹신한 바닥재 대응 — 오도메트리를 덜 믿는 위치 추정
테스트 서버실 바닥재가 푹신한 편이라, 실제 로봇을 돌리면 바퀴와 바닥 사이 마찰 때문에 오도메트리가 크게 틀어졌습니다. 그래서 바퀴 오도메트리보다 LiDAR 매칭을 더 믿도록 위치 추정 설정을 강하게 잡았습니다.
- **AMCL 오도메트리 노이즈 계수:** 기본값 0.2를 `alpha1` 0.8, `alpha2` 0.4, `alpha3` 0.3, `alpha4` 0.8로 올렸습니다. 회전할 때 생기는 오차(`alpha1`, `alpha4`)를 특히 크게 잡았습니다.
- **AMCL 파티클·업데이트:** 파티클 수를 최소 1,000 · 최대 12,000(기본 500 · 2,000)으로 늘리고, 5 cm · 0.1 rad만 움직여도 위치를 다시 추정하게 했습니다(기본 25 cm · 0.2 rad).
- **Cartographer:** 스캔 매칭 비중을 높이고 오도메트리 의존도를 낮췄으며, 오도메트리 오차를 감안해 스캔 매칭 검색 범위를 넓혔습니다.

### 4. Nav2 구성
- 기본 조합(NavFn + DWB)은 최단 거리를 우선해 코너를 바짝 돌고 경로를 이탈하는 경향이 있어, **SmacPlanner2D + Regulated Pure Pursuit**로 바꿨습니다.
- 차동 구동 로봇에 맞게 `min_y_velocity_threshold`를 0.5에서 0.001로 고쳤습니다.
- 출발할 때의 큰 방향 차이는 Nav2에 넘기기 전에 `drive_node`가 제자리에서 먼저 돌립니다(아래 5번).
- RealSense 뎁스 카메라로 LiDAR 높이 아래의 낮은 장애물을 코스트맵에 넣는 구성도 시도했지만, 최종 주행에는 LiDAR만 사용합니다.
- `costmap_cleaner.py`가 10초마다 코스트맵을 비워, 지나간 사람 같은 잔상이 경로를 막지 않게 했습니다.

### 5. 자율주행 통합 노드 `drive_node` (`scripts/drive_node.py`)
상위 시스템에서 랙 번호를 받으면 아래 순서로 주행합니다.

1. **진입로 선택:** 현재 위치에서 가까운 통로 입구(좌/우)를 고릅니다. 계획 경로가 직선거리보다 2 m 이상 길면 장애물로 판단하고 반대편 입구로 바꿉니다.
2. **사전 회전:** 경로 앞 1 m 지점과 로봇 방향이 8.6° 넘게 다르면 Nav2 주행 전에 제자리에서 PD로 먼저 회전합니다.
3. **주행 중 감시:** Nav2 주행 중 방향이 경로와 70° 넘게 어긋나면 주행을 멈추고 다시 회전시킵니다.
4. **랙 앞 정렬:** 입구에서 방향을 맞춘 뒤, 통로를 따라 PID(전진 거리·횡방향 오차·방향)로 랙 앞까지 이동하고 제자리에서 각도를 맞춥니다.
5. **스캐너 미세 정렬:** 스캐너 쪽 노드가 보내는 정렬 신호(1~5)에 따라 0.5초 주기로 조금씩 움직여 최종 위치를 맞춥니다.
6. **충전기 복귀:** 대기 지점에서 방향 정렬 → Y축 PD 진입 → 1초 직진으로 충전기에 도킹합니다.

공통 안전 기능으로, LiDAR 전방·후방 최소 거리가 기준보다 가까우면 멈추고 일정 시간 넘게 막히면 ERROR 상태로 대기합니다. 수동 조작이 들어오거나 비상정지가 오면 자율주행을 즉시 취소합니다.

## 트러블슈팅

| 문제 | 원인 | 해결 |
| --- | --- | --- |
| 회전하면 SLAM 맵이 깨짐 | 로봇이 돌 때 스캔 점도 같은 방향으로 돌아감(LiDAR 데이터 회전 방향 반대). 스캔 타임스탬프도 처리 완료 시점으로 찍혀 오도메트리와 어긋남 | LiDAR 회전 방향 반전, 타임스탬프를 스캔 시작 시점으로 보정(당시 사용한 YDLidar 드라이버), online correlative scan matching 활성화 |
| 통로에서 한쪽 벽에 붙거나 지그재그 주행 | 울퉁불퉁한 SLAM 맵 + 최단 거리 우선 플래너 | 맵 직선화 + 이중 맵 구조, SmacPlanner2D + RPP로 교체, 글로벌 inflation을 통로 폭에 맞춤 |
| 주행 시작 시 크게 휘청이며 회전 | 출발 방향과 경로 방향 차이를 컨트롤러가 주행하면서 보정 | `drive_node`에서 사전 회전 후 Nav2에 넘김 |
| 랙 앞 최종 정렬이 부정확함 | 초기 버전은 AprilTag 인식 포즈로 정렬했으나, 태그로 얻은 위치·각도가 정렬에 쓰기에는 너무 부정확했음 | AprilTag를 빼고, 맵 좌표 기반 PID 2단계 정렬(통로 주행 → 제자리 각도 정렬)과 스캐너 신호 기반 미세 정렬로 교체 |
| 실제 서버실에서 위치 추정이 계속 틀어짐 | 푹신한 바닥재 때문에 바퀴와 바닥 사이 마찰이 생겨 오도메트리가 깨짐 | AMCL 오도메트리 노이즈 계수·파티클 수를 크게 올리고, Cartographer의 스캔 매칭 비중을 높임 (주요 구현 3번) |
| 정지 중 지나간 사람이 장애물로 남음 | 센서가 다시 비추지 않으면 코스트맵이 지워지지 않음 | 10초 주기 코스트맵 정리 노드 추가 |

## 실행 방법

```bash
# 의존 패키지
sudo apt install ros-humble-cartographer ros-humble-cartographer-ros \
                 ros-humble-nav2-bringup ros-humble-nav2-map-server ros-humble-laser-filters
pip install opencv-python-headless numpy pyyaml

# 워크스페이스
mkdir -p ~/cap_ws/src && cd ~/cap_ws/src
git clone https://github.com/gukooY/amr-autonomous-navigation.git
git clone https://github.com/Slamtec/rplidar_ros.git -b ros2
# + 모터 드라이버 패키지 (팀원 작업, 미포함)
cd ~/cap_ws && colcon build --symlink-install && source install/setup.bash

# 1) SLAM으로 맵 만들기
ros2 launch cap_bot slam.launch.py
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map

# 2) 맵 직선화
python3 ~/cap_ws/src/amr-autonomous-navigation/cap_bot/scripts/straighten_map.py \
    ~/maps/my_map.yaml ~/maps/my_map_rectified

# 3) 내비게이션
ros2 launch cap_bot navigation.launch.py map:=$HOME/maps/my_map.yaml
```

## 디렉터리 구조

```
cap_bot/
├── config/       cartographer.lua, nav2_params.yaml, scan_filter.yaml
├── launch/       rplidar / slam / navigation
├── scripts/      drive_node.py, straighten_map.py, costmap_cleaner.py
├── maps/         서버실 맵 (원본·보정)
└── rviz/
tools/check_yaw.py   제자리 360° 회전 후 yaw 오차로 wheel_base 보정값 계산
docs/                TF 트리, 맵 비교 이미지
```
