# DooB-E — Doosan Robot ROS2 Driver & Gazebo Simulation

[![license - apache 2.0](https://img.shields.io/:license-Apache%202.0-yellowgreen.svg)](https://opensource.org/licenses/Apache-2.0)
[![License](https://img.shields.io/badge/License-BSD%203--Clause-blue.svg)](https://opensource.org/licenses/BSD-3-Clause)

## 프로젝트 개요

**DooB-E(두비)** 는 음성 명령으로 산업 현장의 정리정돈, 불량품 분류, FOD 제거, 재고 관리를 수행하는 자율 로봇 시스템입니다.
사용자가 "두비야, 볼트와 너트를 모양별로 정리해줘"라고 말하면, 두비가 카메라로 물체를 인식하고 로봇 팔을 동작시켜 작업을 수행합니다.

이 저장소(`cobot_ws/src/doosan-robot2`)는 두비 프로젝트에서 **로봇 하드웨어 드라이버 및 Gazebo 시뮬레이션**을 담당합니다.
전체 프로젝트 구조 및 AI/음성 파이프라인은 [Doob-E 메인 저장소](https://github.com/yevettee/Doob-E)의 다른 브랜치를 참고하세요.

---

## 전체 시스템 구성

```
음성 입력 → 웨이크워드(두비야) → STT(gpt-4o-transcribe) → 명령 파싱(GPT-4o)
    ↓
YOLO + RealSense D435i → 물체 3D 위치 추정
    ↓
Doosan M0609 + OnRobot RG2 → Pick & Place 실행
```

---

## 로봇 구성

| 항목 | 사양 |
|------|------|
| 로봇 팔 | Doosan Robotics M0609 (6-DOF, Payload 6kg) |
| 그리퍼 | OnRobot RG2 (Modbus TCP 제어) |
| 카메라 | Intel RealSense D435i (link_6 장착, Depth + RGB) |
| 미들웨어 | ROS2 Humble |
| 시뮬레이터 | Ignition Gazebo (Fortress) |

### 초기 자세

Gazebo 시뮬레이션 스폰 시 초기 조인트 각도: `(0°, 0°, 90°, 0°, 90°, 0°)`

---

## 이 저장소 위치

```
~/cobot_ws/
└── src/
    └── doosan-robot2/     ← 이 저장소 (gazebo 브랜치)
        ├── dsr_bringup2/       - 런치 파일
        ├── dsr_description2/   - URDF/xacro, 메쉬 (M0609, RG2, D435i)
        ├── dsr_gazebo2/        - Gazebo 월드, 모델 SDF
        ├── dsr_controller2/    - ros2_control 설정
        ├── dsr_moveit2/        - MoveIt2 설정 (M0609)
        ├── dsr_common2/        - Doosan SDK
        └── dsr_msgs2/          - 커스텀 ROS2 메시지/서비스
```

두산 공식 저장소를 기반으로 **M0609 모델만 남기고 나머지 모델(a0509, a0912, e0509, h2017, h2515, m0617, m1013, m1509, p3020) 관련 파일은 모두 삭제**했습니다.

---

## Gazebo 시뮬레이션 구현 내용

- **로봇 모델**: M0609 + OnRobot RG2 그리퍼 (`gripper:=rg2`)
- **카메라**: D435i가 link_6에 부착되어 Gazebo 시뮬레이션 시 자동 포함 (`gz:=true` 시)
- **컨트롤러**: `ign_ros2_control` + joint trajectory controller
- **월드**: empty world (`dsr_gazebo2/worlds/`)
- **추가 모델**: bolt, nut, messy_place 오브젝트 (`dsr_gazebo2/model/`)

---

## 설치

### 의존성 설치

```bash
sudo apt-get update
sudo apt-get install -y libpoco-dev libyaml-cpp-dev wget \
    ros-humble-control-msgs ros-humble-realtime-tools ros-humble-xacro \
    ros-humble-joint-state-publisher-gui ros-humble-ros2-control \
    ros-humble-ros2-controllers ros-humble-gazebo-msgs ros-humble-moveit-msgs \
    dbus-x11 ros-humble-moveit-configs-utils ros-humble-moveit-ros-move-group \
    ros-humble-gazebo-ros-pkgs ros-humble-ros-gz-sim ros-humble-ign-ros2-control \
    ros-humble-realsense2-camera
```

### Ignition Gazebo (Fortress) 설치

```bash
sudo sh -c 'echo "deb http://packages.osrfoundation.org/gazebo/ubuntu-stable `lsb_release -cs` main" > /etc/apt/sources.list.d/gazebo-stable.list'
wget http://packages.osrfoundation.org/gazebo.key -O - | sudo apt-key add -
sudo apt-get update
sudo apt-get install -y libignition-gazebo6-dev ros-humble-ros-gz-sim ros-humble-ros-gz
```

### 패키지 클론 및 빌드

```bash
mkdir -p ~/cobot_ws/src
cd ~/cobot_ws/src
git clone -b gazebo https://github.com/yevettee/Doob-E.git doosan-robot2
cd ~/cobot_ws/src/doosan-robot2
chmod +x ./install_emulator.sh
sudo ./install_emulator.sh
cd ~/cobot_ws
rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
colcon build --symlink-install
source install/setup.bash
```

---

## 실행 방법

### Gazebo 시뮬레이션 (가상 모드)

```bash
ros2 launch dsr_bringup2 dsr_bringup2_gazebo.launch.py \
    mode:=virtual model:=m0609 color:=white gripper:=rg2
```

### RViz2 시각화 (가상 모드)

```bash
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py \
    mode:=virtual model:=m0609 color:=white gripper:=rg2
```

### 실제 로봇 연결

```bash
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py \
    mode:=real host:=192.168.1.100 port:=12345 model:=m0609 color:=white gripper:=rg2
```

---

## 런치 파라미터

| 파라미터 | 설명 | 기본값 |
|----------|------|--------|
| `mode` | `real` / `virtual` | `virtual` |
| `model` | 로봇 모델 | `m0609` |
| `color` | `white` / `blue` | `white` |
| `gripper` | `rg2` / `none` | `none` |
| `host` | 컨트롤러 IP | `127.0.0.1` |
| `port` | 컨트롤러 포트 | `12345` |
| `gz` | Gazebo 사용 여부 | `false` |
| `gui` | RViz2 사용 여부 | `false` |

---

## 구현 현황

| 항목 | 상태 | 비고 |
|------|------|------|
| M0609 Gazebo 시뮬레이션 | ✅ 완료 | RG2 그리퍼, D435i 카메라 포함 |
| 초기 자세 설정 (0,0,90,0,90,0) | ✅ 완료 | SDF `<initial_position>` 적용 |
| D435i 카메라 텍스처 | ✅ 완료 | 경로 수정 완료 |
| RViz2 시각화 | ✅ 완료 | |
| MoveIt2 연동 | ✅ 완료 | `dsr_moveit_config_m0609` |
| 실제 로봇 연결 | 🔲 미완 | 캘리브레이션, 그리퍼 IP 설정 필요 |
| Gazebo Pick & Place 연동 | 🔲 미완 | `integration` 패키지와 연동 예정 |

---

## 최종 목표

실제 M0609 로봇에서 두비 음성 명령 파이프라인과 완전히 연동하여:
1. D435i로 작업대 위 물체(볼트, 너트 등)를 인식
2. 음성 명령에 따라 형태/색상별로 분류하여 지정 위치에 배치
3. 작업 완료 후 홈 포지션으로 복귀

---

## 기반 프로젝트

[doosan-robotics/doosan-robot2](https://github.com/doosan-robotics/doosan-robot2) (Apache 2.0 / BSD 3-Clause) 기반으로 M0609 전용으로 수정.
