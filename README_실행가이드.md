# Two-Link 로봇 Visual Servoing 텀프로젝트 실행 가이드

이 폴더에는 기존 수업 실습 파일(`twolinkbot.urdf.xacro`, `gazebo.launch.py`, `marker_detection`, `twolink_control`)을 덮어쓰지 않고 바로 텀프로젝트를 실행할 수 있는 코드가 정리되어 있습니다.

---

## 0. 폴더 구성

```text
twolink_visual_servoing_project/
├── README_실행가이드.md
├── twolink_gazebo_additions/
│   ├── launch/
│   │   └── term_gazebo.launch.py          # 프로젝트용 Gazebo/RViz 런치 파일 (ParameterValue 적용)
│   └── urdf/
│       └── twolinkbot_term.urdf.xacro     # 도면(twolink.png) 기준 완성본 URDF
└── twolink_vs/                            # 텀프로젝트 전용 ROS 2 Python 패키지
    ├── package.xml
    ├── setup.py
    ├── setup.cfg
    ├── resource/twolink_vs
    └── twolink_vs/
        ├── __init__.py
        ├── vs_aruco_node.py               # ArUco 인식 + EMA 필터 + 저지연 QoS + 박스/XYZ축 오버레이
        └── vs_controller_node.py          # FK/IK 제어(/des_value) + RViz 3D 마커/궤적 시각화
```

---

## 1. 사전 준비 (최초 1회)

### 1-1. 기존 기본 패키지 확인
`~/ros2_ws/src/` 안에 수업에서 제공받은 아래 패키지들이 먼저 들어 있어야 합니다.
- `twolink_gazebo` (LMS `twolink_gazebo.zip` 압축 해제)
- `twolink_control`, `twolink_msgs` (수업 제어 실습 GitHub 클론본)

### 1-2. 필수 ROS 2 패키지 설치
```bash
sudo apt update && sudo apt install -y   ros-humble-gazebo-ros2-control   ros-humble-gazebo-ros-pkgs   ros-humble-ros2-controllers   ros-humble-joint-trajectory-controller   ros-humble-ros2controlcli   ros-humble-joint-state-publisher-gui   ros-humble-realsense2-*
```

> 만약 `vs_aruco` 실행 시 NumPy 버전 충돌 오류가 발생하면 아래를 실행하세요.
> ```bash
> python3 -m pip install "numpy==1.26.4"
> ```

### 1-3. 조별 ROS_DOMAIN_ID 확인
같은 조 PC끼리 동일한 도메인 ID가 설정되어 있는지 확인합니다.
```bash
echo $ROS_DOMAIN_ID
```
설정되어 있지 않다면 `~/.bashrc` 마지막 줄에 `export ROS_DOMAIN_ID=5X` (조별 번호)를 추가한 뒤 `source ~/.bashrc`를 실행합니다.

---

## 2. 파일 복사 및 빌드 (기존 파일 덮어쓰기 없음)

다운로드한 압축 파일을 `~/Downloads/twolink_visual_servoing_project`에 풀었다고 가정합니다. (경로가 다르면 해당 경로로 변경하세요.)

### 2-1. 코드 복사
```bash
# 1) twolink_vs 패키지를 ros2_ws/src로 복사
cp -r ~/Downloads/twolink_visual_servoing_project/twolink_vs ~/ros2_ws/src/

# 2) 프로젝트용 URDF와 Launch 파일을 기존 twolink_gazebo에 추가 (기존 파일 보존)
cp ~/Downloads/twolink_visual_servoing_project/twolink_gazebo_additions/urdf/twolinkbot_term.urdf.xacro ~/ros2_ws/src/twolink_gazebo/urdf/
cp ~/Downloads/twolink_visual_servoing_project/twolink_gazebo_additions/launch/term_gazebo.launch.py ~/ros2_ws/src/twolink_gazebo/launch/
```

### 2-2. 스크립트 실행 권한 부여 (`No executable found` 방지)
```bash
chmod +x ~/ros2_ws/src/twolink_gazebo/scripts/joint_publisher.py
chmod +x ~/ros2_ws/src/twolink_gazebo/scripts/dummy_data_publisher.py
```

### 2-3. 패키지 빌드
```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --packages-select twolink_gazebo twolink_vs --symlink-install
source ~/ros2_ws/install/setup.bash
```

---

## 3. 실제 로봇 + 카메라 + 시각화 전체 실행 방법

> **주의:**
> - 아두이노 코드는 절대 수정하지 마세요.
> - 실행 전 로봇 전원/리모컨/USB 연결 후 **[비상정지 해제 → 리셋 스위치 → 활성화 및 시작 스위치]** 순서로 초기 위치(조인트1: 0°, 조인트2: 90°)에 세워두세요.
> - `twolink_control command_node`(키보드 제어)는 **절대 동시에 실행하지 마세요.**
> - 모든 새 터미널마다 `source ~/ros2_ws/install/setup.bash`를 먼저 실행합니다.

### 터미널 1 — RealSense 카메라 실행 (Depth/IR 끄기 + 60 FPS + 프레임 드랍 방지)
```bash
source ~/ros2_ws/install/setup.bash
ros2 run realsense2_camera realsense2_camera_node --ros-args   -p enable_depth:=false   -p enable_infra1:=false   -p enable_infra2:=false   -p rgb_camera.color_profile:=640x480x60   -p rgb_camera.auto_exposure_priority:=false
```
- 로그에 `RealSense Node Is Up!`이 뜨면 성공입니다.
- **USB 2.0 포트이거나 60 FPS에서 오류가 나면** `640x480x60`만 `640x480x30`으로 바꿔서 실행하세요.

### 터미널 2 — ArUco 마커 인식 노드 실행
```bash
source ~/ros2_ws/install/setup.bash
ros2 run twolink_vs vs_aruco
```
- 기본 설정: `DICT_4X4_50`, 마커 크기 `0.06 m`, `target_id:=0`, `target_distance:=0.35 m`
- **아무 ID 마커나 인식하게 하려면:**
  ```bash
  ros2 run twolink_vs vs_aruco --ros-args -p target_id:=-1
  ```

### 터미널 3 — 실제 로봇 시리얼 통신 노드 실행
```bash
source ~/ros2_ws/install/setup.bash
ros2 run twolink_control serial_node
```
- `/dev/ttyACM0: Permission denied` 에러가 뜨면 아래 명령어 실행 후 다시 시도하세요.
  ```bash
  sudo usermod -aG dialout $USER
  newgrp dialout
  source ~/ros2_ws/install/setup.bash
  ros2 run twolink_control serial_node
  ```
- *(실제 로봇 없이 시뮬레이션 테스트만 할 때는 `serial_node` 대신 `ros2 run twolink_gazebo dummy_data_publisher.py` 실행)*

### 터미널 4 — 비주얼 서보잉 역기구학 제어기 실행
```bash
source ~/ros2_ws/install/setup.bash
ros2 run twolink_vs vs_controller
```
- **처음 테스트할 때 안전하게 천천히 움직이고 싶다면 (`kp` 낮추기):**
  ```bash
  ros2 run twolink_vs vs_controller --ros-args -p kp:=0.25
  ```
- **카메라 장착 방향이 Link 2의 +X축과 다른 경우 (`cam_yaw_offset` 조정, 예: 90도 = `1.5708`):**
  ```bash
  ros2 run twolink_vs vs_controller --ros-args -p cam_yaw_offset:=1.5708
  ```
- **목표 유지 거리 변경 시 (`vs_aruco`와 `vs_controller` 둘 다 같은 값으로 지정):**
  ```bash
  ros2 run twolink_vs vs_aruco --ros-args -p target_distance:=0.30
  ros2 run twolink_vs vs_controller --ros-args -p target_distance:=0.30
  ```

### 터미널 5 — Gazebo + RViz 시각화 실행
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch twolink_gazebo term_gazebo.launch.py
```
- **노트북 CPU 부하를 줄여 더 부드럽게 보려면 (RViz만 실행):**
  ```bash
  ros2 launch twolink_gazebo term_gazebo.launch.py use_gazebo:=false
  ```
- **RViz 추가 시각화 설정:** 왼쪽 아래 **Add → By topic**에서 아래 토픽들을 추가하면 3D 마커 위치와 로봇 궤적이 함께 보입니다.
  - `/vs/marker_viz` (Marker — 초록색 3D 마커 큐브)
  - `/vs/ee_path` (Path — 로봇 말단 이동 궤적)

### 터미널 6 — 실제 로봇 상태를 Gazebo/RViz로 동기화 (로그 부하 최소화)
```bash
source ~/ros2_ws/install/setup.bash
ros2 run twolink_gazebo joint_publisher.py --ros-args --log-level warn
```

### 터미널 7 — 마커 인식 디버그 영상 확인
```bash
source ~/ros2_ws/install/setup.bash
ros2 run rqt_image_view rqt_image_view
```
- 왼쪽 상단 드롭다운에서 **`/vs/debug_image`**를 선택합니다.
- 마커가 인식되면 **초록색 테두리 박스, XYZ 축(빨/초/파), 중앙 조준선, 거리(Z), 오차(errZ), TRACKING/LOCKED 상태**가 표시됩니다.

---

## 4. 자주 발생하는 문제 해결 (트러블슈팅)

| 증상 | 원인 및 해결 방법 |
| :--- | :--- |
| `rqt_image_view`에 박스/XYZ축이 안 보임 | 토픽이 `/camera/camera/color/image_raw`로 되어 있음 → **`/vs/debug_image`**로 변경 (또는 `target_id:=-1`로 실행) |
| 카메라 에러 (`Serial Number not supported`) | USB 3.0 포트에 직접 재연결 후 `rs-enumerate-devices -s` 확인. `Recovery` 모드로 뜨면 `realsense-viewer`에서 펌웨어 복구 또는 카메라 교체 |
| `joint_publisher.py: No executable found` | `chmod +x ~/ros2_ws/src/twolink_gazebo/scripts/*.py` 실행 (필요 시 `colcon build --packages-select twolink_gazebo`) |
| RViz에서 `link2`가 `link1` 반대쪽에 붙어 있음 | `~/ros2_ws/src/twolink_gazebo/urdf/twolinkbot_term.urdf.xacro`에서 `joint2`의 `origin xyz="0.143 0 0.052"`를 `"-0.143 0 0.052"`로 수정 |
| 화면이나 로봇 반응이 여전히 버벅임 | `ros2 topic hz /vs/debug_image`로 실제 프레임 확인. Gazebo가 무거우면 `use_gazebo:=false`로 RViz만 띄우고, `rqt_image_view`와 RViz `Image` 창 중 하나만 켜두기 |
