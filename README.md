# 빌드 & 실행

## 빌드

```
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 실행

```
# task_planner
cd ~/colcon_ws
colcon build --packages-select task_planner
source /opt/ros/jazzy/setup.bash
ros2 launch task_planner task_planner.launch.py
```

```
# gamecontroller
cd ~/colcon_ws
colcon build --packages-select gamecontroller
source /opt/ros/jazzy/setup.bash
ros2 launch gamecontroller gamecontroller.launch.py
```

## 로봇별 설정

다른 하나의 로봇에서 tp.yaml의 robot_id를 2로 변경

id 변경 후 터미널에서 패키지 경로로 들어간 뒤

```
git update-index --skip-worktree config/robot_id.yaml
```

robot 1

```yaml
/**:
  ros__parameters:
    robot_id: 1 # 서로 다르게 설정
```

robot 2

```yaml
/**:
  ros__parameters:
    robot_id: 2 # 서로 다르게 설정
```

## vision align rosbag

이 런치는 플래너와 보행 파트를 구분할 ROS 토픽을 MCAP bag으로 저장한다.
로봇이나 보행 노드를 시작/제어하지 않으며, 이미지·영상 토픽은 제외한다.
기존 시스템을 먼저 실행한 뒤 별도 터미널에서 시작한다.

```bash
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
cd src/task_planner
ros2 launch task_planner vision_align_bag.launch.py
```

실행마다 기본 경로 `~/colcon_ws/vision_align_bags/vision_align_YYYYMMDD_HHMMSS/`에
새 bag을 생성한다. 기본 경로는 현재 작업 디렉터리 기준이므로 위처럼 먼저
`cd ~/colcon_ws`를 실행한다. 경로를 직접 지정할 수도 있다. 같은 출력 경로는 다시 사용하지 않는다.

```bash
ros2 launch task_planner vision_align_bag.launch.py output:=/tmp/vision_align_test
```

문제가 재현된 뒤 녹화 터미널에서 `Ctrl+C`로 정상 종료한다. `metadata.yaml`과
`.mcap` 파일이 들어 있는 **폴더 전체**를 전달한다. 녹화한 토픽과 메시지 수는
다음과 같이 확인한다.

```bash
ros2 bag info ~/colcon_ws/vision_align_bags/vision_align_YYYYMMDD_HHMMSS
```

녹화 중 `ros2 topic list -t`로 실제 이름을 확인한다. 기본 토픽은 루트이며,
네임스페이스가 다르면 `topics:=/ns/master2ik,/ns/nav_command,...`처럼 전체 목록을
교체할 수 있다. 이미지·영상(`sensor_msgs/Image`, `sensor_msgs/CompressedImage`)은
직접 지정해도 제외한다.

| 기본 토픽                                                 | 확인할 내용                                                                                    |
| --------------------------------------------------------- | ---------------------------------------------------------------------------------------------- |
| `/vision_packages`, `/vision_feedback`, `/vision_command` | 공 로컬 좌표·신뢰도·상태, 화면 경계 플래그(상/하/좌/우: 1/2/4/8), 비전 모드                    |
| `/world_model`                                            | 로봇 yaw, 공 검출 여부, 공 전역 좌표                                                           |
| `/mcl_debug`                                              | Localization의 디버그 메시지 (해당 노드가 발행할 때)                                             |
| `/gamecontroldata`, `/TeamData`                           | 게임 상태와 플래너 상태. `TeamData.sub_state=2`는 ALIGN. 플래너는 `world_model`을 받은 뒤 발행 |
| `/nav_command`, `/nav_feedback`                           | 내비게이션 명령 활성 여부와 상태(0 idle, 1 moving, 2 arrived, 3 blocked)                       |
| `/master2ik`                                              | 플래너와 내비게이션의 공용 보행 명령: `x/y/yaw/flag`, `flag=1` 보행, `0` 정지                  |
| `/ikend`, `/ikcoordinate`, `/walk_pattern`                | IK 시작/종료(`0`/`1`), 좌표, 보행 패턴. 좌표는 내부 조건을 만족할 때만 발행                    |
| `/Imu`, `/Landing_Time_Control`, `/COM`                   | IMU pitch/roll/yaw, 착지 제어, IK가 계산한 COM                                                |
| `/dynamixel_control`, `/motor_telemetry`                  | IK의 모터 목표와 하드웨어가 읽은 실제 위치/속도/전류 등 (토픽이 발행되는 경우)                  |
| `/kick_flag`, `/kick_flag_end`                            | 킥 요청/완료                                                                                   |
| `/rosout`                                                 | ROS 로그                                                                                      |

ALIGN에서 `flag=0`으로 정지한 뒤에는 `vision_align_walk_resume_frames`(기본 4)만큼
연속으로 정렬 이탈 허용 범위를 벗어나야 일반 보행을 `flag=1`로 재개한다.
기존 `vision_align_exit_frames`의 정렬 해제 조건도 함께 적용된다. 허용 범위 안으로
돌아오면 재개 카운트가 리셋되며, 장애물 회피와 카메라 경계 복구는 즉시 재개한다.

현재 코드에서 주의할 점:

- 플래너는 `vision_timeout`의 신선도를 `/world_model` 수신 시각으로만 계산한다.
  Localization은 마지막 비전 관측을 주기적으로 재발행하고 공 상태는 3초마다
  갱신하므로, `/world_model` 수신만으로 비전이 최신이라고 단정할 수 없다.
  `/vision_packages.header.stamp`와 `status`를 함께 본다.
- 공이 영상 가장자리에 닿으면 ALIGN에서 일반 정렬보다 경계 복구가 우선하며,
  보행 명령을 `vx/vy`만 내고 `yaw=0`으로 보낸다. `/vision_feedback`을 함께 본다.
- bag만으로 실제 로봇의 이동·슬립을 확인할 수는 없다. 재생할 때는 실로봇과 보행
  노드를 분리하고, 원본 출력이 섞이지 않도록 입력 토픽만 재생한다.
