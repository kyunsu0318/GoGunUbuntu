# GoGunUbuntu

**MORAI + Autoware 기반 자율주행 시스템 구현 프로젝트**
---

본 프로젝트는 MORAI 시뮬레이터에서 차량 및 센서 데이터를 생성하고, ROS2를 통해 Autoware와 연동하여 **인지(Perception) → 판단/경로 계획(Planning) → 차량 제어(Control)** 과정을 구현하는 것을 목표로 합니다.

---

## 1. 프로젝트 주제

### MORAI + Autoware 기반 자율주행 시스템 구현

MORAI 시뮬레이터에서 제공되는 가상 차량 및 센서 데이터를 활용하여 실제 자율주행 시스템과 유사한 구조의 프로그램을 구현합니다.

주요 구현 목표는 다음과 같습니다.

- 차량 주행 환경 구성
- 카메라 / LiDAR / GPS / IMU 센서 데이터 활용
- 차선 및 주변 객체 인식
- 주행 가능 영역 판단
- 목적지까지의 경로 생성
- 로컬 경로 계획
- 조향 / 가속 / 감속 / 제동 제어
- 신호등 및 정지선 대응
- 장애물 대응
- 주행 결과 분석 및 성능 개선

---

## 2. 팀원

## 팀원 및 역할

| 이름 | 학번 | 담당 기능 |
|---|---|---|
| 김윤수 | 2023042012 | 제어(Control), 시스템 통합 |
| 이학주 | 2023042020 | 인지(Perception), 데이터 분석 |
| 안효준 | 2023042023 | 판단/계획(Planning), 시뮬레이션 환경 구성 |

### 역할 상세

- **인지 (Perception)**
  - Camera / LiDAR 센서 데이터 처리
  - 차량, 장애물, 차선, 신호등 인식
  - 인지 결과 분석

- **판단 / 계획 (Planning)**
  - 목적지까지의 경로 생성
  - Global / Local Planning
  - 장애물 회피
  - 신호등 및 주행 상황에 따른 행동 결정

- **제어 (Control)**
  - Steering 제어
  - Acceleration / Brake 제어
  - 계획된 경로 추종

- **시뮬레이션**
  - MORAI 주행 환경 구성
  - 차량 및 센서 설정
  - 주행 시나리오 제작
  - Autoware 연동 테스트

- **데이터 분석**
  - 주행 결과 기록
  - 주행 성공률 및 충돌 횟수 분석
  - 인지 정확도 및 제어 안정성 비교
  - 알고리즘 개선 전/후 성능 비교
---

# 3. 전체 시스템 구조

본 프로젝트의 기본 구조는 다음과 같습니다.

```text
                ┌──────────────────────┐
                │        MORAI         │
                │     Simulator        │
                └──────────┬───────────┘
                           │
             Camera / LiDAR / GPS / IMU
                           │
                           ▼
                ┌──────────────────────┐
                │        ROS2          │
                │   Topic / Message    │
                └──────────┬───────────┘
                           │
                           ▼
                ┌──────────────────────┐
                │      Autoware        │
                └──────────┬───────────┘
                           │
          ┌────────────────┼─────────────────┐
          │                │                 │
          ▼                ▼                 ▼
    Perception          Planning           Control
       인지              경로 계획           차량 제어
          │                │                 │
          └────────────────┼─────────────────┘
                           │
                           ▼
                Steering / Accel / Brake
                           │
                           ▼
                      MORAI 차량
```

---

# 4. MORAI + Autoware 동작 구조

## 4.1 MORAI

MORAI는 자율주행 차량과 도로 환경을 가상으로 구현하는 시뮬레이터입니다.

MORAI에서 다음과 같은 정보를 생성할 수 있습니다.

- Camera
- LiDAR
- GPS
- IMU
- 차량 속도
- 차량 위치
- 차량 자세
- 주변 객체 정보

이러한 센서 및 차량 데이터는 ROS2를 이용하여 Autoware 또는 직접 구현한 프로그램으로 전달됩니다.

---

## 4.2 ROS2

ROS2는 MORAI와 Autoware 사이에서 데이터를 전달하는 통신 구조로 사용합니다.

기본적인 데이터 흐름은 다음과 같습니다.

```text
MORAI
  ↓
Sensor Data
  ↓
ROS2 Topic
  ↓
Autoware / Custom Node
  ↓
Vehicle Control Command
  ↓
ROS2 Topic
  ↓
MORAI
```

개발 과정에서 자주 사용하는 명령어입니다.

```bash
# ROS2 환경 적용
source /opt/ros/<ROS2_DISTRO>/setup.bash

# 현재 ROS2 노드 확인
ros2 node list

# 현재 ROS2 토픽 확인
ros2 topic list

# 특정 토픽 정보 확인
ros2 topic info <topic_name>

# 특정 토픽 데이터 출력
ros2 topic echo <topic_name>

# 토픽 데이터 전송 속도 확인
ros2 topic hz <topic_name>
```

`<ROS2_DISTRO>` 부분은 실제 설치한 ROS2 버전에 맞게 수정합니다.

---

## 4.3 Autoware

Autoware는 오픈소스 자율주행 소프트웨어입니다.

본 프로젝트에서는 Autoware의 기능을 활용하여 자율주행 시스템의 주요 기능을 구현합니다.

대표적인 기능은 다음과 같습니다.

```text
Sensor Input
     ↓
Localization
     ↓
Perception
     ↓
Planning
     ↓
Control
     ↓
Vehicle
```

### Localization

차량이 현재 어디에 위치하는지 판단합니다.

주로 다음과 같은 데이터를 사용합니다.

- GPS
- IMU
- LiDAR
- Map

---

### Perception

차량 주변 환경을 인식합니다.

예시

- 차량 인식
- 보행자 인식
- 장애물 인식
- 차선 인식
- 신호등 인식

---

### Planning

현재 차량의 상태와 주변 환경을 기반으로 앞으로 이동해야 할 경로를 생성합니다.

예시

- Global Planning
- Local Planning
- 차선 변경
- 장애물 회피
- 정지 판단
- 교차로 주행

---

### Control

Planning에서 생성된 경로를 따라 차량이 실제로 움직일 수 있도록 제어 명령을 생성합니다.

대표적인 제어 값은 다음과 같습니다.

- Steering
- Acceleration
- Brake
- Velocity

---

# 5. 개발 환경

현재 프로젝트의 기본 개발 환경입니다.

| 구분 | 사용 환경 |
|---|---|
| OS | Ubuntu 22.04 |
| Simulator | MORAI |
| Autonomous Driving | Autoware |
| Middleware | ROS2 |
| Language | Python |
| Language | C++ |
| Version Control | Git / GitHub |
| IDE | VS Code 등 |

실제 사용 버전은 프로젝트 진행 후 아래에 추가합니다.

```text
Ubuntu       : 22.04
ROS2         :
Autoware     :
MORAI        :
Python       :
C++          :
```

---

# 6. 프로젝트 디렉터리 구조

프로젝트 진행에 따라 변경될 수 있습니다.

```text
GoGunUbuntu/
│
├── README.md
│
├── src/
│   │
│   ├── perception/
│   │   └── 인지 관련 코드
│   │
│   ├── planning/
│   │   └── 경로 계획 관련 코드
│   │
│   ├── control/
│   │   └── 차량 제어 관련 코드
│   │
│   ├── localization/
│   │   └── 차량 위치 추정 관련 코드
│   │
│   └── utils/
│       └── 공통 함수
│
├── config/
│   └── 각종 설정 파일
│
├── launch/
│   └── ROS2 launch 파일
│
├── maps/
│   └── 지도 관련 파일
│
├── scripts/
│   └── 실행 및 테스트 스크립트
│
├── docs/
│   └── 프로젝트 문서
│
├── images/
│   └── README 및 발표 자료 이미지
│
└── results/
    └── 실험 결과 및 주행 데이터
```

---

# 7. 주요 모듈

## Perception

센서 데이터를 이용하여 차량 주변 환경을 분석합니다.

```text
Camera
LiDAR
   ↓
Perception
   ↓
Lane
Vehicle
Pedestrian
Obstacle
Traffic Light
```

개발 예정 기능

- [ ] 차선 인식
- [ ] 차량 인식
- [ ] 장애물 인식
- [ ] 신호등 인식
- [ ] 정지선 인식

---

## Planning

인지 결과와 차량 위치 정보를 이용하여 차량이 주행할 경로를 결정합니다.

```text
Current Position
      +
Perception Result
      +
Map
      ↓
   Planning
      ↓
Trajectory
```

개발 예정 기능

- [ ] Global Path 생성
- [ ] Local Path 생성
- [ ] 장애물 회피
- [ ] 차선 유지
- [ ] 신호등 정지
- [ ] 목적지 도착 판단

---

## Control

생성된 경로를 차량이 따라갈 수 있도록 제어합니다.

```text
Trajectory
    ↓
 Control
    ↓
Steering
Throttle
Brake
```

개발 예정 기능

- [ ] 속도 제어
- [ ] 조향 제어
- [ ] 감속 제어
- [ ] 제동 제어

---

# 8. 프로그램 동작 순서

전체 프로그램은 다음 순서로 동작하는 것을 목표로 합니다.

```text
1. MORAI 실행
        ↓
2. 차량 및 주행 환경 생성
        ↓
3. Camera / LiDAR / GPS / IMU 활성화
        ↓
4. ROS2 연결
        ↓
5. Autoware 실행
        ↓
6. 센서 데이터 수신
        ↓
7. 차량 위치 추정
        ↓
8. 주변 환경 인식
        ↓
9. 목적지 및 경로 설정
        ↓
10. Local Planning
        ↓
11. 차량 제어 명령 생성
        ↓
12. MORAI 차량 제어
        ↓
13. 주행 결과 확인
```

이 과정은 차량이 목적지에 도착할 때까지 반복됩니다.

---

# 9. 기본 실행 방법

> 실행 방법은 프로젝트 구현 과정에 따라 변경될 수 있습니다.

## STEP 1. 프로젝트 다운로드

```bash
git clone <repository-url>
```

```bash
cd GoGunUbuntu
```

---

## STEP 2. ROS2 환경 설정

```bash
source /opt/ros/<ROS2_DISTRO>/setup.bash
```

워크스페이스를 빌드한 경우

```bash
source install/setup.bash
```

---

## STEP 3. 프로젝트 빌드

ROS2 Workspace 형태로 구성된 경우 다음 명령어를 사용합니다.

```bash
colcon build
```

빌드가 완료되면

```bash
source install/setup.bash
```

---

## STEP 4. MORAI 실행

MORAI Simulator를 실행합니다.

확인할 사항

```text
1. 사용할 Map 선택
2. Ego Vehicle 생성
3. Camera 설정
4. LiDAR 설정
5. GPS 설정
6. IMU 설정
7. ROS2 통신 설정
```

---

## STEP 5. ROS2 연결 확인

```bash
ros2 node list
```

```bash
ros2 topic list
```

센서 관련 토픽이 정상적으로 출력되는지 확인합니다.

---

## STEP 6. Autoware 실행

Autoware 환경 설정 후 프로젝트에 맞는 launch 파일을 실행합니다.

예시

```bash
ros2 launch <package_name> <launch_file>.launch.py
```

※ 정확한 실행 명령어는 Autoware 설치 및 MORAI 연동 방식이 결정된 후 수정합니다.

---

## STEP 7. 차량 주행 확인

다음 항목을 확인합니다.

```text
센서 데이터 정상 수신 여부

↓

차량 위치 정상 추정 여부

↓

Perception 정상 동작 여부

↓

Planning 경로 생성 여부

↓

Control 명령 생성 여부

↓

MORAI 차량 움직임 확인
```

---

# 10. 개발할 때 자주 사용하는 ROS2 명령어

## Node 확인

```bash
ros2 node list
```

---

## Topic 확인

```bash
ros2 topic list
```

---

## Topic 데이터 확인

```bash
ros2 topic echo <topic_name>
```

---

## Topic 정보 확인

```bash
ros2 topic info <topic_name>
```

---

## Topic 전송 속도 확인

```bash
ros2 topic hz <topic_name>
```

---

## Package 확인

```bash
ros2 pkg list
```

---

## Launch 실행

```bash
ros2 launch <package> <launch_file>
```

---

## Node 직접 실행

```bash
ros2 run <package> <node>
```

---

# 11. Git 사용 방법

## 현재 상태 확인

```bash
git status
```

---

## 최신 코드 가져오기

```bash
git pull
```

팀 프로젝트에서는 작업을 시작하기 전에 먼저 최신 코드를 받아오는 것을 권장합니다.

---

## 변경 파일 추가

전체 파일 추가

```bash
git add .
```

특정 파일만 추가

```bash
git add <file>
```

---

## Commit

```bash
git commit -m "커밋 내용"
```

예시

```bash
git commit -m "Add lane detection"
```

```bash
git commit -m "Fix vehicle control"
```

```bash
git commit -m "Update README"
```

---

## GitHub 업로드

```bash
git push
```

또는

```bash
git push origin <branch-name>
```

---

# 12. Git 작업 권장 순서

팀 프로젝트에서 충돌을 줄이기 위해 아래 순서를 권장합니다.

```text
작업 시작

↓

git pull

↓

코드 수정

↓

프로그램 테스트

↓

git status

↓

git add .

↓

git commit

↓

git pull

↓

충돌 여부 확인

↓

git push
```

---

# 13. Branch 사용 예시

현재 브랜치 확인

```bash
git branch
```

새 브랜치 생성

```bash
git switch -c <branch-name>
```

브랜치 이동

```bash
git switch <branch-name>
```

예시

```bash
git switch -c yunsu
```

---

# 14. 프로그램 개발 시 확인 사항

프로그램이 정상적으로 작동하지 않는다면 다음 순서로 확인합니다.

### 1. MORAI가 실행되고 있는지 확인

```text
MORAI Simulator 실행 여부
Ego Vehicle 생성 여부
Sensor 활성화 여부
```

### 2. ROS2 연결 확인

```bash
ros2 node list
```

```bash
ros2 topic list
```

### 3. 센서 데이터 확인

```bash
ros2 topic echo <sensor_topic>
```

### 4. Autoware Node 확인

```bash
ros2 node list
```

### 5. Error Log 확인

실행 중 출력되는 오류 메시지를 확인합니다.

---

# 15. 개발 진행 상황

## 환경 구축

- [ ] Ubuntu 개발 환경 구축
- [ ] ROS2 설치
- [ ] MORAI 설치
- [ ] Autoware 설치
- [ ] MORAI ↔ ROS2 연결
- [ ] ROS2 ↔ Autoware 연결

## 센서

- [ ] Camera 연결
- [ ] LiDAR 연결
- [ ] GPS 연결
- [ ] IMU 연결

## Localization

- [ ] 차량 위치 추정

## Perception

- [ ] 차선 인식
- [ ] 차량 인식
- [ ] 장애물 인식
- [ ] 신호등 인식

## Planning

- [ ] Global Planning
- [ ] Local Planning
- [ ] 장애물 회피
- [ ] 정지 판단

## Control

- [ ] Steering
- [ ] Acceleration
- [ ] Brake

## Test

- [ ] 직선 주행
- [ ] 곡선 주행
- [ ] 장애물 대응
- [ ] 신호등 대응
- [ ] 목적지 주행
- [ ] 전체 자율주행 테스트

---

# 16. 프로젝트 개발 목표

최종적으로 다음과 같은 자율주행 시나리오 구현을 목표로 합니다.

```text
Start

↓

MORAI 센서 데이터 수신

↓

차량 위치 추정

↓

차선 / 차량 / 장애물 / 신호등 인식

↓

목적지까지 경로 생성

↓

Local Planning

↓

Steering / Accel / Brake 계산

↓

차량 제어

↓

상황 변화 감지

↓

경로 및 속도 재계산

↓

목적지 도착

↓

End
```

---

# 17. 실험 및 평가 항목

프로젝트 결과를 단순히 "주행 성공"으로만 평가하지 않고 정량적으로 분석하는 것을 목표로 합니다.

예시 평가 항목

| 평가 항목 | 설명 |
|---|---|
| 주행 성공률 | 목적지까지 정상적으로 주행한 비율 |
| 경로 이탈 | 계획된 경로를 벗어난 횟수 |
| 충돌 횟수 | 장애물 또는 차량과 충돌한 횟수 |
| 정지 성공률 | 신호등 / 정지선에서 정상 정지한 비율 |
| 주행 시간 | 출발점부터 목적지까지 걸린 시간 |
| 평균 속도 | 전체 주행의 평균 속도 |
| 제어 안정성 | 급격한 조향 및 가감속 발생 여부 |

---

# 18. Troubleshooting

## ROS2 Topic이 보이지 않는 경우

```bash
ros2 topic list
```

확인 후 MORAI의 ROS2 연결 설정과 Network 설정을 확인합니다.

---

## Build 오류

```bash
colcon build
```

빌드 오류가 발생하면 이전 빌드 파일을 삭제한 뒤 다시 빌드할 수 있습니다.

```bash
rm -rf build install log
```

```bash
colcon build
```

---

## 환경 설정이 적용되지 않는 경우

```bash
source /opt/ros/<ROS2_DISTRO>/setup.bash
source install/setup.bash
```

새로운 터미널을 실행할 때마다 환경 설정이 필요할 수 있습니다.

---

# 19. 개발 기록 작성 방법

새로운 기능을 구현할 때 아래 내용을 README 또는 `docs/` 폴더에 기록하는 것을 권장합니다.

```text
[기능 이름]

목적 :
사용 센서 :
사용 ROS2 Topic :
사용 Node :
입력 :
출력 :
구현 방법 :
실행 방법 :
테스트 결과 :
문제점 :
수정 사항 :
```

예시

```text
[신호등 인식]

목적 : 적색 신호에서 차량 정지

사용 센서 : Camera

입력 : Camera Image

출력 : Traffic Light State

상태 :
RED
YELLOW
GREEN

테스트 결과 :
적색 신호 인식 성공
```

---

# 20. 향후 추가 예정

프로젝트 진행에 따라 다음 내용을 계속 추가할 예정입니다.

- MORAI 설치 방법
- Autoware 설치 방법
- MORAI ↔ Autoware 연결 방법
- ROS2 Topic 목록
- Sensor 설정
- Map 설정
- 차량 설정
- 전체 Launch 명령어
- 실행 순서
- 시스템 Architecture
- Perception 알고리즘
- Planning 알고리즘
- Control 알고리즘
- 테스트 결과
- 프로젝트 발표 자료

---

## 참고

본 README는 프로젝트 진행 과정에 따라 지속적으로 수정합니다.

새로운 기능을 개발하거나 실행 방법이 변경될 경우 관련 내용을 업데이트해 팀원들이 동일한 환경에서 프로젝트를 실행할 수 있도록 관리합니다.
