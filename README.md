# GoGunUbuntu

**MORAI + Autoware + OpenCV 기반 자율주행 프로젝트**

---

# GoGunUbuntu

고군우분투 팀의 **MORAI + Autoware + OpenCV 기반 자율주행 시스템 구현 프로젝트** 저장소입니다.

본 프로젝트는 MORAI 시뮬레이터에서 차량 및 센서 데이터를 생성하고, ROS2를 통해 Autoware와 연동하여 **인지(Perception) → 판단/경로 계획(Planning) → 차량 제어(Control)** 과정을 구현하는 것을 목표로 한다.

또한 Autoware만으로 구현하기 어렵거나 추가 보완이 필요한 기능은 **OpenCV 기반 영상처리**를 활용하여 직접 구현하고 성능을 개선한다..

---

## 1. 프로젝트 주제

### MORAI + Autoware + OpenCV 기반 자율주행 시스템 구현

MORAI 시뮬레이터에서 제공되는 가상 차량 및 센서 데이터를 활용하여 실제 자율주행 시스템과 유사한 구조의 프로그램을 구현합니다.

Autoware를 기본 자율주행 프레임워크로 사용하고, 차선 인식, 신호등 인식, 정지선 인식 등 일부 인지 기능은 OpenCV를 이용하여 보완합니다.

주요 구현 목표는 다음과 같다.

- 차량 주행 환경 구성
- Camera / LiDAR / GPS / IMU 센서 데이터 활용
- 차량 위치 추정
- 차선 및 주변 객체 인식
- 주행 가능 영역 판단
- 목적지까지의 경로 생성
- Global / Local Planning
- 장애물 회피
- 조향 / 가속 / 감속 / 제동 제어
- 신호등 및 정지선 대응
- OpenCV 기반 인지 기능 보완
- 주행 결과 분석
- 알고리즘 성능 개선

---

## 2. 팀원 및 역할

| 이름 | 학번 | 역할 |
|---|---|---|
| 김윤수 | 2023042012 | 제어(Control), 시스템 통합 |
| 이학주 | 2023042020 | 인지(Perception), 데이터 분석 |
| 안효준 | 2023042023 | 판단/계획(Planning), 시뮬레이션 |

### 김윤수

- 차량 Steering 제어
- Acceleration / Brake 제어
- 속도 제어
- MORAI ↔ ROS2 ↔ Autoware 연동
- OpenCV Node 연동
- 전체 시스템 통합
- 전체 주행 테스트 및 디버깅

### 이학주

- Camera / LiDAR 센서 데이터 처리
- 차량 및 장애물 인식
- 차선 인식
- 신호등 인식
- 정지선 인식
- OpenCV 기반 영상처리
- 인지 성능 분석
- 주행 데이터 분석

### 안효준

- Global Planning
- Local Planning
- 목적지 경로 생성
- 장애물 회피
- 차량 주행 상황 판단
- 신호등에 따른 정지 / 출발 판단
- MORAI Map 구성
- Ego Vehicle 설정
- Sensor 설정
- 시뮬레이션 주행 시나리오 구성

---

## 3. 전체 시스템 구조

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
              ┌────────────┴────────────┐
              │                         │
              ▼                         ▼
     ┌─────────────────┐       ┌─────────────────┐
     │    Autoware     │       │     OpenCV      │
     └────────┬────────┘       └────────┬────────┘
              │                         │
              │              차선 / 신호등 / 정지선
              │                         │
              └────────────┬────────────┘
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

## 4. MORAI + Autoware + OpenCV 동작 구조

### 4.1 MORAI

MORAI는 자율주행 차량과 도로 환경을 가상으로 구현하는 시뮬레이터

MORAI에서 다음과 같은 정보를 생성하고 활용한다.

- Camera
- LiDAR
- GPS
- IMU
- 차량 속도
- 차량 위치
- 차량 자세
- 주변 차량
- 장애물
- 도로 및 교차로 환경

MORAI에서 생성되는 센서 및 차량 데이터는 ROS2를 통해 Autoware와 OpenCV 기반 사용자 프로그램으로 전달된다.

---

### 4.2 ROS2

ROS2는 MORAI와 Autoware, OpenCV 기반 프로그램 사이에서 데이터를 전달하는 Middleware 역할을 한다.

기본 데이터 흐름은 다음과 같다.

```text
MORAI
  ↓
Sensor Data
  ↓
ROS2 Topic
  ↓
Autoware / OpenCV
  ↓
Perception
  ↓
Planning
  ↓
Control
  ↓
Vehicle Command
  ↓
MORAI
```

---

### 4.3 Autoware

Autoware는 오픈소스 자율주행 소프트웨어로, 본 프로젝트의 기본 자율주행 Framework로 사용한다..

Autoware의 기본 구조는 다음과 같다..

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

#### Localization

차량의 현재 위치와 자세를 추정한다다.

주요 활용 정보

- GPS
- IMU
- LiDAR
- Map

---

#### Perception

차량 주변 환경을 인식한다.

주요 인식 대상

- 차량
- 보행자
- 장애물
- 차선
- 신호등

본 프로젝트에서는 Autoware의 Perception 기능을 기본적으로 사용하고, 필요한 기능은 OpenCV를 이용하여 보완한다..

---

#### Planning

현재 차량의 상태와 주변 환경을 기반으로 앞으로 이동해야 할 경로와 행동을 결정한다.

주요 기능

- Global Planning
- Local Planning
- 경로 추종
- 장애물 회피
- 차선 변경
- 신호등 대응
- 정지 판단
- 교차로 주행

---

#### Control

Planning에서 생성된 경로를 차량이 따라갈 수 있도록 제어 명령을 생성한다.

주요 제어 값

- Steering
- Acceleration
- Brake
- Velocity

---

### 4.4 OpenCV

OpenCV는 카메라 영상을 이용하여 추가적인 인지 기능을 구현하고, Autoware의 인지 기능을 보완하기 위해 사용한다..

주요 적용 예정 기능

- 차선 인식
- 신호등 인식
- 정지선 인식
- ROI 설정
- Color Detection
- Threshold
- Edge Detection
- Contour Detection
- Perspective Transform

기본적인 처리 구조는 다음과 같다.

```text
MORAI Camera
     ↓
ROS2 Image Topic
     ↓
OpenCV Node
     ↓
Image Processing
     ↓
Lane / Traffic Light / Stop Line
     ↓
Perception Result
     ↓
Planning / Control
```

---

## 5. 개발 환경

현재 프로젝트의 기본 개발 환경이다.

| 구분 | 사용 환경 |
|---|---|
| OS | Ubuntu 22.04 |
| Simulator | MORAI Simulator |
| Autonomous Driving Framework | Autoware |
| Middleware | ROS2 |
| Image Processing | OpenCV |
| Language | Python |
| Language | C++ |
| Version Control | Git / GitHub |
| IDE | VS Code |

실제 사용 버전은 프로젝트 진행 후 추가한다.

```text
Ubuntu       : 22.04
ROS2         :
Autoware     :
MORAI        :
OpenCV       :
Python       :
C++          :
```

---

## 6. 프로젝트 디렉터리 구조

프로젝트 진행에 따라 변경될 수 있다.

```text
GoGunUbuntu/
│
├── README.md
│
├── src/
│   │
│   ├── perception/
│   │   ├── autoware/
│   │   │   └── Autoware 인지 관련 코드
│   │   │
│   │   └── opencv/
│   │       ├── 차선 인식
│   │       ├── 신호등 인식
│   │       └── 정지선 인식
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
│   └── ROS2 Launch 파일
│
├── maps/
│   └── 지도 관련 파일
│
├── scripts/
│   └── 테스트 및 보조 스크립트
│
├── docs/
│   └── 프로젝트 문서
│
├── images/
│   └── 결과 이미지 및 발표 자료
│
└── results/
    └── 실험 결과 및 주행 데이터
```

---

## 7. 주요 모듈

### 7.1 Localization

차량의 현재 위치와 방향을 추정한다..

```text
GPS / IMU / LiDAR
        ↓
   Localization
        ↓
Current Position
Vehicle Orientation
```

개발 예정 기능

- [ ] 차량 위치 추정
- [ ] 차량 방향 추정
- [ ] Map 연동

---

### 7.2 Perception

센서 데이터를 이용하여 차량 주변 환경을 분석한다.

```text
Camera / LiDAR
      ↓
  Perception
      ↓
Lane
Vehicle
Pedestrian
Obstacle
Traffic Light
Stop Line
```

개발 예정 기능

- [ ] 차선 인식
- [ ] 차량 인식
- [ ] 장애물 인식
- [ ] 신호등 인식
- [ ] 정지선 인식
- [ ] OpenCV 인지 결과 연동

---

### 7.3 OpenCV Perception

Autoware의 인지 기능 중 추가 보완이 필요한 부분을 OpenCV로 구현한다.

#### 차선 인식

```text
Camera Image
      ↓
ROI 설정
      ↓
Color / Gray 변환
      ↓
Threshold
      ↓
Edge Detection
      ↓
Lane Detection
      ↓
차선 중심 계산
```

활용 예정 기능

- ROI Masking
- HSV
- Gray Scale
- Threshold
- Canny Edge Detection
- Hough Transform
- Contour Detection
- Perspective Transform

---

#### 신호등 인식

```text
Camera Image
      ↓
ROI 설정
      ↓
HSV 변환
      ↓
색상 검출
      ↓
신호 상태 판단
```

예상 인식 상태

```text
RED
YELLOW
GREEN
UNKNOWN
```

---

#### 정지선 인식

```text
Camera Image
      ↓
ROI 설정
      ↓
White Color Detection
      ↓
Threshold
      ↓
Contour / Line Detection
      ↓
Stop Line Detection
```

신호등 상태와 정지선 인식 결과를 함께 사용할 수 있다.

```text
Traffic Light = RED
        +
Stop Line = Detected
        ↓
Vehicle Stop
```

---

### 7.4 Planning

인지 결과와 차량 위치 정보를 이용하여 차량이 주행할 경로를 결정한다.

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
- [ ] 경로 추종
- [ ] 장애물 회피
- [ ] 차선 유지
- [ ] 신호등 대응
- [ ] 정지선 대응
- [ ] 목적지 도착 판단

---

### 7.5 Control

Planning에서 생성된 경로를 차량이 따라갈 수 있도록 제어한다.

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

## 8. 프로그램 동작 흐름

전체 프로그램은 다음과 같은 순서로 동작하는 것을 목표로 한다.

```text
MORAI 주행 환경 구성
        ↓
Camera / LiDAR / GPS / IMU
        ↓
ROS2 데이터 전달
        ↓
차량 위치 추정
        ↓
Autoware Perception
        ↓
OpenCV 추가 인지
        ↓
인지 결과 통합
        ↓
Global / Local Planning
        ↓
차량 제어 명령 생성
        ↓
Steering / Accel / Brake
        ↓
MORAI 차량 제어
        ↓
주행 데이터 수집
        ↓
성능 분석
```

---

## 9. 개발 진행 상황

### 환경 구축

- [ ] Ubuntu 개발 환경 구축
- [ ] ROS2 설치
- [ ] MORAI 설치
- [ ] Autoware 설치
- [ ] OpenCV 환경 구성
- [ ] MORAI ↔ ROS2 연결
- [ ] ROS2 ↔ Autoware 연결
- [ ] ROS2 ↔ OpenCV 연결

### Sensor

- [ ] Camera 연결
- [ ] LiDAR 연결
- [ ] GPS 연결
- [ ] IMU 연결

### Localization

- [ ] 차량 위치 추정
- [ ] 차량 방향 추정
- [ ] Map 연동

### Perception

- [ ] 차선 인식
- [ ] 차량 인식
- [ ] 장애물 인식
- [ ] 신호등 인식
- [ ] 정지선 인식
- [ ] OpenCV 인지 결과 연동

### Planning

- [ ] Global Planning
- [ ] Local Planning
- [ ] 장애물 회피
- [ ] 경로 추종
- [ ] 신호등 대응
- [ ] 정지선 대응

### Control

- [ ] Steering
- [ ] Acceleration
- [ ] Brake
- [ ] Velocity Control

### Test

- [ ] 직선 주행
- [ ] 곡선 주행
- [ ] 차선 유지
- [ ] 장애물 회피
- [ ] 신호등 대응
- [ ] 정지선 대응
- [ ] 목적지 주행
- [ ] 전체 자율주행 테스트

---

## 10. 프로젝트 개발 목표

최종적으로 다음과 같은 자율주행 시스템 구현을 목표로 한다.

```text
Start

↓

MORAI 센서 데이터 수신

↓

차량 위치 추정

↓

Autoware 기반 주변 환경 인식

↓

OpenCV 기반
차선 / 신호등 / 정지선 인식

↓

인지 결과 통합

↓

목적지까지 경로 생성

↓

Local Planning

↓

Steering / Accel / Brake 계산

↓

차량 제어

↓

주변 상황 변화 감지

↓

경로 및 속도 재계산

↓

목적지 도착

↓

주행 결과 분석

↓

End
```

---

## 11. 실험 및 평가 항목

프로젝트 결과를 단순히 자율주행 성공 여부만으로 평가하지 않고 정량적인 데이터를 이용하여 분석하는 것을 목표로 한다.

| 평가 항목 | 설명 |
|---|---|
| 주행 성공률 | 목적지까지 정상적으로 주행한 비율 |
| 경로 이탈 횟수 | 계획된 경로를 벗어난 횟수 |
| 충돌 횟수 | 장애물 또는 차량과 충돌한 횟수 |
| 차선 인식률 | 차선을 정상적으로 검출한 비율 |
| 신호등 인식률 | 신호등 상태를 정확히 판단한 비율 |
| 정지 성공률 | 신호등 / 정지선에서 정상 정지한 비율 |
| 주행 시간 | 출발점부터 목적지까지 걸린 시간 |
| 평균 속도 | 전체 주행 평균 속도 |
| 제어 안정성 | 급격한 조향 및 가감속 발생 여부 |

---

## 12. Autoware + OpenCV 성능 비교

OpenCV 기반 추가 인지 기능이 실제 자율주행 시스템 성능 개선에 영향을 주는지 비교한다.

```text
Baseline

Autoware Only

      VS

Improved System

Autoware + OpenCV
```

예상 비교 항목

| 평가 항목 | Autoware Only | Autoware + OpenCV |
|---|---|---|
| 주행 성공률 | 측정 예정 | 측정 예정 |
| 차선 인식률 | 측정 예정 | 측정 예정 |
| 신호등 인식률 | 측정 예정 | 측정 예정 |
| 정지 성공률 | 측정 예정 | 측정 예정 |
| 경로 이탈 횟수 | 측정 예정 | 측정 예정 |
| 충돌 횟수 | 측정 예정 | 측정 예정 |
| 평균 주행 시간 | 측정 예정 | 측정 예정 |

OpenCV 적용 전후의 결과를 비교하여 직접 구현한 기능이 전체 자율주행 성능에 미치는 영향을 분석한다.

---

## 13. 프로젝트 개발 방향

본 프로젝트는 Autoware를 단순히 실행하는 것에 목적을 두지 않는다.

Autoware의 기존 기능을 이용하여 기본 자율주행 시스템을 구성한 후 실제 시뮬레이션 환경에서 주행 테스트를 진행하고, 부족하거나 개선이 필요한 기능을 분석한다.

이후 OpenCV 기반 기능을 추가하여 성능을 개선한다.

```text
Autoware 기반 시스템 구성
        ↓
MORAI 주행 테스트
        ↓
문제점 및 부족한 기능 분석
        ↓
OpenCV 기반 기능 추가
        ↓
시스템 통합
        ↓
재주행 테스트
        ↓
기존 시스템과 성능 비교
        ↓
알고리즘 개선
```

이를 통해 Autoware의 구조를 이해하는 동시에 직접 구현한 영상처리 및 자율주행 알고리즘을 기존 시스템과 연동하는 것을 목표로 한다.

---

## 14. 향후 추가 예정

프로젝트 진행에 따라 다음 내용을 계속 추가할 예정이다.

- 실제 MORAI Sensor 구성
- 실제 ROS2 Topic 목록
- 실제 사용 Autoware Module
- Map 설정 내용
- 차량 설정 내용
- OpenCV 차선 인식 알고리즘
- OpenCV 신호등 인식 알고리즘
- OpenCV 정지선 인식 알고리즘
- Planning 알고리즘
- Control 알고리즘
- 시스템 Architecture 개선
- 주행 테스트 결과
- 주행 데이터
- 인지 성능 분석
- Autoware Only 결과
- Autoware + OpenCV 결과
- 성능 비교 그래프
- 프로젝트 발표 자료

---

##참고

본 README.md는 추후 수정 예정.
