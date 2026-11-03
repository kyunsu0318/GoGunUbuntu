## 🚗 장애물 인지 및 대응 시스템 구현 로드맵

### 📌 개발 목표

MORAI Simulator, Autoware, ROS 2를 활용하여 이동식 전기차 충전 차량이 자율주행 중 장애물을 인지하고, 주행 상황에 따라 **감속·정지·회피·재출발**할 수 있는 시스템을 구현합니다.

### 🛠️ 단계별 구현 순서

| 단계 | 구현 기능 | 활용 기술 및 오픈소스 | 구현 목표 |
|---|---|---|---|
| 1 | MORAI LiDAR 데이터 수신 | MORAI-Example-ROS2 | ROS 2 기반 센서 데이터 수신 |
| 2 | 전방 장애물 감지 | ROS 2 / PointCloud2 / Python | 장애물 위치 및 거리 판단 |
| 3 | 장애물 정지 | Autoware Obstacle Stop Planner | 충돌 위험 시 안전 정지 |
| 4 | 장애물 감속 | Autoware Obstacle Cruise / Motion Velocity Planner | 장애물 거리 및 속도에 따른 감속 |
| 5 | 장애물 회피 | Autoware Behavior Path Planner (Avoidance) | 안전한 회피 경로 생성 |
| 6 | 주행 재개 | Autoware + ROS 2 Mission Manager | 안전 조건 확인 후 자율주행 재개 |

---

### 🔧 Phase 1. MORAI LiDAR 센서 연동

**목표:** MORAI에서 생성한 LiDAR 데이터를 ROS 2 환경으로 전달

- [ ] MORAI Simulator 실행
- [ ] ROS 2 통신 환경 확인
- [ ] MORAI LiDAR 센서 활성화
- [ ] PointCloud2 토픽 수신 확인
- [ ] RViz2를 활용한 포인트클라우드 시각화

**활용 오픈소스:** [MORAI-Example-ROS2](https://github.com/MORAI-Autonomous/MORAI-Example-ROS2)

### 🔧 Phase 2. 장애물 인지 기능 구현

**목표:** LiDAR 센서 데이터를 활용하여 전방 장애물의 위치 및 거리 판단

- [ ] ROS 2 장애물 감지 노드 개발
- [ ] PointCloud2 데이터 처리
- [ ] 전방 장애물 후보 검출
- [ ] 장애물과 차량 사이의 거리 계산
- [ ] 장애물 감지 결과 ROS 2 토픽 발행

**활용 기술:** ROS 2, Python, sensor_msgs/PointCloud2, Autoware Perception

### 🔧 Phase 3. 장애물 정지 기능 구현

**목표:** 차량 주행 경로에 장애물이 존재할 경우 충돌을 방지하도록 정지

- [ ] Autoware Obstacle Stop 기능 확인
- [ ] 장애물 인지 데이터와 주행 경로 연동
- [ ] 장애물에 따른 정지 위치 계산
- [ ] 차량 감속 및 정지 제어
- [ ] MORAI 환경에서 정지 성능 검증

**활용 오픈소스:** Autoware Obstacle Stop Planner 또는 설치 버전의 대응 모듈

### 🔧 Phase 4. 장애물 감속 기능 구현

**목표:** 전방 장애물의 위치와 속도를 고려하여 차량 속도를 자동 조절

- [ ] Autoware 속도 계획 모듈 연동
- [ ] 장애물 거리 및 상대 속도 분석
- [ ] 목표 속도 및 감속 궤적 생성
- [ ] 저속 주행 및 차간거리 유지
- [ ] 감속 성능 검증

**활용 오픈소스:** Autoware Obstacle Cruise Planner / Motion Velocity Planner

### 🔧 Phase 5. 장애물 회피 기능 구현

**목표:** 회피 가능한 장애물을 판단하고 안전한 주행 경로 생성

- [ ] Autoware Behavior Path Planner 연동
- [ ] 장애물 위치 및 차선 정보 분석
- [ ] 회피 가능 여부 판단
- [ ] 장애물 회피 경로 생성
- [ ] 회피 경로 추종 및 원래 경로 복귀
- [ ] MORAI 환경에서 회피 주행 검증

**활용 오픈소스:** Autoware Behavior Path Planner (Avoidance Module)

### 🔧 Phase 6. 장애물 제거 후 주행 재개

**목표:** 장애물로 인해 정지한 차량이 안전 조건을 확인한 후 자율주행을 재개

- [ ] 장애물 상태 지속 감시
- [ ] 주행 경로의 안전 여부 확인
- [ ] 위치추정 및 차량 상태 확인
- [ ] Autoware 주행 재개 조건 설정
- [ ] 차량 자동 재출발
- [ ] 정상 경로 복귀 검증

**활용 기술:** Autoware Planning / Control, ROS 2 Mission Manager

---

### 🔄 장애물 대응 시스템 동작 흐름

```mermaid
flowchart TD
    A["MORAI Simulator<br/>LiDAR / Camera"]
    B["ROS 2 센서 데이터 수신"]
    C["Autoware Perception<br/>장애물 인지"]
    D{"장애물 감지?"}
    E["정상 주행"]
    F{"주행 경로 및 충돌 위험 평가"}
    G["감속"]
    H["안전 정지"]
    I["회피 경로 생성 및 검증"]
    J{"안전한 회피 가능?"}
    K["회피 주행"]
    L["장애물 상태 및 안전 조건 확인"]
    M["주행 재개"]

    A --> B --> C --> D
    D -->|No| E
    D -->|Yes| F
    F -->|감속 필요| G
    F -->|정지 필요| H
    F -->|회피 검토| I
    I --> J
    J -->|Yes| K
    J -->|No| H
    G --> L
    H --> L
    K --> M
    L -->|안전 확인| M
    L -->|위험 지속| H
    M --> E
```

※ 실제 Autoware에서는 장애물 정지, 속도 계획, 회피 경로 계획이 여러 모듈에서 병렬 또는 단계적으로 처리될 수 있으며, 위 흐름도는 프로젝트의 논리적 동작을 단순화한 것입니다.

---

### 🧪 장애물 대응 테스트 시나리오

| ID | 테스트 상황 | 예상 동작 |
|---|---|---|
| T1 | 전방에 장애물 없음 | 정상 주행 |
| T2 | 전방에 저속 차량 존재 | 감속 및 안전거리 유지 |
| T3 | 주행 경로에 정지 차량 존재 | 안전 정지 |
| T4 | 회피 가능한 정적 장애물 존재 | 안전 조건 충족 시 회피 주행 |
| T5 | 장애물이 제거됨 | 안전 확인 후 주행 재개 |
| T6 | 회피 경로 확보 불가 | 정지 상태 유지 |

---

### 📊 성능 평가 지표

| 평가 항목 | 측정 지표 |
|---|---|
| 장애물 인지 | 장애물 감지 성공률 |
| 장애물 정지 | 장애물과의 최종 정지 거리 |
| 감속 제어 | 목표 속도 대비 속도 오차 |
| 회피 주행 | 장애물 회피 성공률 |
| 경로 추종 | 회피 경로 대비 횡방향 오차 |
| 주행 재개 | 장애물 제거 후 재출발 성공률 |
| 안전성 | 장애물 충돌 발생 횟수 |

---

### 🔗 참고 오픈소스

- [MORAI-Example-ROS2](https://github.com/MORAI-Autonomous/MORAI-Example-ROS2)
- [MORAI-DriveExample_ROS2](https://github.com/MORAI-Autonomous/MORAI-DriveExample_ROS2)
- [Autoware Universe](https://github.com/autowarefoundation/autoware.universe)
- [Autoware 공식 문서](https://autowarefoundation.github.io/autoware-documentation/main/)

---

### 🎯 최종 목표

**MORAI + Autoware + ROS 2 기반 장애물 인지 및 대응 시스템 구현**

1. MORAI LiDAR 데이터를 이용한 장애물 인지
2. Autoware 기반 장애물 감속 및 안전 정지
3. 안전한 회피 경로 생성 및 자율주행
4. 장애물 제거 후 주행 재개
5. MORAI 시뮬레이션을 통한 장애물 대응 성능 검증

이를 통해 GoGunUbuntu 이동식 전기차 충전 차량이 주행 중 발생하는 다양한 장애물 상황에 대응할 수 있는 자율주행 시스템을 구축합니다.
