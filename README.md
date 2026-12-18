# 🚗⚡ GoGunUbuntu

### 고군우분투 | 이동식 전기차 충전 자율주행 시스템

**MORAI Simulator + Autoware + ROS 2 기반 자율주행 프로젝트**

## 📌 1. 프로젝트 소개

본 프로젝트는 **MORAI 시뮬레이터와 Autoware를 활용한 이동식 전기차 충전 자율주행 시스템**을 구현하는 것을 목표로 합니다.

전기차 사용자가 충전을 요청하면 이동식 충전 차량이 요청 위치까지 자율주행으로 이동하여 충전 서비스를 제공하고, 충전 완료 후 차고지로 자동 복귀하는 시스템입니다.

### 🎯 최종 목표

**충전 요청 → 차량 배차 → 자율주행 → 목적지 정차 → 충전 → 자동 복귀**

위 전체 과정을 시뮬레이션 환경에서 구현하고 검증합니다.

---

## 🛠️ 2. 개발 환경 및 기술 스택

| 구분 | 기술 |
|---|---|
| 운영체제 | Ubuntu |
| 자율주행 플랫폼 | Autoware |
| 시뮬레이터 | MORAI Simulator |
| 미들웨어 | ROS 2 |
| 개발 언어 | Python / C++ |
| 센서 | LiDAR / Camera |
| 버전 관리 | Git / GitHub |

---

## 🏗️ 3. 시스템 구조 (System Architecture)

### 3.1 전체 시스템 아키텍처

```mermaid
flowchart TD
    A["전기차 사용자<br/>충전 요청 / 위치 / SOC"]
    B["Charging Request Manager<br/>충전 요청 관리"]
    C["Mission Manager<br/>차량 배차 및 미션 관리"]
    D["Autoware<br/>자율주행 시스템"]
    E["MORAI Simulator<br/>가상 주행 환경"]
    F["Charging Manager<br/>충전 시뮬레이션"]
    G["Return Manager<br/>자동 복귀 관리"]

    A --> B
    B --> C
    C -->|목적지 설정| D
    D <-->|센서 및 차량 제어 연동| E
    C -->|도착 확인 후 충전 시작| F
    F -->|충전 완료| G
    G -->|차고지 목적지 설정| D
```

### 3.2 시스템 구성 요소

| 구성 요소 | 주요 역할 |
|---|---|
| Charging Request Manager | 충전 요청 및 배터리 정보 수신 |
| Mission Manager | 차량 배차, 목적지 설정 및 미션 상태 관리 |
| Autoware | 위치추정, 인지, 경로 계획 및 차량 제어 |
| MORAI Simulator | 가상 도로, 차량, 센서 및 장애물 환경 제공 |
| Charging Manager | 충전 시작, 중단, 완료 및 SOC 갱신 |
| Return Manager | 차고지 복귀 명령 및 복귀 상태 관리 |

### 3.3 ROS 2 기반 통신 구조

```mermaid
flowchart TB
    subgraph APP["Service Layer"]
        A["Charging Request Node"]
        B["Mission Manager Node"]
        C["Charging Manager Node"]
    end

    subgraph AUTO["Autoware"]
        D["Localization"]
        E["Perception"]
        F["Planning"]
        G["Control"]
    end

    subgraph BRIDGE["ROS 2 Interface"]
        H["MORAI - Autoware Bridge"]
    end

    subgraph SIM["MORAI Simulator"]
        I["Vehicle Dynamics"]
        J["LiDAR / Camera / GNSS / IMU"]
        K["Road & Obstacles"]
    end

    A --> B
    B -->|Goal / Route Request| F
    B --> C
    J --> H
    H --> D
    H --> E
    D --> F
    E --> F
    F --> G
    G -->|Control Command| H
    H --> I
    K --> J
    I --> J
    H -->|Vehicle State| B
```

※ 위 구조는 목표 아키텍처입니다. 실제 ROS 2 토픽 이름, 메시지 타입, 브리지 구성은 사용하는 MORAI 및 Autoware 버전에 맞춰 확정할 예정입니다.

---

## 🚀 4. 주요 기능

### 4.1 충전 요청 (Charging Request)
- 전기차의 현재 위치 및 배터리 잔량(SOC) 전송
- 충전 요청 접수 및 관리
- 충전 목적지 정보 생성

### 4.2 차량 배차 (Vehicle Dispatch)
- 충전 요청 수신
- 이동식 충전 차량에 미션 할당
- 목적지 설정 및 경로 계획 요청

### 4.3 자율주행 (Autonomous Driving)
- Autoware 기반 위치추정 및 경로 계획
- MORAI 환경에서 차량 주행
- 목적지까지 자율주행 수행

### 4.4 장애물 대응 (Obstacle Detection)
- LiDAR 및 Camera 기반 장애물 인식
- 장애물 감지 시 감속 및 정지
- 안전 조건 충족 시 주행 재개

### 4.5 충전 시뮬레이션 (Charging Simulation)
- 목적지 도착 및 정차 상태 확인
- 가상 충전 프로세스 실행
- 배터리 SOC 갱신
- 충전 완료 및 오류 상태 관리

### 4.6 자동 복귀 (Return to Base)
- 충전 완료 후 복귀 명령 생성
- 차고지 목적지 설정
- 자율주행 복귀 및 대기 상태 전환

---

## 🔄 5. 시스템 동작 흐름

```mermaid
flowchart TD
    A([충전 요청])
    B[차량 배차]
    C[경로 계획]
    D{경로 생성 성공?}
    E[목적지 자율주행]
    F{장애물 감지?}
    G[안전 정지]
    H{목적지 도착?}
    I[차량 정차]
    J[가상 충전 시작]
    K{충전 정상 완료?}
    L[충전 중단 및 오류 처리]
    M[차고지 복귀 경로 계획]
    N[자동 복귀]
    O([대기 상태])

    A --> B --> C --> D
    D -->|Yes| E
    D -->|No| C
    E --> F
    F -->|Yes| G
    G -->|안전 확인| E
    F -->|No| H
    H -->|No| E
    H -->|Yes| I
    I --> J --> K
    K -->|No| L
    K -->|Yes| M
    M --> N --> O
```

※ 경로 재탐색은 재시도 횟수 제한과 실패 시 안전 정지 조건을 추가하여 구현할 예정입니다.

---

## 📋 6. 구현 시나리오

| ID | 시나리오 | 동작 과정 |
|---|---|---|
| S1 | 정상 충전 | 충전 요청 → 이동 → 충전 → 복귀 |
| S2 | 장애물 대응 | 장애물 발견 → 정지 → 안전 확인 → 재출발 |
| S3 | 충전 오류 | 충전 중 오류 발생 → 충전 중단 → 오류 처리 |
| S4 | 경로 재탐색 | 경로 계획 실패 → 재탐색 → 주행 재개 또는 안전 정지 |
| S5 | 위치추정 실패 | 위치추정 이상 감지 → 안전 정지 → 복구 대기 |

### 시나리오별 검증 목표

- **S1:** 충전 요청부터 자동 복귀까지 정상 수행 여부
- **S2:** 장애물 감지 및 안전 정지 기능 검증
- **S3:** 충전 오류 발생 시 충전 중단 및 상태 전환 검증
- **S4:** 경로 계획 실패 시 재탐색 및 실패 대응 검증
- **S5:** 위치추정 신뢰도 저하 시 안전 정지 검증

---

## 📈 7. 개발 계획

### Phase 1. 개발 환경 구축
- [ ] Ubuntu / ROS 2 환경 설정
- [ ] MORAI Simulator 설치 및 실행
- [ ] Autoware 설치 및 실행
- [ ] MORAI–Autoware 통신 인터페이스 구축

### Phase 2. 자율주행 기능 구현
- [ ] 센서 데이터 연동
- [ ] 차량 위치추정
- [ ] 목적지 경로 계획
- [ ] 차량 주행 제어
- [ ] 장애물 인식 및 안전 정지

### Phase 3. 충전 서비스 구현
- [ ] 충전 요청 노드 개발
- [ ] 차량 배차 및 미션 관리
- [ ] 충전 시뮬레이션 개발
- [ ] 자동 복귀 기능 구현

### Phase 4. 통합 테스트
- [ ] S1 정상 충전 시나리오
- [ ] S2 장애물 대응 시나리오
- [ ] S3 충전 오류 시나리오
- [ ] S4 경로 재탐색 시나리오
- [ ] S5 위치추정 실패 시나리오
- [ ] 시스템 성능 평가 및 최적화

---

## 🏁 8. 기대 효과

- MORAI와 Autoware 기반 자율주행 통합 기술 확보
- 이동식 전기차 충전 서비스의 운영 가능성 검증
- 장애물 및 시스템 오류에 대응하는 안전 주행 시스템 개발
- 충전 요청부터 자동 복귀까지 전체 서비스 프로세스 자동화 검증

---

**GoGunUbuntu | Autonomous Mobile EV Charging System**

## 최종 자율주행 충전 프로젝트 결과

[웹앱 · Autoware · MORAI 통합 결과 및 실행 방법](GOGUN_FINAL_DEMO/README.md)
