# Porter2 MORAI–Autoware Integration

## 프로젝트 개요
Porter2 차량 모델 기반 MORAI 시뮬레이터와
Autoware를 ROS2 환경에서 연동하기 위한 프로젝트입니다.

## 주요 개발 내용
- MORAI–Autoware ROS2 인터페이스
- TF 좌표계 연동
- LiDAR 포인트 클라우드 변환
- 지면 분리 및 장애물 인지
- 경로 계획 및 제어 메시지 연동
- 오프라인 안전 제어 검증

## 패키지 구성
| Package | Description |
| --- | --- |
| kcity_autoware_tf_relay | TF 데이터 연동 |
| kcity_lidar_ground_segmentation | LiDAR 지면 분리 |
| kcity_lidar_point_type_bridge | 포인트 클라우드 타입 변환 |
| kcity_planning_control_relay | 계획 및 제어 메시지 연동 |
| lidar_perception | Porter2 LiDAR 장애물 인지 |
| safety_validation | 오프라인 안전 검증 |

## 검증 범위
안전 제어 검증은 오프라인 환경에서 수행되었으며,
실제 차량 주행 안전성을 보증하지 않습니다.
