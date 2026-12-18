# 소스 출처 / 결과 근거 / 비교 범위

## 출처

본 폴더는 기존 hyojun 브랜치를 기준으로 하며, 웹 원본은 팀의 Hjb 브랜치 및 12월 16~17일 저장된 프로젝트 백업에서 선별했다. 기존 브랜치나 로컬 실행 중인 파일을 수정하지 않았다.

| 분류 | 원본 / 작업 내용 |
| --- | --- |
| 기존 웹앱 모델 및 자산 | GoGunUbuntu-Hjb-LIVE-integrated.zip, 기존 Hjb의 CSV·그림·모델 |
| 실제 Telemetry / 바인딩 | gogun_dynamic_navigation_source.zip의 bridge, live_panel, live_route_binding. live_panel에서 호출되지 않는 미포함 구형 live_request import만 제외 |
| 웹 UI 복원 | erp42_8501_v4_integration.zip 및 후속 저장 패치의 함수(카탈로그, 정차 후보, 시험 후보, 지도 복구, 시험 일치, 빨간 요청 버튼)를 소스에 순서대로 적용. 최신 로컬 파일과 바이트 동일 여부는 미확인 |
| app.py | 저장된 원본에 8501 map stability patch 적용; 이전 터미널 파일 크기 10,131 bytes와 일치했던 복원본에 DEMO 전용 GOGUN_DEMO_FIXED_SOC 옵션 추가 (최종 로컬 원본 해시 동일성 미확인) |
| 동적 경로 CLI | gogun_dynamic_navigation_patch.zip의 CLI + 저장된 정차 후보 필터 패치. 실제 지도 fingerprint/후보는 로컬에서 생성하며 저장소에 복사하지 않음 |
| V3 주행 실행기 | 원본 erp42_v4_dynamic_drive_trial_v3.py, 111,531 bytes, SHA256 69e4f99872d54c6843bc69c32cd4f15276414698b90c3b9590432d5090d236ad (로그와 일치). 검증 및 수동 승인 코드를 변경하지 않음 |
| 이전 Mission Manager 및 충전 서비스 | gogun_8440_patch_inputs.zip에서 28,591바이트 manager와 충전 노드 추출. guarded manager는 별도 저장 후보. 자동 출발 경로와 승인 조건은 서로 다른 버전이므로 **실행용 기본 엔트리로 사용하지 말 것** |
| 가상 충전 관찰기 | 저장된 city30_virtual_charge_at_goal.py 원본. 특정 과거 목표/리포트에 고정되어 있으므로 동적 목적지용으로 그대로 실행하지 말 것 |
| 새로 작성 | charge_model.py, live_charge_service.py, route_status_observer.py, 오프라인 테스트 및 결과 문서. 대화에 보인 충전 UI의 흐름을 복원하되 원본 전체를 확보하지 못했으므로 명시적으로 재구성. 발표용 DEMO 고정 초기 SOC 옵션도 추가했으며 LIVE/외부 API에는 적용되지 않는다. 실제 ROS 통합 검증 및 최종 로컬 원본 비교 필요 |

맵 원본 라이선스/실행 설정·네트워크 정보·사용자 요청 JSON·안전 latch·실행 로그·거대한 지도/환경 파일 및 백업은 추가 커밋하지 않았다. 기존 데이터는 로컬 검증본을 사용한다.

## 실제 주행 및 도착 성공 기록 (이전 로컬 출력 발췌 요약)

2026-12-16~17, city30_autoware_commissioning_1797429009416998317.json 내용을 출력한 사용자 제공 터미널 기록에서 확인한 과거 결과. 원본 JSON 자체는 이 브랜치에 없으며 다음 값은 수집 기록 요약이다.

| 측정/판정 | 값 |
| --- | --- |
| 주행 시험 버전 | 15-gogun-short-dynamic-destination-sim |
| 웹 목표 ID | 8464 |
| 초기/목표 SOC 요청 | 20 / 80 |
| 실제 이동 거리 | 34.627874835864596 m |
| 주행 중 최고 속도 | 16.642395847019287 km/h |
| 최종 목적지 오차 | 0.49436088983076304 m |
| 최대 경로 오차 | 0.7152676858869731 m |
| 최종 속도 | 0.00006308567712390977 km/h |
| 최종 brake | 1.0 |
| routing_state / stop_trigger | ARRIVED / GOAL_ARRIVED |
| trial_pass / segment_pass / destination_arrived | true / true / true |
| parked_restored / official_stop_restored / pause_ack / producer_restored / original_latch_preserved | 모두 true |
| 해당 요청의 저장 상태 | ROUTE_MATCHED (충전 요청 데이터는 확인; 실제 결제 완료 증거는 없음) |

이 수치는 **이전 개별 시뮬레이션 도착 성공 사례**이지, 모든 V4 목적지에서 동일 결과가 나온다는 의미가 아니다. 이후 시도에서 목표 6671의 경로는 미검토 차로 및 거리 제한으로 차단된 것으로 보고되었다. 그 제한은 제거하지 않았다.

## 이번 커밋에서 직접 검사한 항목

- 전체 추가 Python 파일 문법 검사.
- V3 --self-test: 기존 테스트 묶음 출력 PASS (ROS/차량 미사용).
- 원본 충전 관찰기 --self-test: 13개 오프라인 검사 PASS.
- 새 오프라인 tests/test_workflow.py: 10개 테스트 PASS, 20→80, 36 kWh, 11,520원, 도착 전 결제·실패 리포트·잘못된 목적지·이동 중·오래된 상태 거부.

별도 검증이 필요한 항목: 실제 Streamlit 브라우저 UI, ROS 2 DDS/QoS 통신, 실제 MORAI 주행/충전 UI/모의 결제 통합, 최신 로컬 원본 동등성, 부재한 지도 exporter 빌드와 설치 의존성. 이번 작업 환경에 ROS, MORAI, Streamlit이 없어서 해당 실행은 수행하지 않았다.
