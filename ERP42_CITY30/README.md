# ERP42 CITY30 자율주행 프로젝트

MORAI + ROS 2 + Autoware 기반 ERP42 자율주행 개발.

10km/h → 20km/h → 30km/h 속도 확대 및 목적지 기반 연속 주행 개발 코드.

## 개발 환경

- Ubuntu 22.04
- ROS 2 Humble
- MORAI Simulator / ERP42
- Autoware / K-City

## 코드 안내

시뮬레이션 개발 및 검증용 소스 모음입니다.
각 코드의 링크를 누르면 원문을 볼 수 있습니다.
분류는 파일명 기준이며, 의존 관계와 최종 성공 버전은 추가 검증이 필요합니다.
기능별 분류 과정에서 원래 파일 위치와 실행 경로가 변경되었으므로 설치 패키지가 아닙니다.

## 01. 환경 구축 및 Launch

- [city30_system_control.launch.xml](01_environment/city30_system_control.launch.xml) — 체크포인트 후보
  - 기존 위치: `autoware/install/autoware_launch/share/autoware_launch/launch/city30_system_control.launch.xml`
- [cyclonedds_city30.xml](01_environment/cyclonedds_city30.xml) — 체크포인트 후보
  - 기존 위치: `morai_ws/config/cyclonedds_city30.xml`
- [apply_city30_dds.py](01_environment/apply_city30_dds.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/apply_city30_dds.py`
- [erp42_adapi.launch.xml](01_environment/erp42_adapi.launch.xml) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_adapi.launch.xml`

## 02. MORAI 차량 연동

- [city_loop_signal_bridge_city30_ready.py](02_vehicle_bridge/city_loop_signal_bridge_city30_ready.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_city/city_loop_signal_bridge_city30_ready.py`
- [morai_grpc_gear_bridge.py](02_vehicle_bridge/morai_grpc_gear_bridge.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_grpc_gear_bridge.py`
- [morai_vehicle_interface_v5.before_actuator.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_actuator.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_actuator.py`
- [morai_vehicle_interface_v5.before_brake.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_brake.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_brake.py`
- [morai_vehicle_interface_v5.before_brake_latch.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_brake_latch.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_brake_latch.py`
- [morai_vehicle_interface_v5.before_candidate.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_candidate.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_candidate.py`
- [morai_vehicle_interface_v5.before_drive_integration.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_drive_integration.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_drive_integration.py`
- [morai_vehicle_interface_v5.before_gear.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_gear.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_gear.py`
- [morai_vehicle_interface_v5.before_interlock.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_interlock.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_interlock.py`
- [morai_vehicle_interface_v5.before_lock_cleanup.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_lock_cleanup.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_lock_cleanup.py`
- [morai_vehicle_interface_v5.before_mode.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_mode.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_mode.py`
- [morai_vehicle_interface_v5.before_preflight.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_preflight.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_preflight.py`
- [morai_vehicle_interface_v5.before_shared_lock.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_shared_lock.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_shared_lock.py`
- [morai_vehicle_interface_v5.before_steer_preview.py](02_vehicle_bridge/morai_vehicle_interface_v5.before_steer_preview.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_steer_preview.py`
- [morai_vehicle_interface_v5.pre_dryrun.py](02_vehicle_bridge/morai_vehicle_interface_v5.pre_dryrun.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.pre_dryrun.py`
- [morai_vehicle_interface_v5.py](02_vehicle_bridge/morai_vehicle_interface_v5.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.py`
- [morai_vehicle_interface_v5_before_shutdown_fix.py](02_vehicle_bridge/morai_vehicle_interface_v5_before_shutdown_fix.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5_before_shutdown_fix.py`
- [morai_vehicle_interface_v5_city30.py](02_vehicle_bridge/morai_vehicle_interface_v5_city30.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5_city30.py`
- [morai_vehicle_interface_v5_city30_deploy.py](02_vehicle_bridge/morai_vehicle_interface_v5_city30_deploy.py) — 현재 저장된 원본
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5_city30_deploy.py`
- [morai_vehicle_interface_v5_city30_failsafe.py](02_vehicle_bridge/morai_vehicle_interface_v5_city30_failsafe.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5_city30_failsafe.py`
- [morai_vehicle_interface_v5_city30_final.py](02_vehicle_bridge/morai_vehicle_interface_v5_city30_final.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5_city30_final.py`
- [morai_vehicle_interface_v5_city30_integrated_parked.py](02_vehicle_bridge/morai_vehicle_interface_v5_city30_integrated_parked.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5_city30_integrated_parked.py`
- [morai_vehicle_interface_v5_city30_parked_producer.py](02_vehicle_bridge/morai_vehicle_interface_v5_city30_parked_producer.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5_city30_parked_producer.py`
- [morai_vehicle_interface_v5_city30_ready.py](02_vehicle_bridge/morai_vehicle_interface_v5_city30_ready.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5_city30_ready.py`
- [morai_vehicle_interface_v5_map_hold.py](02_vehicle_bridge/morai_vehicle_interface_v5_map_hold.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5_map_hold.py`

## 03. 위치 추정 및 센서

- [localization.yaml](03_localization_sensor/localization.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/localization.yaml`
- [city30_velocity_estimator.py](03_localization_sensor/city30_velocity_estimator.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/city30_velocity_estimator.py`
- [morai_localization_bridge_city30_v2.py](03_localization_sensor/morai_localization_bridge_city30_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_localization_bridge_city30_v2.py`
- [morai_velocity_status_bridge_city30_v2.py](03_localization_sensor/morai_velocity_status_bridge_city30_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_velocity_status_bridge_city30_v2.py`

## 04. 지도 및 경로 계획

- [city30_autoware_route_segment.py](04_map_planning/city30_autoware_route_segment.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_route_segment.py`
- [city30_route_speed_snapshot.py](04_map_planning/city30_route_speed_snapshot.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_route_speed_snapshot.py`
- [map.yaml](04_map_planning/map.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/map.yaml`
- [planning.yaml](04_map_planning/planning.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/planning.yaml`
- [erp42_apply_centerline_v2.py](04_map_planning/erp42_apply_centerline_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_apply_centerline_v2.py`
- [erp42_apply_corrected_map.py](04_map_planning/erp42_apply_corrected_map.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_apply_corrected_map.py`
- [erp42_apply_ground_filter.py](04_map_planning/erp42_apply_ground_filter.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_apply_ground_filter.py`
- [erp42_planning_group.launch.xml](04_map_planning/erp42_planning_group.launch.xml) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_planning_group.launch.xml`
- [build_city_map.py](04_map_planning/build_city_map.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_city/build_city_map.py`

## 05. 조향 및 차량 제어

- [erp42_drive_10s.py](05_vehicle_control/erp42_drive_10s.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_drive_10s.py`
- [erp42_forward_tracking_10s.py](05_vehicle_control/erp42_forward_tracking_10s.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_forward_tracking_10s.py`
- [erp42_path_tracking_10s.py](05_vehicle_control/erp42_path_tracking_10s.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_path_tracking_10s.py`
- [erp42_priority_tracking_10s.py](05_vehicle_control/erp42_priority_tracking_10s.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_priority_tracking_10s.py`
- [erp42_speed_aligned_drive.py](05_vehicle_control/erp42_speed_aligned_drive.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_speed_aligned_drive.py`
- [erp42_steering_verify.py](05_vehicle_control/erp42_steering_verify.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_steering_verify.py`
- [city30_demo_speed_tuning.py](05_vehicle_control/city30_demo_speed_tuning.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_city/city30_demo_speed_tuning.py`
- [kcity_drive_authority_policy_v1.py](05_vehicle_control/kcity_drive_authority_policy_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_drive_authority_policy_v1.py`

## 06. 안전 및 제동 시스템

- [city30_apply_guard_owner.py](06_safety/city30_apply_guard_owner.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_apply_guard_owner.py`
- [city30_brake_handoff_lab.py](06_safety/city30_brake_handoff_lab.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_brake_handoff_lab.py`
- [city30_brake_standby.py](06_safety/city30_brake_standby.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_brake_standby.py`
- [city30_commissioning_brake_trial.py](06_safety/city30_commissioning_brake_trial.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_commissioning_brake_trial.py`
- [city30_commissioning_handoff.py](06_safety/city30_commissioning_handoff.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_commissioning_handoff.py`
- [city30_commissioning_handoff_v2.py](06_safety/city30_commissioning_handoff_v2.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_commissioning_handoff_v2.py`
- [city30_commissioning_handoff_v2_1.py](06_safety/city30_commissioning_handoff_v2_1.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_commissioning_handoff_v2_1.py`
- [city30_commissioning_handoff_v3.py](06_safety/city30_commissioning_handoff_v3.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_commissioning_handoff_v3.py`
- [city30_commissioning_handoff_v4.py](06_safety/city30_commissioning_handoff_v4.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_commissioning_handoff_v4.py`
- [city30_commissioning_writer_death_trial.py](06_safety/city30_commissioning_writer_death_trial.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_commissioning_writer_death_trial.py`
- [city30_direct_brake_probe.py](06_safety/city30_direct_brake_probe.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_direct_brake_probe.py`
- [city30_direct_brake_probe_v2.py](06_safety/city30_direct_brake_probe_v2.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_direct_brake_probe_v2.py`
- [city30_direct_brake_probe_v3.py](06_safety/city30_direct_brake_probe_v3.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_direct_brake_probe_v3.py`
- [city30_direct_brake_proof.py](06_safety/city30_direct_brake_proof.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_direct_brake_proof.py`
- [city30_guard_owner_stage.py](06_safety/city30_guard_owner_stage.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_guard_owner_stage.py`
- [city30_isolated_brake_trial.py](06_safety/city30_isolated_brake_trial.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_isolated_brake_trial.py`
- [city30_live_parked_fault.py](06_safety/city30_live_parked_fault.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_live_parked_fault.py`
- [city30_motion_writer_candidate.py](06_safety/city30_motion_writer_candidate.py) — 현재 저장된 원본
  - 기존 위치: `Downloads/city30_motion_writer_candidate.py`
- [city30_parked_integration.py](06_safety/city30_parked_integration.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_parked_integration.py`
- [city30_parked_pause_fault_trial.py](06_safety/city30_parked_pause_fault_trial.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_parked_pause_fault_trial.py`
- [city30_parked_pause_monitor.py](06_safety/city30_parked_pause_monitor.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_parked_pause_monitor.py`
- [city30_parked_pause_service.py](06_safety/city30_parked_pause_service.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_parked_pause_service.py`
- [city30_parked_single_writer.py](06_safety/city30_parked_single_writer.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_parked_single_writer.py`
- [city30_safety_contract_lab.py](06_safety/city30_safety_contract_lab.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_safety_contract_lab.py`
- [city30_single_writer_lab.py](06_safety/city30_single_writer_lab.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_single_writer_lab.py`
- [city30_stationary_handoff (1).py](06_safety/city30_stationary_handoff%20(1).py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_stationary_handoff (1).py`
- [city30_stationary_handoff.py](06_safety/city30_stationary_handoff.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_stationary_handoff.py`
- [erp42_guarded_center_hold.py](06_safety/erp42_guarded_center_hold.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_guarded_center_hold.py`
- [erp42_guarded_drive.py](06_safety/erp42_guarded_drive.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_guarded_drive.py`
- [erp42_guarded_drive_v2.py](06_safety/erp42_guarded_drive_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_guarded_drive_v2.py`
- [erp42_guarded_tracking_10s.py](06_safety/erp42_guarded_tracking_10s.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_guarded_tracking_10s.py`
- [erp42_watchdog_trace_10s.py](06_safety/erp42_watchdog_trace_10s.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_watchdog_trace_10s.py`
- [kcity_actuator_core_v1.py](06_safety/kcity_actuator_core_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_actuator_core_v1.py`
- [kcity_brake_observer_v1.py](06_safety/kcity_brake_observer_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_brake_observer_v1.py`
- [kcity_brake_response_recorder_v1.py](06_safety/kcity_brake_response_recorder_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_brake_response_recorder_v1.py`
- [kcity_brake_ros_isolated_v1.py](06_safety/kcity_brake_ros_isolated_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_brake_ros_isolated_v1.py`
- [kcity_grpc_brake_offline_v1.py](06_safety/kcity_grpc_brake_offline_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_grpc_brake_offline_v1.py`
- [kcity_grpc_ego_brake_prepare_v1.py](06_safety/kcity_grpc_ego_brake_prepare_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_grpc_ego_brake_prepare_v1.py`
- [kcity_grpc_pause_guard_v1.py](06_safety/kcity_grpc_pause_guard_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_grpc_pause_guard_v1.py`
- [kcity_grpc_stationary_brake_test_v1.before_final_recheck.py](06_safety/kcity_grpc_stationary_brake_test_v1.before_final_recheck.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_grpc_stationary_brake_test_v1.before_final_recheck.py`
- [kcity_grpc_stationary_brake_test_v1.before_lock.py](06_safety/kcity_grpc_stationary_brake_test_v1.before_lock.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_grpc_stationary_brake_test_v1.before_lock.py`
- [kcity_grpc_stationary_brake_test_v1.py](06_safety/kcity_grpc_stationary_brake_test_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_grpc_stationary_brake_test_v1.py`
- [kcity_independent_stop_guard_isolated_v1.py](06_safety/kcity_independent_stop_guard_isolated_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_independent_stop_guard_isolated_v1.py`
- [kcity_independent_stop_guard_v1.before_cleanup.py](06_safety/kcity_independent_stop_guard_v1.before_cleanup.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_independent_stop_guard_v1.before_cleanup.py`
- [kcity_independent_stop_guard_v1.before_failover_test.py](06_safety/kcity_independent_stop_guard_v1.before_failover_test.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_independent_stop_guard_v1.before_failover_test.py`
- [kcity_independent_stop_guard_v1.py](06_safety/kcity_independent_stop_guard_v1.py) — 현재 저장된 원본
  - 기존 위치: `morai_ws/tools/kcity_independent_stop_guard_v1.py`
- [kcity_live_brake_roundtrip_diagnostic_v2.py](06_safety/kcity_live_brake_roundtrip_diagnostic_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_live_brake_roundtrip_diagnostic_v2.py`
- [kcity_live_brake_roundtrip_v1.py](06_safety/kcity_live_brake_roundtrip_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_live_brake_roundtrip_v1.py`
- [kcity_live_brake_sustained_v3.before_patch.py](06_safety/kcity_live_brake_sustained_v3.before_patch.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_live_brake_sustained_v3.before_patch.py`
- [kcity_live_brake_sustained_v3.before_sustained_patch.py](06_safety/kcity_live_brake_sustained_v3.before_sustained_patch.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_live_brake_sustained_v3.before_sustained_patch.py`
- [kcity_live_brake_sustained_v3.py](06_safety/kcity_live_brake_sustained_v3.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_live_brake_sustained_v3.py`
- [kcity_live_brake_sustained_v4.py](06_safety/kcity_live_brake_sustained_v4.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_live_brake_sustained_v4.py`
- [kcity_live_owner_watchdog_test_v2.py](06_safety/kcity_live_owner_watchdog_test_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_live_owner_watchdog_test_v2.py`
- [kcity_output_lease_v1.py](06_safety/kcity_output_lease_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_output_lease_v1.py`
- [kcity_owner_crash_watchdog_test_v1.py](06_safety/kcity_owner_crash_watchdog_test_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_owner_crash_watchdog_test_v1.py`
- [kcity_pause_guard_grpc_v3.py](06_safety/kcity_pause_guard_grpc_v3.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_pause_guard_grpc_v3.py`
- [kcity_pause_guard_persistent_v2.py](06_safety/kcity_pause_guard_persistent_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_pause_guard_persistent_v2.py`
- [kcity_persistent_safety_latch_v1.py](06_safety/kcity_persistent_safety_latch_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_persistent_safety_latch_v1.py`
- [kcity_runtime_watchdog_shadow_v1.py](06_safety/kcity_runtime_watchdog_shadow_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_runtime_watchdog_shadow_v1.py`
- [kcity_safe_brake_contract_v1.py](06_safety/kcity_safe_brake_contract_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_safe_brake_contract_v1.py`
- [kcity_safety_supervisor_v1.py](06_safety/kcity_safety_supervisor_v1.py) — 현재 저장된 원본
  - 기존 위치: `morai_ws/tools/kcity_safety_supervisor_v1.py`
- [kcity_shadow_latch_watchdog_integration_v1.py](06_safety/kcity_shadow_latch_watchdog_integration_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_shadow_latch_watchdog_integration_v1.py`
- [morai_guard_relay.py](06_safety/morai_guard_relay.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_guard_relay.py`
- [morai_safety_guard.py](06_safety/morai_safety_guard.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_safety_guard.py`

## 07. 10km/h 주행

- [city30_autoware_commissioning_10kmh.py](07_speed_10kmh/city30_autoware_commissioning_10kmh.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_commissioning_10kmh.py`
- [city30_autoware_commissioning_10kmh_v2.py](07_speed_10kmh/city30_autoware_commissioning_10kmh_v2.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_commissioning_10kmh_v2.py`

## 08. 20km/h 주행

- [city30_autoware_commissioning_20kmh.py](08_speed_20kmh/city30_autoware_commissioning_20kmh.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_commissioning_20kmh.py`

## 09. 30km/h 주행

- [city30_autoware_commissioning_30kmh.py](09_speed_30kmh/city30_autoware_commissioning_30kmh.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_commissioning_30kmh.py`

## 10. 목적지 기반 연속 자율주행

- [city30_autoware_continuous_destination.py](10_destination/city30_autoware_continuous_destination.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_continuous_destination.py`
- [city30_autoware_destination_progress.py](10_destination/city30_autoware_destination_progress.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_destination_progress.py`
- [city30_autoware_destination_progress_v2.py](10_destination/city30_autoware_destination_progress_v2.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_destination_progress_v2.py`
- [city30_autoware_destination_progress_v3.py](10_destination/city30_autoware_destination_progress_v3.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_destination_progress_v3.py`
- [city30_autoware_destination_progress_v4.py](10_destination/city30_autoware_destination_progress_v4.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_destination_progress_v4.py`
- [city30_autoware_destination_progress_v5.py](10_destination/city30_autoware_destination_progress_v5.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_destination_progress_v5.py`
- [erp42_arrival_resume.py](10_destination/erp42_arrival_resume.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_arrival_resume.py`
- [erp42_arrival_test.py](10_destination/erp42_arrival_test.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_arrival_test.py`
- [erp42_continuous_drive.py](10_destination/erp42_continuous_drive.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_continuous_drive.py`

## 11. 목적지 도착 및 가상 충전

- [city30_charging_sequence.py](11_charging/city30_charging_sequence.py) — 현재 저장된 원본
  - 기존 위치: `Downloads/city30_charging_sequence.py`
- [city30_virtual_charge_at_goal.py](11_charging/city30_virtual_charge_at_goal.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_virtual_charge_at_goal.py`
- [erp42_virtual_charging.py](11_charging/erp42_virtual_charging.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_virtual_charging.py`

## 12. 시스템 복구

- [city30_checkpoint.py](12_recovery/city30_checkpoint.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_checkpoint.py`
- [city30_checkpoint_supplement.py](12_recovery/city30_checkpoint_supplement.py) — 현재 저장된 원본
  - 기존 위치: `Downloads/city30_checkpoint_supplement.py`
- [city30_deploy_recovery.py](12_recovery/city30_deploy_recovery.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_deploy_recovery.py`
- [city30_parked_settle_recovery.py](12_recovery/city30_parked_settle_recovery.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_parked_settle_recovery.py`
- [city30_relay_recovery.py](12_recovery/city30_relay_recovery.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_relay_recovery.py`
- [city30_restart.py](12_recovery/city30_restart.py) — 현재 저장된 원본
  - 기존 위치: `Downloads/city30_restart.py`
- [city30_restart_prepare_v2.py](12_recovery/city30_restart_prepare_v2.py) — 현재 저장된 원본
  - 기존 위치: `Downloads/city30_restart_prepare_v2.py`
- [city30_restore_parked_autoware.py](12_recovery/city30_restore_parked_autoware.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_restore_parked_autoware.py`
- [city30_restore_parked_autoware_v2.py](12_recovery/city30_restore_parked_autoware_v2.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_restore_parked_autoware_v2.py`
- [erp42_mpc_recovery_test.py](12_recovery/erp42_mpc_recovery_test.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_mpc_recovery_test.py`
- [kcity_mode_brake_recovery_offline_v1.py](12_recovery/kcity_mode_brake_recovery_offline_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_mode_brake_recovery_offline_v1.py`
- [morai_vehicle_interface_v5.before_status_recovery.py](12_recovery/morai_vehicle_interface_v5.before_status_recovery.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/morai_vehicle_interface_v5.before_status_recovery.py`
- [restore_morai_diagnostics.py](12_recovery/restore_morai_diagnostics.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/restore_morai_diagnostics.py`
- [restore_obstacle_components.py](12_recovery/restore_obstacle_components.py) — 현재 저장된 원본
  - 기존 위치: `morai_ws/tools/restore_obstacle_components.py`

## 13. 기타 개발 및 검증 코드

- [city30_autonomy_e2e_lab.py](13_development/city30_autonomy_e2e_lab.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autonomy_e2e_lab.py`
- [city30_autoware_commissioning.py](13_development/city30_autoware_commissioning.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_commissioning.py`
- [city30_autoware_commissioning_v2.py](13_development/city30_autoware_commissioning_v2.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_commissioning_v2.py`
- [city30_autoware_commissioning_v3.py](13_development/city30_autoware_commissioning_v3.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_autoware_commissioning_v3.py`
- [city30_integrated_relay_stage.py](13_development/city30_integrated_relay_stage.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_integrated_relay_stage.py`
- [city30_integration_stage.py](13_development/city30_integration_stage.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_integration_stage.py`
- [city30_integration_stage2.py](13_development/city30_integration_stage2.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_integration_stage2.py`
- [city30_live_evidence_shadow.py](13_development/city30_live_evidence_shadow.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_live_evidence_shadow.py`
- [city30_relay_e2e_lab.py](13_development/city30_relay_e2e_lab.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_relay_e2e_lab.py`
- [city30_session_v3_lab.py](13_development/city30_session_v3_lab.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_session_v3_lab.py`
- [city30_trial_authority.py](13_development/city30_trial_authority.py) — 체크포인트 후보
  - 기존 위치: `Downloads/city30_trial_authority.py`
- [autoware-awsim.yaml](13_development/autoware-awsim.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/autoware-awsim.yaml`
- [autoware-carla.yaml](13_development/autoware-carla.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/autoware-carla.yaml`
- [autoware-main-e2e.yaml](13_development/autoware-main-e2e.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/autoware-main-e2e.yaml`
- [autoware-main.yaml](13_development/autoware-main.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/autoware-main.yaml`
- [control.yaml](13_development/control.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/control.yaml`
- [dummy_diag_publisher.param.yaml](13_development/dummy_diag_publisher.param.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/dummy_diag_publisher.param.yaml`
- [hardware.yaml](13_development/hardware.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/hardware.yaml`
- [perception.yaml](13_development/perception.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/perception.yaml`
- [system.yaml](13_development/system.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/system.yaml`
- [vehicle.yaml](13_development/vehicle.yaml) — 현재 저장된 원본
  - 기존 위치: `morai_ws/config/diagnostics_morai/vehicle.yaml`
- [morai_command_converter.py](13_development/morai_command_converter.py) — 현재 저장된 원본
  - 기존 위치: `morai_ws/tools/backup/morai_command_converter.py`
- [erp42_corrected_preflight.py](13_development/erp42_corrected_preflight.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_corrected_preflight.py`
- [erp42_corrected_preflight_stage2.py](13_development/erp42_corrected_preflight_stage2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_corrected_preflight_stage2.py`
- [erp42_corrected_preflight_stage2_stable.py](13_development/erp42_corrected_preflight_stage2_stable.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_corrected_preflight_stage2_stable.py`
- [erp42_corrected_preflight_stage3.py](13_development/erp42_corrected_preflight_stage3.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_corrected_preflight_stage3.py`
- [erp42_corrected_preflight_stage4.py](13_development/erp42_corrected_preflight_stage4.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_corrected_preflight_stage4.py`
- [erp42_final_center_hold.py](13_development/erp42_final_center_hold.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_final_center_hold.py`
- [erp42_reset_heading.py](13_development/erp42_reset_heading.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_reset_heading.py`
- [erp42_reset_test_pose.py](13_development/erp42_reset_test_pose.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_reset_test_pose.py`
- [erp42_road_diagnostic_10s.py](13_development/erp42_road_diagnostic_10s.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_road_diagnostic_10s.py`
- [erp42_side_shift_probe.py](13_development/erp42_side_shift_probe.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/erp42_side_shift_probe.py`
- [kcity_arbiter_dryrun_v1.py](13_development/kcity_arbiter_dryrun_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_arbiter_dryrun_v1.py`
- [kcity_arbiter_ros_dryrun_v2.py](13_development/kcity_arbiter_ros_dryrun_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_arbiter_ros_dryrun_v2.py`
- [kcity_arbiter_ros_observer_v1.py](13_development/kcity_arbiter_ros_observer_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_arbiter_ros_observer_v1.py`
- [kcity_authority_monitor_v1.py](13_development/kcity_authority_monitor_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_authority_monitor_v1.py`
- [kcity_candidate_dryrun_v1.py](13_development/kcity_candidate_dryrun_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_candidate_dryrun_v1.py`
- [city30_demo_motion_api.py](13_development/city30_demo_motion_api.py) — 현재 저장된 원본
  - 기존 위치: `morai_ws/tools/kcity_city/city30_demo_motion_api.py`
- [city30_demo_start.py](13_development/city30_demo_start.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_city/city30_demo_start.py`
- [city30_demo_start_v2.py](13_development/city30_demo_start_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_city/city30_demo_start_v2.py`
- [kcity_failover_dryrun_v1.py](13_development/kcity_failover_dryrun_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_failover_dryrun_v1.py`
- [kcity_failover_link_monitor_test_v1.py](13_development/kcity_failover_link_monitor_test_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_failover_link_monitor_test_v1.py`
- [kcity_failover_persistent_v2.py](13_development/kcity_failover_persistent_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_failover_persistent_v2.py`
- [kcity_failover_ros_v1.py](13_development/kcity_failover_ros_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_failover_ros_v1.py`
- [kcity_final_arbiter_shadow_v1.py](13_development/kcity_final_arbiter_shadow_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_final_arbiter_shadow_v1.py`
- [kcity_gear_command_dryrun_v1.py](13_development/kcity_gear_command_dryrun_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_gear_command_dryrun_v1.py`
- [kcity_grpc_command_contract_v1.py](13_development/kcity_grpc_command_contract_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_grpc_command_contract_v1.py`
- [kcity_grpc_pause_adapter_v1.py](13_development/kcity_grpc_pause_adapter_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_grpc_pause_adapter_v1.py`
- [kcity_grpc_pause_real_test_v1.py](13_development/kcity_grpc_pause_real_test_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_grpc_pause_real_test_v1.py`
- [kcity_grpc_pause_real_test_v2.py](13_development/kcity_grpc_pause_real_test_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_grpc_pause_real_test_v2.py`
- [kcity_handover_policy_v2.py](13_development/kcity_handover_policy_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_handover_policy_v2.py`
- [kcity_handover_readiness_v1.py](13_development/kcity_handover_readiness_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_handover_readiness_v1.py`
- [kcity_integration_observer_v1.py](13_development/kcity_integration_observer_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_integration_observer_v1.py`
- [kcity_live_mode_roundtrip_preflight_v1.py](13_development/kcity_live_mode_roundtrip_preflight_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_live_mode_roundtrip_preflight_v1.py`
- [kcity_live_mode_roundtrip_rpc_v1.py](13_development/kcity_live_mode_roundtrip_rpc_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_live_mode_roundtrip_rpc_v1.py`
- [kcity_mode_grpc_integration_v1.py](13_development/kcity_mode_grpc_integration_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_mode_grpc_integration_v1.py`
- [kcity_mode_transition_contract_offline_v1.py](13_development/kcity_mode_transition_contract_offline_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_mode_transition_contract_offline_v1.py`
- [kcity_mode_transition_live_adapter_v1.before_fix.py](13_development/kcity_mode_transition_live_adapter_v1.before_fix.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_mode_transition_live_adapter_v1.before_fix.py`
- [kcity_mode_transition_live_adapter_v1.py](13_development/kcity_mode_transition_live_adapter_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_mode_transition_live_adapter_v1.py`
- [kcity_output_arbiter_shadow_v1.py](13_development/kcity_output_arbiter_shadow_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_output_arbiter_shadow_v1.py`
- [kcity_output_arbiter_shadow_v2.py](13_development/kcity_output_arbiter_shadow_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_output_arbiter_shadow_v2.py`
- [kcity_output_contract_v1.py](13_development/kcity_output_contract_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_output_contract_v1.py`
- [kcity_output_owner_lock_v1.py](13_development/kcity_output_owner_lock_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_output_owner_lock_v1.py`
- [kcity_session_policy_v2.py](13_development/kcity_session_policy_v2.py) — 현재 저장된 원본
  - 기존 위치: `morai_ws/tools/kcity_session_policy_v2.py`
- [kcity_shadow_owner_integrated_v1.py](13_development/kcity_shadow_owner_integrated_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_shadow_owner_integrated_v1.py`
- [kcity_shadow_owner_latch_ros_integration_v1.py](13_development/kcity_shadow_owner_latch_ros_integration_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_shadow_owner_latch_ros_integration_v1.py`
- [kcity_shared_output_arbiter_v1.py](13_development/kcity_shared_output_arbiter_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_shared_output_arbiter_v1.py`
- [kcity_stop_monitor_v1.py](13_development/kcity_stop_monitor_v1.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_stop_monitor_v1.py`
- [kcity_stop_priority_arbiter_v2.py](13_development/kcity_stop_priority_arbiter_v2.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_stop_priority_arbiter_v2.py`
- [kcity_stop_priority_live_observer_v3.before_freshness.py](13_development/kcity_stop_priority_live_observer_v3.before_freshness.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_stop_priority_live_observer_v3.before_freshness.py`
- [kcity_stop_priority_live_observer_v3.before_qos.py](13_development/kcity_stop_priority_live_observer_v3.before_qos.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_stop_priority_live_observer_v3.before_qos.py`
- [kcity_stop_priority_live_observer_v3.before_stop_priority.py](13_development/kcity_stop_priority_live_observer_v3.before_stop_priority.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_stop_priority_live_observer_v3.before_stop_priority.py`
- [kcity_stop_priority_live_observer_v3.py](13_development/kcity_stop_priority_live_observer_v3.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/kcity_stop_priority_live_observer_v3.py`
- [morai_command_converter_copy2.py](13_development/morai_command_converter_copy2.py) — 현재 저장된 원본
  - 기존 위치: `morai_ws/tools/morai_command_converter.py`
- [resume_obstacle_components.py](13_development/resume_obstacle_components.py) — 체크포인트 후보
  - 기존 위치: `morai_ws/tools/resume_obstacle_components.py`

## 최종 주행 핵심 코드

[city30_autoware_continuous_destination.py](10_destination/city30_autoware_continuous_destination.py)

## 주의사항

실제 차량용 안전 검증이 완료된 제품이 아닙니다.
MORAI 시뮬레이션 연구 및 개발 자료입니다.
