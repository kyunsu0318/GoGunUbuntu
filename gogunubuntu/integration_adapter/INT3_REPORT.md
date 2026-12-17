# STEP INT-3 · Hjb LIVE–ERP42 CITY30 오프라인 통합

2026-12-15 KST · **CONTROL_BLOCKED · DRIVING_PERMITTED=false**

**결과.** Hjb LIVE가 보내는 HTTP 목표 요청을 받아 ERP42의 경로 상태·기하 검사와 Autoware 모의 경로 서비스에 연결하는 어댑터를 구현했다. 합성 지도에서 작업 접수, 경로 수락·거부, 중복, 입력 오류, 통신 실패와 타임아웃을 검증했다. 실제 Hjb CSV 후보 41개는 전부 차단됐다. ERP42 운영 지도와 좌표계·정차 위치를 입증하는 자료가 없어 실제 경로 요청은 계속 차단된다.

분석·시험 기준은 `latest/Hjb`의 `731d446`와 `latest/hyojun`의 `f5adf68`이다. 최종 시험과 지도 판정은 Hjb LIVE와 ERP42 CITY30 자료를 사용했다. Porter2 및 `main/lidar_perception`을 시험에서 제외했다. 기존 [통합 보고서](../INTEGRATION_REPORT.md)와 원본 체크아웃은 그대로 두고, 이번 결과를 이 별도 보고서에 기록했다.

## HTTP 요청과 경로 응답

- Hjb LIVE 서버는 `GET http://127.0.0.1:8765/telemetry`를 폴링한다. 후보는 CSV 또는 임의 고객 생성에서 가져오고, 다음 CSV 점 방향으로 `atan2(dy,dx)`를 계산한다. 전송 본문은 `POST /goal`의 `x,y,yaw,frame_id="map",dispatch`다. 호출 ID·SOC·충전량은 이 본문에 없다. [LIVE 코드](../latest/Hjb/06_GoGun_Live/live_panel.py#L18)
- 원본 브리지는 단일 pending에 넣은 다음 HTTP 200과 `queued:true`를 반환한다. 이 응답은 경로 승인을 관측한 결과가 아니다. 새 어댑터는 `dispatch=false`를 HTTP 200 미리보기로 처리하고 `queued:false, route_accepted:null`을 반환한다. 실제 좌표 미검증 모드에서 `dispatch=true`는 HTTP 409 `coordinate_identity_unverified`이고 모의 서비스를 호출하지 않는다. [기존 브리지](../latest/Hjb/06_GoGun_Live/bridge.py#L37)
- 명시적으로 합성 모드를 선택한 경우, 준비된 시작 자세와 합성 정차점만 서버에서 검증한다. `POST /goal`은 HTTP 202, 작업 ID, `state:queued`, `route_accepted:null`을 반환한다. `GET /jobs/{id}`와 `GET /telemetry`의 `latest_job`에서 나중의 결과를 조회할 수 있다. 원본 UI는 성공 HTTP에 접수 메시지를 표시하며 새 작업 상태 API를 화면에 표시하지 않는다. 원본 UI 수정은 이번 범위에 없었다.
- 모의 요청은 `/api/routing/set_route_points`의 공개 `SetRoutePoints` 필드 구조를 JSON으로 모델링한다. `map` 헤더, fixture 카탈로그의 목표 z·방향에서 만든 quaternion, 빈 경유점, 목표 자동 변경 비허용 옵션을 사용한다. 합성 출발 자세는 별도로 검사하고 요청 본문에 넣지 않는다. 이 서비스는 실제 ROS API에서 현재 자세를 출발로 해석한다. 모의 응답의 `status.success`만 `route_accepted:true/false`를 확정하며, 통신 실패·타임아웃·응답 형식 오류는 값을 `null`로 유지한다. [Autoware SetRoutePoints](https://docs.autoware.org/main/design/autoware-architecture-v1/interfaces/ad-api/list/api/routing/set_route_points/)

## 좌표와 정차점 판정

| 검사 | 결과 |
|---|---|
| Hjb 자료 | 경로 4,231행, 후보 41개. 가상 차고지 `(-3.191398, 1069.876099)`. 전체 CSV의 y 범위는 959.086243–1855.150635다. |
| ERP42 자료 | CITY30 스크립트의 고정 목표는 `(-33.519830207891076, -252.32047135890633)`. CSV 후보를 그대로 `map`으로 해석해 ERP42 기존 `goal_matches`로 비교했을 때 일치 0/41. 최근접 차이는 1,216.645 **원시 좌표 단위**다. 이 계산으로 두 자료가 같은 경로 구간인지, 다른 좌표계인지 결정할 수 없다. |
| 지도 확인 | ERP42 체크아웃에 OSM·PCD·프로젝터 설정이 없다. 코드가 참조하는 지도 원본 지정 JSON, 높이 보정 자료, 승인 lanelet 릴리스와 체크포인트 manifest도 지정된 호스트 경로에서 확인되지 않았다. 지도 빌더의 DX/DY는 빌더의 원본 경로에 한정된 값으로 취급했으며 웹 좌표에 적용하지 않았다. |
| 실제 출발·정차 | CSV 차고지와 실 ERP42 시작 자세 간 대응, 차선 방향·지도 범위·법적 정차 가능 구역·차체 여유·경로 도달 가능성을 확인할 지도 증거가 없다. 승인한 실제 정차점 0개. |
| 합성 출발·정차 | 합성 지도 `synthetic-erp42-int3-v1`에서 신선한 시작 자세 `(2,5)`, 프레임·차선 횡오차·방향을 검사한다. `(10,5)`, `(20,8)`은 승인·연결된 두 목표다. `(15,5)`는 정차 불허로 어댑터에서 거부한다. `(22,12)`는 정차 후보지만 합성 출발지에서 연결되지 않아 모의 서비스가 거부한다. |

[지도 감사 원자료](map_audit.json), [ERP42 지도 빌더](../latest/hyojun/ERP42_CITY30/04_map_planning/build_city_map.py#L12), [ERP42 고정 목적지 검사](../latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py#L69)

## 구현과 ERP42 원본 재사용

- 검토한 ERP42 원본의 SHA-256을 고정하고 AST에서 순수 함수 `goal_matches`, `path_error`, `route_state_name`과 그 보조 함수 `require`만 로드한다. 고정 목표 검사는 실 CSV 감사에 쓰고, `path_error`는 합성 초기 차선 유효성, `route_state_name`은 모의 서비스가 `UNSET`인지 판독하는 데 쓴다. 동적 목표는 합성 카탈로그에서 선택한다. 원본 고정 목적지·lanelet 승인·handoff 및 제어 경로는 우회하거나 수정하지 않았다.
- 중복 처리는 잠금 내에서 수행한다. 별도 `request_id`가 있으면 프로세스 생명주기 동안 해당 ID로 중복을 확인하고, 같은 ID의 다른 목표는 409로 거부한다. 원본 LIVE처럼 ID가 없으면 동일 x/y/yaw를 30초 동안 같은 작업으로 판정한다. 256개 작업 이후 새 작업은 503으로 거절한다. 상태와 중복 키는 오프라인 프로세스 메모리에만 남는다.
- 서비스의 뒤늦은 응답이 타임아웃 상태를 덮어쓰지 않는다. 타임아웃 직후 같은 요청을 다시 보내면 이전 작업을 돌려주며 자동 재전송은 없다. 모의 서비스가 타임아웃 뒤 경로를 수락한 경우도 어댑터의 결과는 미확정으로 남는다.
- 외부로 나가는 경로 연결은 구현에 없다. 모의 서비스는 내부의 인메모리 HTTP 전송 뒤에만 존재하며 ROS·DDS를 초기화하지 않는다. 셸은 loopback TCP 개설 및 Unix 소켓 bind/송신을 제한하므로, 테스트에서는 표준 `HTTPConnection`/서버 핸들러/응답 파서로 직렬화한 HTTP 바이트를 메모리 전송으로 전달했다. 통신 실패는 이 경계에서 연결 거절을 발생시켜 시험했다. 브라우저·TCP 연결이나 실제 ROS 서비스 IPC를 검증한 결과는 아니다.

## 검증 결과

오프라인 자동 시험 10개가 모두 통과했다. 표에는 각 시험에서 검증한 대표 분기를 기록했다.

| 항목 | 관측 결과 |
|---|---|
| 원본 LIVE 호출 | 원본 `kcity.py`에서 제공하는 41개 후보를 LIVE와 같은 JSON으로 재생. 모든 dispatch가 409이며 mock 호출 0건. 원본 `generate_request.py`로 생성한 무작위 고객도 동일하게 차단됨. |
| 합성 요청 2개 | HTTP 202에는 `route_accepted:null`. 별도 작업 조회에서 두 합성 목표 수락. 목표 위치·z·quaternion과 SetRoutePoints 필드 확인. |
| 합성 거부 | 연결되지 않은 후보와 route가 이미 SET인 경우, 접수 뒤 `route_rejected`, `route_accepted:false`. |
| 잘못된 요청 | JSON NaN, 수치 대신 문자열·불리언, 잘못된 frame, 알 수 없는 정차점, 정차 불허·방향 오류 및 클라이언트 출발지 주입을 거부. 오래된 출발지·프레임 불일치·차선 이탈·역방향·비유한 출발지도 mock 호출 없이 거부. |
| 동시 중복 | ID 유무 각각 4개 동시 전송에 작업 1개와 모의 호출 1건. 같은 명시 ID에 다른 좌표를 보내면 409. |
| 실패·타임아웃 | 연결 실패, HTTP 503, 잘못된 응답, deadline 초과를 검증. 시간 초과 이후 모의 서비스의 늦은 수락이 있었으나 작업은 계속 `route_timeout`, `route_accepted:null`. |
| 기존 ERP42 확인 | 원본 `--self-test` 14개 합성 검증 그룹 통과. 원본 주행·DDS·MORAI 런타임 진입점은 실행하지 않음. |

[전체 테스트 로그](test_results.txt)

## 재현 및 생성 파일

```bash
cd /home/a/kcity-team-integration
/usr/bin/python3 -B integration_adapter/map_audit.py
/usr/bin/python3 -B integration_adapter/test_offline.py
/usr/bin/python3 -B latest/hyojun/ERP42_CITY30/10_destination/city30_autoware_continuous_destination.py --self-test
```

브라우저가 준비되고 loopback bind가 허용된 독립 환경에서만 `/usr/bin/python3 -B integration_adapter/adapter.py`로 원본 UI의 HTTP 주소 `127.0.0.1:8765`에 프런트엔드 서버를 열 수 있다. 기본 모드는 preview와 차단 응답만 제공한다. `--fixture`는 명시된 합성 정차점으로 요청한 경우만 작동하므로 원본 Hjb CSV 후보를 교체하거나 보정하는 옵션이 아니다. 원본 UI에는 합성 정차점 입력 채널이 없으므로 긍정 경로 시나리오는 테스트 클라이언트로 실행했다.

| 생성 파일 | 역할 |
|---|---|
| [adapter.py](adapter.py) | LIVE 호환 HTTP 처리, 작업 접수·멱등성·상태 조회 |
| [offline_http.py](offline_http.py) | 표준 HTTP 핸들러와 인메모리 시험 전송, 선택적 loopback 프런트엔드 |
| [mock_route.py](mock_route.py) | 합성 지도·정차점·시작 조건, 모의 SetRoutePoints |
| [city30_checks.py](city30_checks.py) | 검토한 ERP42 순수 함수의 제한된 재사용 |
| [map_audit.py](map_audit.py), [map_audit.json](map_audit.json) | Hjb–ERP42 자료 대조와 결과 |
| [test_offline.py](test_offline.py), [test_results.txt](test_results.txt) | 실제 Hjb 요청 재생·합성 HTTP 통합 검증과 로그 |
| [INT3_REPORT.md](INT3_REPORT.md) | 이번 작업의 최종 보고서 |

미검증 항목은 실제 ERP42 운영 지도·좌표 대응·안전 정차점·경로 도달 가능성, Streamlit 브라우저 실행, 설치된 Autoware 메시지 버전·실제 경로 서비스 전달과 응답이다. 패키지 설치, 빌드, Docker 변경, MORAI 실행, 실제 Autoware 경로 요청, 제어 발행, GitHub push는 수행하지 않았다.
