# 0.8.14 주행 화면(HUD) + TmapNDA → FrogPilot 이식 설계 (TASK-076)

작성 2026-12-10. 구현 전 설계서. 기준 코드: 0.8.14 `c52a761f`(equinox-0.8.14-origin), FrogPilot `7565f89c`(equinox-custom).

## 0. 결론

- **가능하고, 0.8.14 화면 코드를 거의 줄 단위로 옮길 수 있다.** 다만 그대로 붙이면 깨지는 곳이 9군데 있어(§1) 그 부분만 어댑터로 바꾼다.
- 구조: TmapNDA 수신은 **새 프로세스 `equinox_nda`** → **새 메시지 `equinoxNavi`**(예약 슬롯 `customReserved14` 재사용) → **새 화면 클래스 `EquinoxHud`**가 그림.
  FrogPilot 순정 HUD와 FrogPilot 위젯 중 겹치는 것은 **이퀴녹스 HUD가 켜졌을 때만 그리지 않음**(코드 삭제 없음 → FrogAi 업데이트 충돌 최소).
- 설정 `EquinoxHud`(기본 켬, 이퀴녹스+콤마 페달에서만 보임)를 끄면 지금 FrogPilot 화면 그대로. 문제가 생겨도 설정 하나로 원복.
- 화면만 바꾸는 단계(U1~U4)와 과속카메라 **감속 제어**(P2)는 분리한다. 화면 단계에서는 차 동작이 하나도 바뀌지 않는다.

## 1. 그대로 옮기면 깨지는 곳 (확인한 사실)

| # | 문제 | 근거 | 대응 |
|---|---|---|---|
| 1 | 화면 크기가 다름. 0.8.14는 EON 1920×1080, 테두리 20 → HUD 1880×1040 기준 픽셀 좌표 하드코딩. 콤마3는 2160×1080, 테두리 30 → 2100×1020 | 0.8.14 `ui.h:18 bdr_s=20`, 주석 "1880 x 1040 HUD"; FrogPilot `ui.h:20 UI_BORDER_SIZE=30` | §4.2 논리 좌표계: 세로 1040에 맞춰 균일 축소(0.981배), 논리 폭 2141. 왼쪽 기준 요소는 그대로, 오른쪽 열은 `width()` 기준이라 오른쪽에 붙음 |
| 2 | 폰트 없음. 0.8.14는 "Open Sans"(파일 동봉)와 "Noto Sans KR"(EON 안드로이드 시스템 폰트)을 씀. FrogPilot에는 Inter만 있음 → 대체 폰트로 그려져 글자 폭이 바뀌고 박스 밖으로 넘침 | 0.8.14 `window.cc:51-53`, `onroad.cc:2384`; FrogPilot `window.cc:12-20`, `selfdrive/assets/fonts` | opensans 3종을 0.8.14에서 복사, Noto Sans KR Regular/Bold 동봉(OFL, 한글 2,350자+영숫자 서브셋), `window.cc`에서 등록. 콤마3 시스템에 한글 폰트가 있는지는 기기에서 확인 필요(§6 V1) |
| 3 | 페달 신호 타일 값이 틀려짐. 0.8.14는 `actuatorsOutput.gas`=콤마 페달 명령(0~0.85). FrogPilot은 `apply_gas`(GM 가스 표 값)를 넣고 페달 명령은 안 보냄 | FrogPilot `gm/carcontroller.py:425 new_actuators.gas = self.apply_gas` | 이퀴녹스+페달일 때만 `new_actuators.gas = interceptor_gas_cmd`. 이 값을 읽는 곳은 저장소에 없음(검색 확인) |
| 4 | 메시지 이름이 다름. 0.8.14 화면이 읽는 `controlsState`의 커스텀 필드(trafficState, applyMaxSpeed, curvSpeed, dynamicTRValue, stopAccelBoostActive, speedBump*), `lateralPlan`(FrogPilot에 없음), `carControl.actuatorsOutput`(FrogPilot은 `carOutput`) | §3 매핑표 | `EquinoxHudData` 어댑터 한 곳에서 FrogPilot 값으로 바꿔 채우고, 그리는 코드는 어댑터만 봄 |
| 5 | 배터리·외기 온도 없음. 콤마3는 배터리가 없고 `batteryPercent`/`ambientTempC`는 DEPRECATED | FrogPilot `log.capnp:567,572` | 온도 칸 전체 삭제(D2 결정) |
| 6 | 신호등: 0.8.14는 빨강/초록(trafficState 1/2). FrogPilot은 `frogpilotPlan.redLight`(빨강만) | `custom.capnp:181` | 신호등 칸 삭제(TASK-088). 같은 값이 실험 모드 칸의 신호등 아이콘으로 나옴 |
| 7 | 그리는 위치 겹침: FrogPilot 순정 MAX/속도, 제한속도 표지, 도로 이름, 앞차 정보, 깜빡이(개구리), 테두리 색, 페달 아이콘, 나침반·날씨·CEM 등 | `annotated_camera.cc:155-159`, `frogpilot_annotated_camera.cc:358-433`, `frogpilot_onroad.cc` | §4.3 숨김 표 |
| 8 | 0.8.14 수신기의 EON 전용 코드: `wpa_cli -p /data/misc/wifi/sockets`(안드로이드), 포트 843 바인드(루트 필요) | `road_speed_limiter.py:195, 1005` | 와이파이 복구 기능 제거(AGNOS는 NetworkManager), 2843만 바인드 |
| 9 | 주행 화면 타일을 눌러 설정을 바꾸면 FrogPilot은 다시 읽지 않음(설정값은 `frogpilot_process`가 요청받을 때만 갱신) | `frogpilot_ui.cc:286 updateToggles()` | 타일 탭 = `params.putNonBlocking` + `frogpilotUIState()->updateToggles()` |

추가 확인 사항: 포트 2843/2899/7713은 FrogPilot 어디에서도 쓰지 않음(The Pond 8082만 사용). `customReserved14`(@140, `0xb057204d7deadf3f`)는 비어 있고 `services.py`에 아직 없음. FrogPilot 주행 화면에는 지도 위젯이 없어 지도 영역 충돌 없음.

## 2. TmapNDA 데이터 경로

```
TmapNDA(폰) --UDP 2843 JSON(road_limit, apilot)--> equinox_nda ──equinoxNavi 10Hz──> UI(EquinoxHud)
            <--UDP 2899 브로드캐스트 'EON:ROAD_LIMIT_SERVICE:v1', echo, GPS 응답--          └─(P2) frogpilot_planner 감속
TmapNDA --HTTP 7713 POST(카카오 경로 좌표)--> equinox_nda --/dev/shm/route_map.bin(원자적 교체)--> UI 경로 지도
```

### 2.1 프로세스 `equinox_nda` (신규 `frogpilot/system/equinox_nda.py`)
- 0.8.14 `road_speed_limiter.py`의 `RoadLimitSpeedServer`, `normalize_road_limit`, `NaviInfo`, `NdaLinkLog`, `SectionLog`, `BumpLog`와 `route_map.py`(`RouteMap`, HTTP 7713)를 **그대로 복사**. 통신 규약을 바꾸지 않으므로 **TmapNDA 앱은 수정 불필요**.
- 바꾸는 것만: ① `wifi_recover`/`wpa_cli` 제거 ② 843 바인드 시도 제거 ③ GPS 요청 응답은 콤마3 GPS(`gpsLocationExternal`, 없으면 `gpsLocation`)를 씀 ④ 발행 메시지를 `roadLimitSpeed` → `equinoxNavi` ⑤ `AtcRunner`(ATC)는 이 단계에서 빼고 P2에서 붙임.
- 등록: `process_config.py`에 `PythonProcess("equinox_nda", "frogpilot.system.equinox_nda", equinox_nda_enabled)`. 조건 = 설정 `EquinoxNda` 켬(기본 켬). 폰이 시동 전에 연결되도록 오프로드에서도 실행(가벼움: 1초 블로킹 소켓 + 10Hz 발행).
- 예외 처리: 수신·파싱 오류는 그 패킷만 버림(0.8.14 동작 유지). 스레드 예외는 로그 후 재시작. 프로세스가 죽어도 manager가 재시작하고, 주행 제어에는 영향 없음(U 단계에서는 아무도 제어에 쓰지 않음).

### 2.2 메시지 `equinoxNavi` (custom.capnp)
`CustomReserved14` 구조체를 **같은 ID 그대로** `EquinoxNavi`로 이름만 바꾸고, `log.capnp`의 `customReserved14 @140` → `equinoxNavi @140`. `services.py`: `"equinoxNavi": (True, 10.)`.
필드(0.8.14 `RoadLimitSpeed`에서 화면이 실제로 쓰는 것 + 신선도):

| 필드 | 형 | 0.8.14 이름 |
|---|---|---|
| active, roadLimitSpeed, isHighway, camType, camLimitSpeed, camLimitSpeedLeftDist, sectionLimitSpeed, sectionLeftDist, camSpeedFactor, bumpLeftDist | Int16/Bool/Float32 | 같음 |
| xTurnInfo, xDistToTurn, tbtMainText, goPosDist, goPosTime, sdiDescr, posRoadName | | 같음 |
| routeMapVersion, routeMapLength, routeMapProgress, miniMapValid, carLat, carLon, carHeading | | 같음 |
| atcType, atcDesiredSpeed, atcTargetSpeed, atcTargetDist, atcTargetTurnInfo | | 같음(P2 전까지 비움) |
| lastPacketAgeS | Float32 | **신규**: 마지막 패킷 이후 초. UI 신선도 판단 |

빼는 것: `routeLat/routeLon/restArea` 목록(화면이 안 씀, 확인함) → 10Hz 로그 크기 증가 방지. 경로 좌표는 `/dev/shm/route_map.bin`만 사용(0.8.14와 같이 `tmp` 작성 후 `os.replace`로 원자적 교체 → UI가 반쯤 쓴 파일을 읽을 일 없음).

## 3. 화면 요소 매핑 (스크린샷 기준)

| 화면 요소 | 0.8.14 함수 / 값 | FrogPilot 값 | 비고 |
|---|---|---|---|
| 날짜·시각(KST) | drawHud | 같음(QDateTime) | |
| CPU·LatA·Fri·SR 줄 | deviceState.cpuUsagePercent, controlsState.latAccelFactor/friction/steerRatio | CPU 표시 삭제(D3), liveTorqueParameters.latAccelFactorFiltered / frictionCoefficientFiltered, liveParameters.steerRatio | D3 결정: 코어 표시 없음 |
| BAT / CPU / AMB 온도 | batteryPercent, cpuTempC, ambientTempC | 없음 | D2 결정: 온도 칸 전체 삭제(drawThermal 옮기지 않음) |
| 신호등 | controlsState.trafficState | 없음 | 삭제(TASK-088): redLight는 실제 빨간불이 아니라 '앞차 없이 모델이 멈추려 함'이고 실험 모드 칸 신호등 아이콘과 같은 값 |
| 페달 신호 | carControl.actuatorsOutput.gas(0~0.85) | carOutput.actuatorsOutput.gas | §1-3 수정 필요 |
| 페달 상태(화살표) | carState gas/brake, 명령 증감 | carState, carOutput, frogpilotCarState.equinoxParkBrake/equinoxFuelCut/equinoxTripFuelCutTime | fuel cut 중이면 나뭇잎과 %(2026-12-29). %는 이번 주행에서 움직인 시간 중 fuel cut이었던 비율. 신호는 CAN 0x3D1 2번 바이트 비트 6(10Hz, 연료 계수기가 멈춘 때와 98% 일치, 로그로 찾음)이고 0.3초 이어지면 켜지고 끝난 뒤 0.5초 더 보인다. 운전자가 브레이크나 가스를 밟는 동안에는 그 아이콘이 나온다. 파킹(ParkBrakeSwActive)이 걸리고 페달을 안 밟으면 D에서는 오토홀드 (A)(미인게이지면 회색). 기어 P에서는 제목이 연료 잔량으로 바뀌고 남은 리터(가득까지 부족한 리터)가 나옴: 12(40)L, 가득 52 L(frogpilotCarState.equinoxFuelLevel, CAN 0x4D1, 2026-12-27; 그전에는 운행시간) |
| 타이어 공기압(온도·CPU·메모리 칸 오른쪽) | 없음(새로 추가, 2026-12-27) | frogpilotCarState.equinoxTirePressureLF/RF/LR/RR (kPa, CAN 0x52A 약 1Hz) | 차 그림과 네 바퀴 psi, 제목 없음. 30 미만 주황, 26 미만 빨강, 값이 없거나 10초 넘게 끊기면 회색 `--`. 바퀴 순서는 GM 저속 CAN 정의를 따른 것으로 계기판과 비교 전 |
| DPF 게이지(타이어 공기압 오른쪽, 모든 기어) | 없음(새로 추가, 2026-12-27) | frogpilotCarState.equinoxDpfRegen/RegenLeft/Soot | `equinox_dpf.py`. 필터 그림의 벌집이 %만큼 차오름: 80 미만 초록, 80부터 노랑, 모르면 회색 `--`. 재생 중에는 주황 그림과 `약 N분 남음`(2026-12-30. 기록된 재생 5번의 평균 510초에서 지난 시간을 뺀 어림값, 넘으면 `곧 끝남`, 처음 볼 때 이미 재생 중이면 `DPF 재생 중`). 시동 때 90% 이상이면 `DPF 재생이 가까워졌습니다`를 한 번 띄운다(소리 없음): 매연량을 아는 재생 3번은 95~97%에서 시작했고, 시동 때 91~93%면 2~6 km 뒤, 80%대면 1~71 km 뒤였다. 재생 여부는 CAN 0x1A1(2번 바이트 비트 3, 40Hz, 재생 3회 로그로 확인). %는 재생이 시작되는 수준을 100으로 본 값(엔진 0x22 336A)이고 CAN에 늘 나오지 않아, 시동 때 한 번 묻고(card.py, FirmwareQueryDone 전에만) 주행 중에는 OBD 기기가 읽는 답을 엿듣기만 한다. 엔진은 재생이 끝난 뒤 3분 동안 옛값(약 90)을 답하므로 185초 동안 쓰지 않는다. 시동 때 묻기는 차에서 확인 전 |
| 운행 요약 팝업(기어 P, 화면 맨 아래 회전 안내 자리) | 없음(새로 추가, 2026-12-27) | frogpilotCarState.equinoxTripMovingTime/Distance/Fuel/FuelCutTime/DpfTime, equinoxDpfRegen, deviceState.startedMonoTime, 설정 EquinoxFuelPrice | `equinox_trip_summary.cc`. 총 운행·정지·운행 시간, 주행 거리, 연비, 연료비와 쓴 연료량 `615원(0.4 L)`, 퓨얼컷 `1분 34초(13%)`(10분부터는 분만, %는 운행 시간 중 비율로 페달 상태 칸과 같음). 이번 주행에서 DPF 재생이 있었을 때만 맨 아래에 `DPF 재생 동작함(12분)`(재생 중이면 `약 4분 남음`) 줄이 더 나온다. 재생 중에는 맨 아래에 노란 줄 `DPF 재생 중 · 끝날 때까지 시동을 끄지 마세요`(2026-12-30). P 1초 뒤 표시, 다른 기어·경고 알림·누르기로 숨김, 시동을 끈 뒤 30초 유지. 2026-12-30부터 이번 주·이번 달 칸과 `브레이크 /10km` 줄(움직일 때 운전자가 밟은 횟수)이 있다: `equinox_trip_history.py`가 주행마다 `/data/log/equinox/trips.jsonl`에 한 줄씩 남기고 합계를 `trip_totals.json`에 쓴다. 같은 합계를 홈 화면 왼쪽의 `equinox_trip_stats.cc`(comma 주행 통계 자리)도 보여 준다. 떠 있는 동안 회전 안내(ATC) 상자, 도로명, 경로 지도는 그리지 않는다. 연료는 CAN 0x3F9 누적값이고 리터 환산(2^-23 L)은 추정이라 계기판과 비교 전 |
| 조향 신호 | actuatorsOutput.steer ×300 | carOutput.actuatorsOutput.torque ×300(STEER_MAX 300) | |
| ACC / LKAS | carControl.enabled/longActive, latActive | 같음(carControl) | |
| TR 값 (제목 = 주행 성향) | controlsState.dynamicTRValue, FollowGapLevel | frogpilotPlan.tFollow, LongitudinalPersonality, frogpilotCarState.trafficModeEnabled | 탭: Traffic→Standard→Relaxed 순환. 세 단계 모두 저장(Traffic은 EquinoxTrafficMode) |
| 페달 강도 | CommaPedalResistance | frogpilotPlan.equinoxPedalLevel, 설정 EquinoxPedalLevel | 탭: LOW/MID/HIGH/AUTO 순환 |
| 자동 출발 | ActiveStopAccelBoost, stopAccelBoostActive | 설정 EquinoxLaunchBoost, frogpilotPlan.equinoxLaunchActive | 탭: 켬/끔 |
| NDA/HDA 배지, "단속카메라 450m" | roadLimitSpeed.isHighway, camType, sdiDescr | equinoxNavi | 방지턱: 0.8.14는 SpeedBumpPlanner가 접근 중일 때만 표시. 그 계획기는 P2라 U2는 TmapNDA 거리(지난 직후 150m 자리표시 제외)로 표시 |
| 속도 패널 100/58/80 | cruiseMaxSpeed / vEgo / applyMaxSpeed | carState.vCruiseCluster / vEgoCluster / frogpilotPlan.vCruise | 맨 아래 = 실제 목표(SLC·CSC·P2 감속 반영) |
| 제한속도 표지 + 거리 | camLimitSpeed, camLimitSpeedLeftDist, section*, roadLimitSpeed | equinoxNavi. NDA가 없으면 frogpilotPlan.slcSpeedLimit | 표지는 하나만 그림 |
| 핸들 아이콘 + 각도 | steeringAngleDeg | carState.steeringAngleDeg | 쉐보레 로고 이미지 복사 |
| 앞차 정보 "32 미터 (목표: 30) / 53 km / 1.99 s" | radarState.leadOne | 같음, 목표 거리는 frogpilotPlan.desiredFollowDistance | 기본 쉐브론(간격에 따라 노랑·주황·빨강) 아래 검정 알약(색 상자는 2026-12-27 제거). FrogPilot 앞차 정보 글자는 숨김 |
| 차선·경로 | drawLaneLines | **FrogPilot model.cc 유지** | 결정 D1 |
| 조향 바(가로) / 신뢰도 공(세로) | drawSteerGauge, drawConfidenceGauge(lateralPlan.dProb) | 없음 | 2026-12-23 복원했다가 2026-12-24 요청으로 설정까지 삭제. 그 자리(실험 모드 칸과 오른쪽 열 사이)는 회전 안내 박스가 쓰고 경로 지도는 오른쪽 맨 아래. FrogPilot 도로명(mapdOut, 콤마 지도·GPS)은 길 안내가 없으면 같은 자리, 길 안내 중에는 박스 바로 위(사이드바를 열면 숨김). 박스 3행의 도로명은 티맵 값. 사이드바를 열면 자리가 좁아 박스는 오른쪽 아래, 지도는 그 위 |
| 경로 지도(오른쪽 위) + "왼쪽 차로로" | route_map.cc, route_zoom.h | /dev/shm/route_map.bin, equinoxNavi, 차선변경 상태 = modelV2.meta.laneChangeState/Direction + frogpilotModelV2.equinox* | lateralPlan 대신 |
| 회전 안내 박스(아이콘·남은 거리·도착·도로명) | drawTurnInfo | equinoxNavi | 아이콘 PNG 7개 복사. 표시할 회전이 없으면(xTurnInfo ≤ 0) 세 줄이 왼쪽 끝부터 더 크게 나옴(2026-12-24). 배경 검정 80%, 방면 노랑·도착 흰색·도로명 하늘색, 카메라 안내는 초록 바탕에 검은 글자(2026-12-24) |
| 깜빡이 띠·차선변경 단계 색, 사각지대 | drawTurnSignals, drawBlindSpot, laneChangeStage | carState blinker/blindspot, frogpilotModelV2.equinoxLaneChangeHoldReason, equinoxAutoLaneChangePending | |
| 경고 배너 | 0.8.14 중앙 경고 | **FrogPilot OnroadAlerts 유지** | 안전 경고는 이식하지 않음 |

## 4. 화면 구조

### 4.1 파일
- 신규 `frogpilot/ui/qt/onroad/equinox_hud.cc/.h`: 0.8.14 `NvgWindow::draw*`를 `EquinoxHud` 클래스 멤버로 옮김(위젯이 아니라 그리기 담당 객체, FrogPilot `HudRenderer`와 같은 방식).
- 신규 `equinox_hud_data.h/.cc`: §3 어댑터. 프레임마다 한 번 채우고 그리기 함수는 이것만 읽음.
- 신규 `equinox_route_map.cc/.h`: 0.8.14 `route_map.cc/.h`, `route_zoom.h`, `paint_profile.h` 복사.
- 자산(U0 완료): 폰트 `frogpilot/assets/fonts/equinox/`(opensans 3종). `selfdrive/assets/fonts/`에 두면 FrogPilot 빌드의 글꼴 변환기(`selfdrive/ui/SConscript`, raylib용)가 모든 ttf를 변환하므로 따로 둠. 이미지 `frogpilot/assets/other_images/equinox/equinox_*.png`(img_nda, img_hda, wheel_chevy, satellite, 회전 아이콘 7종). 0.8.14에서 불러만 오고 그리지 않던 img_lat_icon, img_long, img_tire_pressure, turn_signal_l/r는 옮기지 않음. NotoSansKR은 0.8.14 저장소에도 없음(EON 시스템 글꼴 사용) → V1에서 콤마3 한글 글꼴 확인 후 결정.
- 수정(조건문만 추가): `annotated_camera.cc`(그리기 분기), `frogpilot_annotated_camera.cc`(숨김), `frogpilot_onroad.cc`(테두리), `model.cc`(앞차 쉐브론), `window.cc`(폰트), `frogpilot_ui.cc`(구독 `equinoxNavi`), `SConscript`.

### 4.2 그리기와 좌표계
- `AnnotatedCameraWidget::paintGL`에서 `frogpilot_toggles["equinox_hud"]`가 참이면: `model.draw`(경로) → **`hud.draw` 대신 `equinoxHud.draw`** → `paintFrogPilotWidgets`(숨김 표 적용) 순서.
- `equinoxHud.draw` 안에서 `p.save(); p.translate(border); p.scale(k,k)`, k = 높이/1040(콤마3 0.981). 그리기 코드는 `width()/height()` 대신 논리 크기 `W()/H()`(2141×1040)를 씀 → 0.8.14 좌표 그대로 유효.
- 타일 탭: 화면 좌표를 같은 변환의 역으로 바꿔 판정(0.8.14 `hitPedalTile` 등 그대로).
- 정적 캐시(텍스트 셰이핑, 폰트 표)는 0.8.14 것 유지. 메시지 값이 안 바뀌면 문자열을 다시 만들지 않음.

### 4.3 이퀴녹스 HUD가 켜졌을 때 숨기는 FrogPilot 요소

| 숨김 | 이유 | 유지 |
|---|---|---|
| 순정 MAX·현재 속도(hud.cc) | 속도 패널과 중복 | 경고 배너(OnroadAlerts) |
| FrogPilot 제한속도 표지·출처·대기 제한속도 | 표지 하나만 | 실험 모드 버튼, 화면 녹화·즉시 리플레이 버튼 |
| 도로 이름 | 회전 박스에 있음 | 경로·차선 그리기(model.cc) |
| 앞차 정보 글자(쉐브론은 표시) | 앞차 알약과 중복 | 사각지대 경로 색(model.cc) |
| 개구리 깜빡이, 깜빡이·사각지대·조향 토크 테두리 | 0.8.14 깜빡이 띠 사용(U2: 조향 토크 테두리, U3: 나머지) | 정지 지점·CSC 표시(결정 D4) |
| 페달 아이콘, 나침반, 날씨, 일시정지 아이콘, 정차 타이머, 성향 버튼 | 타일과 자리·뜻 중복 | |

### 4.4 성능
- FrogPilot은 그리기 시간을 이미 기록함(`uiDebug.drawTimeMillis`). 목표: 이퀴녹스 HUD 켜고 프레임당 15ms 이하, UI CPU 코어 100% 지속 없음(0.8.14 스크린샷은 CPU4 100%).
- 0.8.14 `paint_profile` 계측을 같이 옮겨 요소별 시간 확인.

### 4.5 U3 메모
- 차선변경 단계 계산(0.8.14 laneChangeStage): 계획기 상태 = `modelV2.meta.laneChangeState/Direction`(0.8.14 차선변경이 돌면 equinox_desire 값), 대기 이유·자동 대기·보낸 회전 욕구·회전 자동 시작 = `frogpilotModelV2.equinox*`(1초 넘게 안 오거나 `equinoxLaneChangeActive` 거짓이면 안 읽음 → FrogPilot 차선변경일 때는 핸들 밀기/차선변경 중만), 저속 기준 = 설정 EquinoxLaneChangeLowSpeed, 자동 차선변경 = NudgelessLaneChange. 화면마다 한 번 `FrogPilotAnnotatedCameraWidget::updateState`에서 계산해 테두리(FrogPilotOnroadWindow)와 라벨(EquinoxHud)이 같은 값을 씀.
- 회전 중은 모델에 실제로 보낸 회전 욕구(`equinoxDesire`) 기준 → 회전 섀도 모드에서는 안 뜸. 회전 대기·회전 자동 시작·직접 변경 판단의 ATC 종류(atcType)는 P2 전까지 "none"이라, 지금은 차선변경 중·옆 차 대기·공간 없음·자동 대기·핸들 밀기·N km/h+만 나옴.
- 경로 지도 위치: 회전 박스 위 12px, 높이 510(논리 좌표), 실험 모드 버튼 아래 19px보다 위로 가지 않음. 0.8.14 설정 ShowRouteMap 대응 설정은 두지 않음(EquinoxHud를 켜면 항상 표시).
- 지도 배경 파일(`/data/media/0/minimap/`, 약 84MB)이 콤마3에 없음(확인함) → 지금은 경로선만 어두운 바탕에 그려짐. 배경이 필요하면 0.8.14 기기의 파일을 복사.

## 5. 충돌·오류 방지 체크리스트
1. capnp: 구조체 ID와 `@140` 유지, 새 필드는 순서대로 @0부터. `frogpilotPlan` 등 기존 구조체는 건드리지 않음 → 기존 로그·도구 호환.
2. `services.py`에 `equinoxNavi` 하나만 추가. UI는 `frogpilot_ui.cc`의 SubMaster 한 곳에서만 구독(두 곳 구독 시 메시지 소비 꼬임 방지).
3. 신선도: `equinoxNavi`가 2초 넘게 안 오거나 `lastPacketAgeS > 3`이면 NDA 요소(배지·표지·회전 박스·지도) 숨김 → 폰 연결이 끊겨도 옛 정보가 남지 않음.
4. 경로 파일: 버전이 바뀔 때만 읽고, 크기·헤더 검사 실패 시 지도 숨김(UI 크래시 방지). 파일이 없으면 지도만 안 보임.
5. 문자열: TmapNDA 텍스트는 UTF-8로 받아 길이 제한(예: 64자) 후 capnp Text로. QString::fromStdString으로 변환.
6. Qt: 콤마3 FrogPilot도 Qt5라 0.8.14 API(`QString::sprintf` 등) 그대로 컴파일됨. 빌드는 `-Werror`라 경고 없게 옮김(TASK-062에서 FrogPilot UI가 -Werror로 빌드되는 것 확인).
7. 메모리: 폰트 서브셋으로 수 MB 이내. 이미지 캐시는 시작 시 1회 로드.
8. 설정 키: `EquinoxHud`, `EquinoxNda`를 `params_keys.h`에 추가(기존 키 이름과 겹치지 않음). 키가 없으면 기본값 사용.
9. 이퀴녹스+페달이 아닐 때는 설정이 숨겨지고 `equinox_hud`가 거짓 → 다른 차·다른 기기 영향 0.
10. 업데이트 충돌: FrogPilot 파일은 조건문 몇 줄만 추가하고 나머지는 새 파일 → FrogAi 업데이트 rebase 때 충돌 범위가 작음.
11. 기기 정리: 벤치 후 기기 복사본은 같은 턴에 원복(TASK-038/047 재발 방지).

## 6. 구현 순서와 검증

| 단계 | 내용 | 검증 |
|---|---|---|
| U0 (완료, TASK-095) | 폰트·이미지 자산, `equinoxNavi` 스키마, `EquinoxHud`/`EquinoxNda` 설정(둘 다 기본 켬, 아직 읽는 코드 없음) | PC: custom.capnp 로드·EquinoxNavi 주고받기(필드 30개, 같은 ID), log.capnp @140 참조, `services.py` 등록. log.capnp 전체 로드는 이 PC의 pycapnp가 바꾸기 전 car.capnp에서도 죽어서 기기 빌드에서 확인 |
| U1 (완료, TASK-096) | `equinox_nda` 수신기: `frogpilot/system/equinox_nda.py`, 경로 지도 `equinox_route_map.py`, 회전 안내 해석 `frogpilot/controls/lib/equinox_auto_turn_control.py`(0.8.14 그대로, 모드 0 = 끔으로 회전 종류·남은 거리만 씀). 20Hz로 돌고 equinoxNavi는 10Hz로 발행. 로그는 `/data/log/equinox/` | PC: 0.8.14 정규화 규칙 2건, 0.8.14 회전 로그(12-02, 5,622줄) 재생 시 회전 종류 99.9% 일치·남은 거리 중앙값 1.6m, localhost UDP 2843·2899·HTTP 7713 왕복과 발행 값 확인. 기기: 폰 TmapNDA 연결은 남음 |
| U2 (코드 완료, TASK-097) | `frogpilot/ui/qt/onroad/equinox_hud.cc/.h`(그리기), `equinox_hud_data.cc/.h`(§3 어댑터). 왼쪽: 시각·정보줄(LatA·Fri·SR), 상태 타일 8칸, 속도 패널, 제한속도 표지(방지턱·주차 표지, 카메라·구간, 도로 제한속도, NDA가 없으면 FrogPilot 제한속도), NDA/HDA 배지와 안내 배지, 핸들·각도, 앞차 박스(model.cc에서 FrogPilot 쉐브론 대신). 실험 모드 칸은 FrogPilot 것을 핸들 오른쪽(각도 배지 아래 끝 −3px)에, 커브 감속 칸은 같은 크기로 12px 위에. 페달 신호 값 수정(§1-3: 이퀴녹스+페달이면 `actuatorsOutput.gas` = 페달 명령). UI 구독에 `carOutput`·`equinoxNavi` 추가 | 콤마3(오프로드)에서 바뀐 C++ 8개를 빌드와 같은 옵션(-Werror -Wunused -Wshadow)으로 문법 검사 통과(임시 폴더, 기기 코드는 그대로). 같은 때 capnpc로 log.capnp 전체 생성 성공 → U0의 남은 확인 끝. 화면 모양은 기기 빌드 후 벤치에서 확인 필요 |
| U3 (코드 완료, TASK-099) | 오른쪽: 경로 지도(`equinox_route_map.cc/.h`, `equinox_route_zoom.h` = 0.8.14 route_map·route_zoom, 입력만 equinoxNavi·modelV2.meta 차선변경 상태로 바꿈), 회전 안내 박스(아이콘·남은 거리·방면·도착·도로명/카메라 태그), 깜빡이 단계 라벨, 사각지대 붉은 빛·차 표시. 깜빡이 띠는 FrogPilot 30px 테두리의 그 쪽 면 전체를 단계 색으로 깜빡임(0.8.14 띠도 30px). 숨김: 개구리 깜빡이, FrogPilot 깜빡이·사각지대 테두리, 도로 이름. `frogpilotModelV2.equinoxTurnAutoReady @11` 추가(회전 자동 시작 라벨), UI 구독에 `frogpilotModelV2` 추가, UI 링크에 zlib 추가 | 콤마3(오프로드)에서 바뀐 C++ 10개 빌드 옵션 그대로 문법 검사 통과(임시 폴더). 화면 모양·경로 재생은 기기 빌드 후 벤치 |
| U4 (코드 완료, TASK-101) | 타일 탭: TR = 주행 성향 Traffic→Standard→Relaxed(LongitudinalPersonality는 selfdrived가 0.1초마다 읽음, Traffic은 frogpilotUIEvent로 card에 전달), 페달 강도 = EquinoxPedalLevel HIGH→MID→LOW→AUTO(0.8.14 순서), 자동 출발 = EquinoxLaunchBoost 켬/끔. 페달·자동 출발은 설정 다시 읽기 요청(updateToggles)도 보냄. 탭은 FrogPilot 탭 처리(FrogPilotAnnotatedCameraWidget::mousePressEvent)에서 받고, 타일 위치는 HUD가 그릴 때마다 알려 줌(0.5초 넘게 안 그려지면 무시). 탭한 곳은 사이드바 열기로 넘어가지 않음. 그리기 시간 계측: `equinox_paint_profile.h`(0.8.14 paint_profile), HUD가 켜졌을 때만 10초마다 `/data/log/equinox/ui_paint.jsonl`에 단계별 평균·최대 CPU ms와 UI 스레드·프로세스 CPU % | 콤마3(오프로드)에서 바뀐 C++ 8개 문법 검사 통과. 탭 반영·그리기 시간은 기기 빌드 후 벤치. 글리프 캐시(0.8.14 shapedText)는 계측 결과를 보고 필요하면 추가 |
| P2 (코드 완료, TASK-108) | 사용자 결정(2026-12-11): 기본 켬(0.8.14와 같게), 카메라 감속 세기는 설정 0.17~0.20(기본 0.17), TmapNDA 연결 중에는 FrogPilot SLC 목표를 빼기. ① `frogpilot/controls/lib/equinox_speed_limiter.py`: 0.8.14 road_speed_limiter.get_max_speed를 equinoxNavi로 이식(카메라 = 제한속도 95%·바닥 20 km/h, 카메라 6초 전 도달 곡선·시작 +3/유지 10초/해제 +10 km/h, 구간단속 안 95%, 시작 카메라 다리 10초, 고속도로 40 미만·120 초과 무시). 방지턱은 0.8.14 SpeedBumpPlanner를 `equinox_speed_bump.py`로 그대로 복사(20m 전부터 20 km/h, 연속 방지턱 20 유지, 마지막 뒤 25m 해제), 기록 /data/log/equinox/speed_bump.jsonl. ② ATC 상한도 여기서 함께 골라 0.8.14처럼 가장 낮은 상한이 이김(ATC가 이기면 카메라 감속 종료, 방지턱이 이기면 둘 다 종료). ATC 감속 상자·음성은 ATC 상한이 실제로 이길 때만(`EquinoxAtc.finish_slowdown`). ③ frogpilot_vcruise 목표 하나로 추가(계기판 속도 보정은 SLC와 같음). equinoxNavi 0.5초 끊김 시 해제(0.8.14는 3초). ④ 설정(종방향 → Quality of Life, 이퀴녹스 + TmapNDA): Speed Camera Slowdown(`EquinoxCamera`, 기본 켬), Speed Camera Slowdown Rate(`EquinoxCamDecelRate` 17~20). 0.8.14 "자동"(학습 타력 × 0.6)은 학습기가 없어 설정값. ⑤ frogpilotPlan equinoxSpeedCapKph·Source(1 카메라, 2 구간, 3 방지턱, 4 ATC)·LimitKph·LeftDist @61~64(로그 분석용). 알림 없음(0.8.14도 카메라 감속 알림은 꺼져 있었음), HUD 카메라·방지턱 표시는 U2 그대로 | 기기 시나리오 시험 61개(ATC 41 + P2 20) 통과, 실차 미확인 |
| 타력 학습 (코드 완료, TASK-110) | 사용자 요청(2026-12-11): 0.8.14 "자동" 감속 세기를 되살리려 타력 감속 학습기를 이식. ① `frogpilot/controls/lib/equinox_coast_learner.py`: 0.8.14 follow_learner의 타력 절반(속도 칸 10~130 km/h, 오픈파일럿 작동·가스/브레이크 없음·페달 명령 0.01 이하가 1초 이상·10 km/h 이상·횡가속 1 미만일 때 aEgo 평균, 칸당 40개부터 신뢰). 계획기 프로세스 20Hz, 페달 명령은 carOutput.actuatorsOutput.gas, 횡가속은 v²×controlsState.curvature(이 차는 yawRate가 0으로 나오는 구간이 많음). 1분마다 `EquinoxCoastLearn`(0.8.14 CommaFollowLearn 형식)에 저장, 5분마다 /data/log/equinox/coast_learn.jsonl. ② 자동 = ATC 0.85×30~60 km/h 평균(0.15~0.35, 학습 전 0.25, equinox_nda가 1분마다 읽음), 카메라 0.6×같은 평균(0.17~0.20, 학습 전 0.17, 계획기 안의 학습기를 1분마다 읽음). ③ 설정 첫 칸 "Auto"(ATC 10, 카메라 16; 0도 자동), 기본값 Auto(0.8.14와 같음). 기기에는 아직 저장된 값이 없어 업데이트하면 바로 Auto | 기기 시나리오 시험 80개 통과, 실차 미확인 |
| P3 (코드 완료, TASK-112) | ATC 회전 조향. 회전 욕구 자체는 P1(equinox_desire, Turn Steering 설정)과 N1(atcType 전달)로 이미 들어가 있음. 사용자 결정(2026-12-11): 0.8.14 latcontrol_torque DriverHelpFloor의 **내비 회전 부분만** 이식(`frogpilot/controls/lib/equinox_turn_help.py`). 모델에 회전 욕구가 나간 동안 운전자가 회전 쪽으로 1 Nm 이상 돌리면(50 km/h 미만) 조향 명령이 회전 반대쪽을 향하지 못함(0까지는 줄 수 있음), 손을 놓으면(0.5 Nm 미만 0.1초) 또는 50 km/h에서 해제. controlsd에서 LaC.update 결과에 적용(이퀴녹스·토크 제어만, NNFF여도 동일). 회전 욕구는 frogpilotModelV2.equinoxDesire(모델이 받은 값) → Turn Steering이 Shadow(기본)면 동작 안 함. 미이식(사용자 결정): 20 km/h 미만 급커브 돕기·driver_yield_limit(일반 조향 튜닝), 회전 반대쪽 경로 제한(limit_turn_opposite, FrogPilot에 횡방향 MPC 없음), "핸들을 잡아 주세요" | 기기 시험 13개(0.8.14 DriverHelpFloor와 200,000프레임 일치) + 기존 80개 통과, controlsd import 확인, 실차 미확인 |

- V1(해결, U2): 0.8.14의 `opensans_*.ttf` 세 파일은 이름과 달리 Noto Sans KR(Regular/Medium/Bold)이었음(파일 이름표 확인). 이미 동봉되어 있으므로 한글 폰트를 따로 넣지 않음. 0.8.14 화면의 "Open Sans" 글자도 실제로는 이 폰트로 그려졌으므로 `window.cc`에서 "Open Sans" → "Noto Sans KR"로 대체 지정.
- 화면 비교: 같은 입력으로 0.8.14 스크린샷과 나란히 놓고 위치·크기 확인.
- 이 PC는 C 컴파일러가 없어 UI는 콤마3에서 빌드해야 함(-j1, 스왑 파일 금지).

## 8. 깜빡이·TmapNDA 안내 문구·음성 (2026-12-10 추가, TASK-080)

사용자 요구: 깜빡이 좌·우는 0.8.14 표시 기준, TmapNDA 안내 문구도 같이 표시, 음성 메시지는 0.8.14와 동일.

### 8.1 깜빡이 좌·우 (0.8.14 기준)
- 0.8.14 `drawTurnSignals`(화면 테두리 30px 띠, 차선변경 단계별 색), `laneChangeStage`(단계 라벨: 직접 변경, 자동 대기, 옆 차 대기, 공간 없음 등), `drawBlindSpot`을 그대로 옮김.
- 입력: carState.leftBlinker/rightBlinker/leftBlindspot/rightBlindspot, modelV2.meta.laneChangeState/Direction, frogpilotModelV2.equinoxLaneChangeHoldReason / equinoxAutoLaneChangePending / equinoxTurnLatched(TASK-064에서 이미 발행 중).
- 이퀴녹스 HUD가 켜지면 숨김: FrogPilot 개구리 깜빡이, 깜빡이 테두리, 조향 토크 테두리, 영어 알림 "Turning Left/Right"(FrogPilot turningLeft/Right 이벤트).

### 8.2 TmapNDA 안내 문구
두 종류로 나뉨.

| 종류 | 0.8.14 문구(예) | 데이터 | 단계 |
|---|---|---|---|
| 항상 보이는 HUD 문구 | 회전 박스 "초량2동 방면 좌회전", 도착 "15분(23:03) 9.6km", 도로명 "구일로", 배지 "단속카메라 450m", 지도 위 "왼쪽 차로로" | equinoxNavi(tbtMainText, goPosTime/Dist, posRoadName, sdiDescr, camType, xTurnInfo) | U2·U3 (ATC 없이 가능) |
| 가운데 안내 상자(알림) | "좌측 차선으로 이동하세요" + 둘째 줄(깜빡이를 톡 치면 차가 옮깁니다 / 내비 안내 · 직접 옮겨 주세요 / 곧 차가 옮깁니다 / 옆 차가 있어요 · 기다려 주세요 / 옮길 공간이 없어요 / 핸들을 밀면 옮깁니다), "좌회전 준비 / 내비 안내 · 깜빡이를 켜 주세요", "좌회전 중 / 핸들을 잡아 주세요·직접 돌려 주세요", "ATC 회전 감속중 / 목표 속도 N km/h", "좌회전 감속 / 목표 속도 N km/h" | ATC 판단(auto_turn_control.py, atc_desire.py의 AtcLaneGuide·prompt_line2 — 아직 미이식) | N1 (P2·P3 ATC 이후) |

- 가운데 상자: 0.8.14 `OnroadAlerts::paintEvent`의 상자(화면 가운데, 좌우 깜빡이 띠 사이, 내비 안내 = 주황 바탕 검은 글씨, 회전·차선변경 = 초록 바탕 흰 글씨, 옆 차 대기 = 빨강)를 옮겨, 위 알림 종류일 때만 그 모양으로 그림. 나머지 안전 경고는 FrogPilot 배너 그대로.
- 알림 정의: FrogPilotEventName 끝에 0.8.14와 같은 이름(atcBlinkerLeft, atcBlinkerRight, turningIndicatorOn, atcTurnSlowdown, atcSlowdownVoice)으로 추가(기존 이름과 겹치지 않음 확인). 가운데 상자는 알림 종류 문자열("atcBlinkerLeft/…")로 구분하므로 이름을 같게 유지.
- **주의(0.8.14 그대로면 오류):** 0.8.14 알림 함수는 controlsd 안의 전역 변수(PROMPT_STATE, TURN_STATE, SLOWDOWN_STATE, SLOW_VOICE_STATE)를 읽음. FrogPilot은 판단하는 프로세스와 알림을 만드는 selfdrived가 달라 전역 변수가 비어 있게 됨 → 빈 문구·0 km/h. 그래서 이 값들(안내 종류, 둘째 줄, 음성 여부, 회전 보조 문구, 감속 목표·대상)을 메시지 필드로 보내고 알림 함수는 메시지에서 읽도록 바꿈.

### 8.3 음성 (0.8.14와 동일)
0.8.14 한국어 음성 파일과 나오는 때:

| 파일 | 말 | 나오는 때 | 의존 |
|---|---|---|---|
| atc_turn_left_ko / atc_turn_right_ko | 좌회전 / 우회전 깜빡이 변경 | 회전 안내가 뜰 때(약 55m 전) 1번 | ATC(N1) |
| atc_slow_left / right / fork / rotary / toll / uturn / arrive _ko | 좌회전·우회전·갈림길·회전교차로·톨게이트·유턴·목적지 도착 감속 | ATC가 그 안내로 감속을 시작할 때 안내마다 1번 | ATC(N1) |
| steer_required_ko | 핸들을 잡아주세요 (조향제어 일시적으로 사용불가) | 조향 일시 불가 | FrogPilot 같은 이벤트에 연결만 |
| equinox_dpf_start_ko / equinox_dpf_end_ko (0.8.14에 없음, 2026-12-27) | DPF 재생 시작 / DPF 재생 종료 | 재생이 시작될 때·끝날 때 1번, 모든 기어. 처음 볼 때 이미 재생 중이거나 엔진이 꺼져서 멈춘 때는 말하지 않음 | 없음 |
| prompt.wav(0.8.14 파일) | 띵 | 차선 이동 안내가 뜰 때 1번(둘째 줄만 바뀌면 다시 안 울림) | ATC(N1) |

- 옮기지 않음: corner_entry_ko(사용자 결정, 0.8.14 코너 판단 로직이 FrogPilot에 없음), 0.8.14에서도 쓰지 않던 brake_ready_ko, lane_lost_ko, slowing_down_speed(이벤트가 없거나 주석 처리됨, 확인).
- **주의(그대로면 오류):** 0.8.14 wav는 전부 44,100Hz인데 FrogPilot soundd는 48,000Hz·모노·16비트가 아니면 assert로 죽음 → 모든 경고음이 안 나옴. 전부 48kHz 모노로 변환해 넣고, PC에서 soundd 로더로 전부 열어 보는 시험을 둠.
- 등록: FrogPilotAudibleAlert에 @23부터 추가(soundd는 순정·FrogPilot 소리를 한 표에서 번호로 찾음. 순정 0~8, FrogPilot 9~22라 23부터 겹치지 않음). 파일 이름은 `equinox_` 접두어로 테마 소리 폴더와 겹치지 않게 함.
- 재생 규칙: soundd는 순정 알림 소리가 없거나 FrogPilot 알림이 우선일 때만 FrogPilot 소리를 냄 → 위 음성 알림은 우선 표시(hasPriorityAlert)로 보내 다른 소리에 묻히지 않게 함.
- 시동·해제 같은 기본 효과음은 FrogPilot 그대로(요청 시 0.8.14 파일로 교체 가능).

### 8.4 단계 추가
| 단계 | 내용 |
|---|---|
| U3 | 깜빡이 띠·단계 라벨·사각지대(8.1), HUD 문구(8.2 첫 줄) |
| S0 (코드 완료, TASK-103) | 0.8.14 음성 10개 + 안내 띠 음(prompt)을 48kHz로 변환해 `selfdrive/assets/sounds/equinox_*.wav`로 넣고, `FrogPilotSelfdriveState.AudibleAlert`에 `equinox*` @23~33으로 등록(soundd가 한 번씩 재생, 테마 소리 폴더가 덮어쓰지 않게 `equinox_` 접두어). 핸들 음성: 사용자 결정으로 FrogPilot의 조용한 조향 경고(`steerTempUnavailableSilent`, 경고만)일 때만 띵 대신 "핸들을 잡아주세요". 이퀴녹스에서 selfdrived가 그 이벤트를 FrogPilot 이벤트 `equinoxSteerRequired`(@39, 같은 영어 문구·우선순위·시간)로 바꿈. 해제되는 `steerTempUnavailable`(soft disable)은 FrogPilot 그대로. 회전·감속 음성 9개와 prompt는 등록만, ATC(P2)·안내 상자에서 연결 |
| N1 (코드 완료, TASK-105, ATC와 함께) | 사용자 결정(2026-12-11): 0.8.14 자동 회전 제어 모드 0~3 전부 이식, 감속도 0.20 m/s² 고정(설정 0.15~0.35), 기본 끔. ① 설정 `EquinoxAtc`(Off / Lanes / Lanes + Slow / Slow, 0.8.14 AutoTurnControl 0/1/2/3), `EquinoxAtcTurnSpeed`(교차로 회전 목표 15 km/h), `EquinoxAtcDecelRate`(20 = 0.20). Lane Changes → MANAGE 안, TmapNDA 링크가 켜진 이퀴녹스에서만. ② `equinox_nda`가 0.8.14 AtcRunner를 그대로 돌려 equinoxNavi atc* 발행, /data/log/equinox/auto_turn.jsonl 기록. 0.8.14 "자동"(학습한 탄력 감속)은 FrogPilot에 학습기가 없어 설정값 사용. ③ 감속(2·3): `frogpilot/controls/lib/equinox_atc.py`가 0.8.14 _atc_limit(20 km/h 바닥, 15~19 km/h 회전 목표는 그 값)을 FrogPilot 목표 속도 하나로 추가(frogpilot_vcruise, 계기판 속도 보정은 SLC와 같은 방식). equinoxNavi가 0.5초 넘게 끊기면 바로 해제. ④ 차선·회전(1·2): modeld가 atcType·거리를 equinox_desire(0.8.14 DesireHelper)에 넘김(Smart Lane Changes and Turns 필요, 0.5초 끊김 시 빈 값). 회전 조향은 Turn Steering 설정을 따름. ⑤ 알림(FrogPilot 이벤트 @40~45, 한국어): "좌측/우측 차선으로 이동하세요"+둘째 줄(띵), "좌회전/우회전 준비 · 깜빡이를 켜 주세요"(55m 전, 회전 깜빡이 음성), "ATC 회전 감속중 / 목표 속도", "○○ 감속"(음성 7종, 지시마다 1번), "좌회전 중/우회전 중 · 직접 돌려 주세요"(FrogPilot 영어 Turning 대신). 0.8.14 전역 변수로 넘기던 문구는 frogpilotPlan equinoxAtc* 필드로 selfdrived에 전달. 미이식: "좌회전 중"의 "핸들을 잡아 주세요"(0.8.14 controlsd 조향 한계 추적). 이 표의 P2(과속카메라·구간단속·방지턱 감속)는 별도로 남음 |
| 제외 | corner_entry_ko(코너 진입): 사용자 결정으로 이식하지 않음(2026-12-10, TASK-081) |

## 7. 사용자 결정 (2026-12-10, TASK-082)
- **D1 경로 그리기: 결정** FrogPilot 경로 유지(model.cc). 0.8.14 drawLaneLines는 옮기지 않음. 경로 가장자리 색(실험 모드 등)도 그대로 남음.
- **D2 BAT·AMB 자리**: 콤마3에는 배터리·외기 온도 값이 없음. 후보: 차 12V 전압(pandaStates.voltage) / 메모리 사용률 / 그 칸 삭제. **결정(TASK-086에서 정정): 온도 칸 전체 삭제(BAT·CPU·AMB 모두).** 0.8.14 drawThermal은 옮기지 않음. 0.8.14에서는 신호등 칸과 녹화 버튼 자리가 온도 칸 기준으로 계산되지만 둘 다 이식하지 않으므로(신호등 칸 삭제, 녹화는 FrogPilot 버튼) 영향 없음. **추가(2026-12-12, TASK-150·151):** 상태 타일 오른쪽에 TEMP·CPU·MEMORY 세로 칸(색 띠형, 논리 좌표 x 602, 139×272)을 새로 둠. 값과 70/85% 기준은 FrogPilot 사이드바와 같고, 사이드바가 열려 화면이 좁아지면(논리 폭 2000 미만) 숨김. 깜빡이 라벨은 이 칸 오른쪽까지만 커짐. **변경(2026-12-15, TASK-208):** 세로 칸을 없애고 상태 타일 바로 위(12px 간격) 왼쪽 끝에 가로 칸(타일 2칸 폭 278×92)으로 옮김. 타일과 같은 파란 제목 띠에 TEMP·CPU·MEM, 값은 평소 초록(흰색은 잘 안 보였음)·70% 이상 노랑·85% 이상 빨강, 온도는 기기 발열 상태. 세 자리 값은 그 칸만 글자를 줄임. 사이드바가 열리면 숨기는 것은 그대로, 깜빡이 라벨은 다시 타일 그룹 기준(650)으로 커짐.
- **D3 CPU 줄: 결정** 코어별 CPU 사용률 표시 삭제. 위쪽 정보줄은 날짜·시각과 `(LatA:…,Fri:…) SR(…)`만 남음(deviceState.cpuUsagePercent 읽지 않음).
- **D4 FrogPilot 전용 표시**: 정지 지점, 커브 감속(CSC) 표시, 실험 모드 상태를 이퀴녹스 HUD에서도 보일지.
  - 정지 지점: **결정** FrogPilot 정지 표지판 숨김. 0.8.14 신호등 칸도 쓰지 않음(TASK-079 결정을 TASK-088에서 변경). 멈추려 하는 상황은 실험 모드 칸의 신호등 아이콘으로 확인.
  - 커브 감속(CSC): **결정** 유지하되 왼쪽 아래 속도 패널 옆으로 옮김(0.8.14 화면에는 FrogPilot이 기준으로 삼는 MAX 칸이 없음). 학습 중 "Training..." 표시도 같이. **위치 변경(2026-12-12, TASK-153):** 실험 모드 칸 위에서 회전 안내 박스 왼쪽(간격 22)으로 옮기고 실험 모드 칸과 같은 높이에 둠.
  - 실험 모드 상태 칸: **변경(TASK-085)** 숨기지 않고 다른 위치에 유지(이유 아이콘 9종: docs/equinox/cem_icons.html). **위치 결정(TASK-089)**: 핸들 아이콘 오른쪽, 조향 바가 있던 자리(배치도 docs/equinox/hud_layout_cem.html). FrogPilot paintCEMStatus를 그대로 쓰되 위치만 EquinoxHud가 정함(핸들 아이콘 오른쪽 끝 + 간격). 커브 감속 표시는 그 바로 위에 같은 크기(159×159)로, 왼쪽 끝을 맞추고 12px 간격.
