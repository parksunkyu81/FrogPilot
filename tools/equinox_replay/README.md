# 이퀴녹스 재생기

집 PC에서 지난 주행을 다시 보고, 종합 주행 품질 점수를 확인하는 프로그램. 설계와 기준: [pc_replay_design.md](../../docs/equinox/pc_replay_design.md)

## 쓰는 법
1. `run.bat`을 더블클릭한다. 창이 열리고, 창을 닫으면 프로그램도 끝난다. 필요한 패키지가 없으면 이름을 알려 주고 설치할지 묻는다(`y`).
2. 새 주행을 가져오려면 콤마3가 정차 중일 때 실행한다. 읽기만 하고, 연결이 끊기면 다시 이어 받는다.
   - 영상만: `python sync.py`
   - 이 PC에 없는 RLOG까지: `python sync.py --rlog`
3. 창에서 **새로고침**을 누르면 새 로그를 읽고 점수를 매긴다.

## ATC 검사
- 로그의 입력을 차의 ATC 코드에 다시 넣어 회전마다 **합격 / 불합격 / 운전자가 직접 함 / 판정 못 함**을 낸다. 오른쪽 **ATC 회전** 탭은 연 주행, 위쪽 **ATC 검사표**는 모든 주행이다.
- **그때 코드**는 그 주행 때 차에 있던 커밋, **지금 코드**는 이 저장소 폴더의 파일이다. ATC 코드를 고친 뒤 **새로고침**을 누르면 다시 계산하고, 검사표의 '지금 코드로 달라진 회전'에 달라진 것만 나온다.
- **설정을 바꿔 계산해 보기**(ATC 회전 탭)로 목표 속도, 도착 시간, 감속 기울기를 바꿔 볼 수 있다.
- 명령창에서는 `python judge.py`(전체 판정표), `python atc_replay.py`(일치율).

## 지도
휠로 확대, 끌어서 이동, 길을 누르면 그 시점으로 간다. 인터넷을 쓰지 않는다. 지도 파일 `replay_cache/map.sqlite`는 `python mapdata.py`로 다시 만든다(약 4분, 패키지 osmium과 shapely 필요). 다른 PC에는 이 파일만 복사하면 된다.

## 단축키
| 키 | 동작 |
|---|---|
| 스페이스 | 재생 / 멈춤 |
| ← → | 5초 이동 (Shift와 함께: 한 프레임) |
| [ ] | 이전 / 다음 ATC 회전 |

## 파일
| 파일 | 내용 |
|---|---|
| `app.py`, `web/` | 화면. 이 PC에서만 열린다(127.0.0.1) |
| `ingest.py` | RLOG → 화면용 데이터, 영상을 mp4로 변환(화질 그대로) |
| `drive.py` | 구간을 이어 한 주행으로 |
| `atc_inputs.py`, `carcode.py`, `atc_replay.py`, `judge.py` | ATC 검사: 입력 뽑기, 차 코드 불러오기, 재계산, 판정 |
| `mapdata.py` | 지도 만들기와 지나온 위치 이름 |
| `score.py` | 점수와 감점 장면. `python score.py`는 표로 출력 |
| `baseline.npz` | '평소 주행 70점'의 기준. `python score.py --baseline`으로 다시 만들면 **모든 점수가 바뀐다** |
| `sync.py` | 콤마3에서 영상과 로그 복사 |
| `config.py` | 폴더 위치. 노트북에서는 환경 변수 `EQUINOX_BASE`, `EQUINOX_RLOGS`, `EQUINOX_SSH_KEY`로 바꾼다 |

원본 로그는 고치지 않는다. 계산 결과는 `D:/OPENPILOT/replay_cache`에 두며, 지워도 다시 만들어진다(내 점수 `my_scores.json`은 예외, 지도 `map.sqlite`는 위의 방법으로).
