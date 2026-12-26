# 이퀴녹스 재생기

집 PC에서 지난 주행을 다시 보고, 종합 주행 품질 점수를 확인하는 프로그램. 설계와 기준: [pc_replay_design.md](../../docs/equinox/pc_replay_design.md)

## 쓰는 법
1. `run.bat`을 더블클릭한다. 창이 열리고, 창을 닫으면 프로그램도 끝난다.
2. 새 주행을 가져오려면 콤마3가 정차 중일 때 실행한다. 읽기만 하고, 연결이 끊기면 다시 이어 받는다.
   - 영상만: `python sync.py`
   - 이 PC에 없는 RLOG까지: `python sync.py --rlog`
3. 창에서 **새로고침**을 누르면 새 로그를 읽고 점수를 매긴다.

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
| `score.py` | 점수와 감점 장면. `python score.py`는 표로 출력 |
| `baseline.npz` | '평소 주행 70점'의 기준. `python score.py --baseline`으로 다시 만들면 **모든 점수가 바뀐다** |
| `sync.py` | 콤마3에서 영상과 로그 복사 |
| `config.py` | 폴더 위치. 노트북에서는 환경 변수 `EQUINOX_BASE`, `EQUINOX_RLOGS`, `EQUINOX_SSH_KEY`로 바꾼다 |

원본 로그는 고치지 않는다. 계산 결과는 `D:/OPENPILOT/replay_cache`에 두며, 지워도 다시 만들어진다(내 점수 `my_scores.json`은 예외).
