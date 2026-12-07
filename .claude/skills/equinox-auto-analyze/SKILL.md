---
name: equinox-auto-analyze
description: On-demand drive-log analysis and tuning for the user's comma-pedal Chevrolet Equinox (FrogPilot equinox-custom), driven by the open TASKs on the user's task board. Use when the user asks for "자동 분석", "자동 분석해줘", "로그 분석해서 최적화", or to tune the pedal/coasting from recent drives.
---

# 이퀴녹스 자동 분석과 최적화

사용자가 "자동 분석해줘"라고 하면 이 절차를 처음부터 끝까지 진행한다. 판단 기준은 [requirements.md](requirements.md)이고, 분석 기록은 [tuning-log.md](tuning-log.md)에 남긴다. 둘 다 먼저 읽는다.

## 0. 시작 전 확인
- `requirements.md`와 `tuning-log.md`를 읽는다. 마지막으로 분석한 세그먼트와 지금 코드 값을 확인한다.
- **작업 현황 페이지의 남은 TASK(상태가 대기, 진행, 보류)를 `db_list`로 읽는다. 이번 분석의 기준이 된다.**
  - TASK마다 주행 로그로 진행할 수 있는지 판단한다. 예: 페달 보정은 로그로 진행할 수 있다. 주행 검증 대기 항목은 로그로 확인한다. 차량 CAN 점검은 로그에 CAN이 있으면 진행할 수 있다.
  - 로그로 진행할 수 있는 TASK는 이번 분석에서 다루고, 진행률과 결과를 갱신한다.
  - 로그와 상관없는 TASK나 사용자 승인이 필요한 TASK(예: 새 기능 구현)는 건드리지 않는다. 보고서에 "승인 필요" 또는 "로그와 무관"으로 남겨 둔다.
  - 완료된 TASK라도 `next`에 주행 검증이 적혀 있으면(예: 페달 기본값 변경 후 가속 느낌 확인) 로그로 검증하고 결과를 `notes`에 추가한다.
- 기기에 접속한다: `ssh -i "D:/OPENPILOT/.ssh/id_rsa" -o BatchMode=yes comma@172.30.1.5`.
  - 접속이 안 되면 이유(전원, 네트워크)를 알리고 멈춘다.
- **기기가 주행 중이면 멈춘다.** `pandaStates`의 ignitionLine이나 ignitionCan이 켜져 있고 속도가 0보다 크면 분석하지 않는다.
- 기기 코드가 `origin/equinox-custom`과 같은지 확인한다. 다르면 사용자에게 알린다.

## 1. 새 로그 찾기
- `/data/media/0/realdata`의 세그먼트 가운데 `tuning-log.md`에 없는 것을 찾는다.
- 정차만 있는 세그먼트(최고 속도 < 5km/h)나 페달 명령이 없는 세그먼트는 건너뛴다.
- 새 주행이 없으면 "새 주행 로그가 없습니다"라고 알리고 끝낸다.

## 2. 분석 (기기에서 실행)
- 페달 보정: `python3 selfdrive/debug/equinox_pedal_calib.py <세그먼트들>`
  - 누적 판단을 위해 이전 분석에 쓴 세그먼트도 함께 넣는다. NVMe에 남아 있는 범위에서.
- 탄력주행 지표 스크립트가 생기면(설계 5단계) 같이 실행한다: 10km당 브레이크 횟수, 답답함 비율, 탄력 성공률.
- 무거운 작업은 `nice -n 10`으로 돌린다.

## 3. 판단 기준
바꿔도 되는 값(화이트리스트)만 다룬다.
- `opendbc_repo/opendbc/car/gm/carcontroller.py`의 `EQUINOX_PEDAL_OFFSET_*`, 페달 게인(이퀴녹스 전용), `EQUINOX_PEDAL_RISE_*` / `FALL_*`
- 탄력주행 컨트롤러의 탄력 감속 곡선과 프리셋 값(구현된 뒤)

바꿀 근거로 인정하는 조건
- 속도 구간마다 샘플 200개(10초) 이상, R² > 0.5
- 현재 값과 차이가 5%보다 큼(그보다 작으면 유지)
- 한 번에 값 하나당 **최대 ±15%**만 바꾼다. 더 바꿔야 하면 다음 분석으로 넘긴다
- 지표가 생긴 뒤에는 브레이크 빈도가 늘거나 답답함이 크게 늘어난 변경을 되돌리자고 제안한다

**절대 건드리지 않는 것**: 판다 안전 코드(`opendbc_repo/opendbc/safety`), 페달 최대 0.85, 1km/h 미만 페달 금지, 브레이크와 MAIN 일시정지 로직, 조향, `equinox-custom`에 직접 커밋.

## 4. 제안 만들기
- 근거가 충분하면 `equinox-custom`에서 `equinox-tuning` 브랜치를 만들거나 갱신하고 수정한다.
- 오프라인 확인: 바뀐 값으로 간단한 시뮬레이션을 돌린다(scratchpad). 예: 페달 기본값과 게인이 실측 가속을 재현하는지.
- 커밋 메시지에 근거(세그먼트 수, 구간별 n, R², 이전 값 → 새 값)를 적고 `origin equinox-tuning`에 푸시한다.
  - `equinox-custom`에는 푸시하지 않는다. 기기와 FrogPilot 자동 업데이트가 이 브랜치를 받아 가기 때문이다.

## 5. 보고 (한국어, 쉽고 간결하게)
- 남은 TASK별 결과: 이번에 진행한 것, 진행률 변화, 남은 것(승인 필요 / 로그 부족 / 로그와 무관)
- 분석한 주행: 세그먼트 수, 주행 시간, 페달을 쓴 시간
- 발견: 구간별 정속 페달과 게인, 탄력 감속, 지금 코드 값과의 차이
- 제안: 무엇을 얼마나 바꾸는지, 왜 바꾸는지, 예상 효과
- 위험과 한계: 데이터가 부족한 구간, 확인하지 못한 것
- 마지막 줄: "equinox-custom에 반영할까요?"

## 6. 승인 후 (사용자가 "네"라고 할 때만)
- `equinox-tuning`을 `equinox-custom`에 fast-forward나 merge로 합치고 `origin`에 푸시한다.
- 기기에서 `git pull`을 한다. 기기가 정차 상태일 때만 한다. C++이나 capnp가 바뀌었으면 빌드 규칙(스왑, -j1~2)을 따른다.
- `tuning-log.md`에 날짜, 분석한 세그먼트, 바꾼 값, 근거, 결과(반영 또는 보류)를 추가한다.

## 작업 현황 페이지 (모든 요청에 적용)
사용자가 확인하는 웹페이지: https://claude.ai/artifact/1RksRRn2RXivNUob9YQcaw (artifact slug `0374e2cb-59d5-458e-8ab6-b72481a19fa4`, 원본 HTML은 이 폴더의 `task-board.html`).
- 자동 분석뿐 아니라 **사용자가 요청하는 모든 작업**을 TASK로 기록한다. `db_write`로 `tasks/TASK-NNN` 문서를 만들거나 고친다. 번호는 기존 최댓값 + 1이다(`db_list`로 확인).
- 필드: `requested`(요청일 YYYY-MM-DD), `category`, `title`, `status`(대기 / 진행 / 완료 / 보류), `progress`(0~100), `result`, `ref`(커밋, 파일), `next`(다음 할 일, 사용자 몫이면 "사용자:"로 시작), `notes`, `updated`(갱신일), `checked`(사용자가 페이지에서 체크함. 덮어쓰지 않는다).
- 작업을 시작하면 진행으로 바꾸고, 단계가 끝날 때마다 progress를 올리고, 끝나면 결과와 커밋을 적는다.
- 기존 문서를 고칠 때는 `db_get`으로 version을 읽고 `update`에 ifVersion을 넣는다. `checked`는 건드리지 않는다.
- 자동 분석을 한 번 할 때마다 TASK를 하나 만든다. 예: "자동 분석 2026-12-10".

## 기록
분석할 때마다 결과가 "변경 없음"이어도 `tuning-log.md`에 한 줄은 남긴다. 다음 분석에서 같은 세그먼트를 다시 새 주행으로 세지 않게 하기 위해서다.
