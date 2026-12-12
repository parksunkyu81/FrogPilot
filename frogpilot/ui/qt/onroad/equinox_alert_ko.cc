#include "frogpilot/ui/qt/onroad/equinox_alert_ko.h"

#include <utility>
#include <vector>

#include <QHash>
#include <QRegularExpression>

#include "common/params.h"

namespace {

const QHash<QString, QString> &exactTexts() {
  static const QHash<QString, QString> texts = {
    // take over
    {"TAKE CONTROL IMMEDIATELY", "즉시 차량을 직접 제어하세요"},
    {"TAKE CONTROL", "직접 운전하세요"},
    {"Take Control", "핸들을 직접 잡으세요"},
    {"Resume Driving Manually", "수동 운전으로 전환하세요"},
    {"DISENGAGE IMMEDIATELY", "즉시 해제하고 직접 운전하세요"},
    {"openpilot will disengage", "openpilot이 곧 해제됩니다"},
    {"openpilot Unavailable", "openpilot 사용 불가"},
    {"openpilot Canceled", "openpilot 해제됨"},
    {"Turn Exceeds Steering Limit", "커브가 조향 한계를 넘었습니다"},
    {"Steering Assist Temporarily Unavailable", "조향 보조를 일시적으로 사용할 수 없습니다"},
    {"Steering Temporarily Unavailable", "조향을 일시적으로 사용할 수 없습니다"},
    {"Vehicle Steering Time Limit", "차량의 조향 시간 제한에 도달했습니다"},
    {"Steering Off", "조향 꺼짐"},
    {"Press LKAS to resume steering", "LKAS 버튼을 누르면 조향을 다시 시작합니다"},

    // collision
    {"BRAKE!", "브레이크를 밟으세요!"},
    {"Emergency Braking: Risk of Collision", "긴급 제동: 충돌 위험"},
    {"Stock AEB: Risk of Collision", "순정 긴급 제동: 충돌 위험"},
    {"AEB: Risk of Collision", "긴급 제동: 충돌 위험"},
    {"Risk of Collision", "충돌 위험"},

    // driver attention
    {"Pay Attention", "전방을 주시하세요"},
    {"Driver Distracted", "운전자 주의 분산"},
    {"Driver Unresponsive", "운전자 반응 없음"},
    {"Touch Steering Wheel", "핸들을 잡으세요"},
    {"Touch Steering Wheel: No Face Detected", "핸들을 잡으세요: 얼굴이 감지되지 않음"},
    {"Distraction Level Too High", "주의 분산이 너무 잦습니다"},

    // lanes and turns
    {"Lane Departure Detected", "차로 이탈 감지"},
    {"Steer Left to Start Lane Change Once Safe", "안전할 때 핸들을 왼쪽으로 돌려 차로를 변경하세요"},
    {"Steer Right to Start Lane Change Once Safe", "안전할 때 핸들을 오른쪽으로 돌려 차로를 변경하세요"},
    {"Car Detected in Blindspot", "사각지대에 차량이 있습니다"},
    {"Changing Lanes", "차로 변경 중"},
    {"No Lane Available", "이동할 차로가 없습니다"},
    {"Turning Left", "좌회전 중"},
    {"Turning Right", "우회전 중"},

    // driving status
    {"Be ready to take over at any time", "언제든지 직접 운전할 준비를 하세요"},
    {"Always keep hands on wheel and eyes on road", "항상 핸들을 잡고 전방을 주시하세요"},
    {"Hop in and buckle up!", "출발 준비, 안전벨트를 매세요!"},
    {"Human-tested, frog-approved 🐸", "사람이 시험하고 개구리가 인증 🐸"},
    {"Light Turned Green", "신호가 초록불로 바뀌었습니다"},
    {"Lead Departed", "앞차가 출발했습니다"},
    {"Speed limit changed", "제한 속도가 바뀌었습니다"},
    {"Traffic Mode Enabled", "교통 모드 켜짐"},
    {"Traffic Mode Disabled", "교통 모드 꺼짐"},
    {"Brake: Accel Paused", "브레이크: 가속 일시 정지"},
    {"Press Resume to Exit Standstill", "출발하려면 RES 버튼을 누르세요"},
    {"Press Resume to Exit Brake Hold", "브레이크 홀드를 풀려면 RES 버튼을 누르세요"},
    {"Release Brake to Engage", "브레이크에서 발을 떼면 켜집니다"},
    {"Holding at a forced stop", "강제 정차 유지 중"},
    {"Press gas or RES/+ to release", "가속 페달이나 RES/+를 누르면 풀립니다"},
    {"Always On Lateral Isn't Active Yet", "상시 조향이 아직 켜지지 않았습니다"},
    {"Press LKAS, turn cruise off and on, or engage to start steering", "LKAS 버튼을 누르거나 크루즈를 껐다 켜면 조향을 시작합니다"},
    {"Turn cruise off and on, or engage to start steering", "크루즈를 껐다 켜거나 openpilot을 켜면 조향을 시작합니다"},
    {"NNFF Torque Controller loaded with:", "NNFF 토크 제어기 모델:"},

    // cannot engage, or disengages
    {"Press Set to Engage", "SET 버튼을 눌러 켜세요"},
    {"Cancel Pressed", "취소 버튼 눌림"},
    {"Pedal Pressed", "페달 밟음"},
    {"Steering Pressed", "핸들 조작 중"},
    {"Parking Brake Engaged", "주차 브레이크 체결됨"},
    {"Gear not D", "기어가 D가 아닙니다"},
    {"Reverse Gear", "후진 기어"},
    {"Reverse\nGear", "후진\n기어"},
    {"Door Open", "문 열림"},
    {"Seatbelt Unlatched", "안전벨트 미착용"},
    {"Shift to L", "기어를 L로 바꾸세요"},
    {"Braking Unavailable", "감속 사용 불가"},
    {"Braking Unavailable: Shift to L", "감속 사용 불가: 기어를 L로 바꾸세요"},
    {"Slow down to engage", "속도를 줄이면 켤 수 있습니다"},
    {"Speed Too High", "속도가 너무 높습니다"},
    {"Speed too low", "속도가 너무 낮습니다"},
    {"Model uncertain at this speed", "이 속도에서는 주행 모델이 불확실합니다"},
    {"Cruise Is Off", "크루즈 꺼짐"},
    {"Adaptive Cruise Disabled", "어댑티브 크루즈 꺼짐"},
    {"Enable Adaptive Cruise to Engage", "어댑티브 크루즈를 켜야 사용할 수 있습니다"},
    {"Enable Cruise Control to Engage", "크루즈를 켜야 사용할 수 있습니다"},
    {"Enable Main Switch to Engage", "메인 스위치를 켜야 사용할 수 있습니다"},
    {"Electronic Stability Control Active", "차체 자세 제어(ESC) 작동 중"},
    {"Electronic Stability Control Disabled", "차체 자세 제어(ESC) 꺼짐"},
    {"Invalid LKAS setting", "잘못된 LKAS 설정"},
    {"Toggle stock LKAS on or off to engage", "순정 LKAS를 켜거나 꺼야 사용할 수 있습니다"},
    {"System Initializing", "시스템 시작 중"},

    // car faults
    {"Cruise Fault: Restart the Car", "크루즈 오류: 시동을 다시 켜세요"},
    {"Cruise Fault: Restart the car to engage", "크루즈 오류: 시동을 다시 켜야 사용할 수 있습니다"},
    {"LKAS Fault: Restart the Car", "LKAS 오류: 시동을 다시 켜세요"},
    {"LKAS Fault: Restart the car to engage", "LKAS 오류: 시동을 다시 켜야 사용할 수 있습니다"},
    {"Radar Error: Restart the Car", "레이더 오류: 시동을 다시 켜세요"},
    {"Radar Temporarily Unavailable", "레이더를 일시적으로 사용할 수 없습니다"},
    {"Vehicle Sensors Invalid", "차량 센서 값이 올바르지 않습니다"},
    {"Vehicle Sensors Calibrating", "차량 센서 보정 중"},
    {"Drive to Calibrate", "주행하면 보정됩니다"},
    {"Speed Sensors Disagree", "속도 센서 값이 서로 다릅니다"},
    {"Steering is unavailable until they match", "값이 맞을 때까지 조향을 사용할 수 없습니다"},
    {"Unknown Vehicle Variant", "알 수 없는 차량 사양"},
    {"Car Unrecognized", "차량을 인식하지 못했습니다"},
    {"CAN Bus Disconnected", "CAN 통신 끊김"},
    {"CAN Bus Disconnected: Check Connections", "CAN 통신 끊김: 연결을 확인하세요"},
    {"CAN Bus Disconnected: Likely Faulty Cable", "CAN 통신 끊김: 케이블 불량 가능성"},
    {"Controls Mismatch", "제어 상태 불일치"},
    {"Harness Relay Malfunction", "하네스 릴레이 고장"},
    {"Check Hardware", "하드웨어를 확인하세요"},
    {"Excessive Actuation", "과도한 제어 감지"},

    // device and system
    {"Dashcam mode", "블랙박스 모드"},
    {"Dashcam Mode", "블랙박스 모드"},
    {"Dashcam mode for unsupported car", "지원되지 않는 차량: 블랙박스 모드"},
    {"Security Key Not Available", "보안 키를 사용할 수 없습니다"},
    {"WARNING: This branch is not tested", "경고: 검증되지 않은 브랜치입니다"},
    {"Calibration Incomplete", "카메라 보정이 끝나지 않았습니다"},
    {"Calibration in Progress", "카메라 보정 중"},
    {"Calibration Invalid", "카메라 보정 오류"},
    {"Calibration Invalid: Remount Device & Recalibrate", "카메라 보정 오류: 장치를 다시 장착하고 보정하세요"},
    {"Device Remount Detected: Recalibrating", "장치 위치 변경 감지: 다시 보정 중"},
    {"Remount Detected: Recalibrating", "장치 위치 변경 감지: 다시 보정 중"},
    {"Device Fell Off Mount", "장치가 거치대에서 떨어졌습니다"},
    {"Camera Malfunction", "카메라 고장"},
    {"Camera Malfunction: Reboot Your Device", "카메라 고장: 장치를 재부팅하세요"},
    {"Camera Frame Rate Low", "카메라 프레임 속도 낮음"},
    {"Camera Frame Rate Low: Reboot Your Device", "카메라 프레임 속도 낮음: 장치를 재부팅하세요"},
    {"Reboot your Device", "장치를 재부팅하세요"},
    {"Fan Malfunction", "팬 고장"},
    {"Likely Hardware Issue", "하드웨어 문제일 수 있습니다"},
    {"Possible Hardware Issue", "하드웨어 문제일 수 있습니다"},
    {"Sensor Data Invalid", "센서 데이터 오류"},
    {"System Overheated", "시스템 과열"},
    {"System Lagging", "시스템 지연"},
    {"Selfdrive Process Lagging: Reboot Your Device", "주행 프로세스 지연: 장치를 재부팅하세요"},
    {"Out of Storage", "저장 공간 부족"},
    {"Low Battery", "배터리 부족"},
    {"Low Memory", "메모리 부족"},
    {"Low Memory: Reboot Your Device", "메모리 부족: 장치를 재부팅하세요"},
    {"High CPU Usage", "CPU 사용량 높음"},
    {"Driving Model Lagging", "주행 모델 지연"},
    {"Posenet Speed Invalid", "주행 모델 속도 오류"},
    {"Process Not Running", "실행되지 않은 프로세스가 있습니다"},
    {"Communication Issue Between Processes", "프로세스 간 통신 문제"},
    {"Low Communication Rate Between Processes", "프로세스 간 통신 속도 낮음"},
    {"USB Error: Reboot Your Device", "USB 오류: 장치를 재부팅하세요"},
    {"locationd Temporary Error", "위치 추정 일시 오류 (locationd)"},
    {"locationd Permanent Error", "위치 추정 오류 (locationd)"},
    {"paramsd Temporary Error", "차량 파라미터 일시 오류 (paramsd)"},
    {"paramsd Permanent Error", "차량 파라미터 오류 (paramsd)"},
    {"Steering misalignment detected", "핸들 정렬 틀어짐 감지"},
    {"Steer ratio mismatch", "조향비 불일치"},
    {"Abnormal tire stiffness", "타이어 강성 이상"},
    {"openpilot crashed", "openpilot 비정상 종료"},
    {"openpilot crashed 💩", "openpilot 비정상 종료 💩"},
    {"Please post the \"Error Log\" in the FrogPilot Discord!", "FrogPilot Discord에 \"오류 로그\"를 게시해 주세요!"},
    {"Joystick Mode", "조이스틱 모드"},
    {"Longitudinal Maneuver Mode", "가감속 시험 모드"},
    {"Ensure road ahead is clear", "앞 도로가 비어 있는지 확인하세요"},
    {"Don't use the 'MAKE-PRS-HERE' branch!", "'MAKE-PRS-HERE' 브랜치를 사용하지 마세요!"},
    {"Forcing you into 'Dashcam Mode' for your safety", "안전을 위해 블랙박스 모드로 전환합니다"},

    // recording
    {"Bookmark Saved", "북마크 저장됨"},
    {"Recording Audio Feedback", "음성 의견 녹음 중"},
    {"Recording started", "녹화 시작"},
    {"Recording saved!", "녹화 저장됨"},
    {"Recording failed to start...", "녹화를 시작하지 못했습니다"},
    {"Recording failed to save...", "녹화를 저장하지 못했습니다"},
    {"Footage saved!", "영상 저장됨"},
    {"Footage failed to save...", "영상을 저장하지 못했습니다"},

    // random events and holidays
    {"JESUS TAKE THE WHEEL!!", "예수님, 핸들 좀 잡아 주세요!!"},
    {"UwU u went a bit fast there!", "UwU 방금 조금 빨랐어요!"},
    {"I ain't giving you no tree-fiddy", "3달러 50센트는 못 줘"},
    {"You damn Loch Ness Monsta!", "이 네스호 괴물아!"},
    {"Great Scott!", "맙소사!"},
    {"♬♪ Deja vu! ᕕ(⌐■_■)ᕗ ♪♬", "♬♪ 데자뷔! ᕕ(⌐■_■)ᕗ ♪♬"},
    {"IE Has Stopped Responding...", "IE가 응답하지 않습니다..."},
    {"I'm sorry Dave", "미안해요, 데이브"},
    {"I'm afraid I can't do that...", "그건 할 수 없을 것 같아요..."},
    {"This is fine ☕", "괜찮아, 다 괜찮아 ☕"},
    {"To be continued...", "다음 편에 계속..."},
    {"Lol 69", "ㅋㅋ 69"},
    {"Your Frog tried to kill me...", "당신의 개구리가 날 죽이려 했어요..."},
    {"You've got mail! 📧", "메일이 왔습니다! 📧"},
    {"Happy April Fool's Day! 🤡", "즐거운 만우절! 🤡"},
    {"Merry Christmas! 🎄", "메리 크리스마스! 🎄"},
    {"¡Feliz Cinco de Mayo! 🌮", "즐거운 싱코 데 마요! 🌮"},
    {"Happy Easter! 🐰", "즐거운 부활절! 🐰"},
    {"Happy Fourth of July! 🎆", "즐거운 미국 독립기념일! 🎆"},
    {"Happy Halloween! 🎃", "해피 핼러윈! 🎃"},
    {"May the 4th be with you! 🚀", "포스가 함께하기를! 🚀"},
    {"Happy New Year! 🎉", "새해 복 많이 받으세요! 🎉"},
    {"Happy St. Patrick's Day! 🍀", "즐거운 성 패트릭의 날! 🍀"},
    {"Happy Stitch Day! 💙", "즐거운 스티치의 날! 💙"},
    {"Happy Thanksgiving! 🦃", "즐거운 추수감사절! 🦃"},
    {"Happy Valentine's Day! ❤️", "해피 밸런타인데이! ❤️"},
    {"Happy World Frog Day! 🐸", "즐거운 세계 개구리의 날! 🐸"},
  };
  return texts;
}

// Alerts with a number in them. \1, \2 stand for the captured values.
const std::vector<std::pair<QRegularExpression, QString>> &patternTexts() {
  static const std::vector<std::pair<QRegularExpression, QString>> patterns = [] {
    const std::vector<std::pair<QString, QString>> source = {
      {"Drive above (.+) to engage", "\\1 이상에서 켤 수 있습니다"},
      {"Steer Assist Unavailable Below (.+)", "\\1 미만에서는 조향 보조를 사용할 수 없습니다"},
      {"Calibrating: (.+)%", "카메라 보정 중: \\1%"},
      {"Recalibrating: (.+)%", "카메라 다시 보정 중: \\1%"},
      {"Drive Above (.+)", "\\1 이상으로 주행하세요"},
      {"(\\d+) seconds? remaining\\. Press again to save early\\.", "\\1초 남음. 다시 누르면 바로 저장합니다."},
      {"(.+)% full", "\\1% 사용 중"},
      {"(.+)% used", "\\1% 사용 중"},
      {"(.+)% frames dropped", "프레임 \\1% 누락"},
      {"Speed Error: (.+) m/s", "속도 오차: \\1 m/s"},
      {"Remount Device \\(Pitch: (.+)°, Yaw: (.+)°\\)", "장치를 다시 장착하세요 (상하: \\1°, 좌우: \\2°)"},
      {"Angle offset too high \\(Offset: (.+)°\\)", "핸들 각도 오차가 너무 큽니다 (오차: \\1°)"},
      {"Steering rack geometry may be off \\(Ratio: (.+)\\)", "조향 장치 구조가 다를 수 있습니다 (비율: \\1)"},
      {"Check tires, pressure, or alignment \\(Factor: (.+)\\)", "타이어, 공기압, 정렬을 확인하세요 (계수: \\1)"},
      {"Gas: (.+)%, Steer: (.+)%", "가속: \\1%, 조향: \\2%"},
      {"Driving Personality: Aggressive", "주행 성향: 공격적"},
      {"Driving Personality: Standard", "주행 성향: 표준"},
      {"Driving Personality: Relaxed", "주행 성향: 편안한"},
      {"Stopping in (.+) meters", "\\1m 앞에서 정지합니다"},
      {"Stopping in (.+) feet", "\\1피트 앞에서 정지합니다"},
      {"Detected Lane Width Is Only (.+) Meters", "감지된 차로 폭이 \\1m뿐입니다"},
      {"Detected Lane Width Is Only (.+) Feet", "감지된 차로 폭이 \\1피트뿐입니다"},
    };

    std::vector<std::pair<QRegularExpression, QString>> compiled;
    for (const auto &[pattern, korean] : source) {
      compiled.emplace_back(QRegularExpression(QRegularExpression::anchoredPattern(pattern)), korean);
    }
    return compiled;
  }();
  return patterns;
}

}  // namespace

QString equinoxAlertText(const QString &text) {
  // Changing the language restarts the UI, so reading the setting once is enough
  static const bool korean = Params().get("LanguageSetting") == "main_ko";
  if (!korean || text.isEmpty()) {
    return text;
  }

  const auto exact = exactTexts().constFind(text);
  if (exact != exactTexts().constEnd()) {
    return exact.value();
  }

  for (const auto &[pattern, replacement] : patternTexts()) {
    if (pattern.match(text).hasMatch()) {
      QString result = text;
      return result.replace(pattern, replacement);
    }
  }
  return text;
}
