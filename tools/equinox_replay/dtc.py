"""Diagnostic trouble codes: what the car's modules say on the CAN, and what a code means.

Two sources, both only there to be read:
- every module with a DTC tells the network itself (GM "DTC Triggered", DTC_Triggered in gm_global_a_lowspeed_1818125.dbc). On this
  car's bus 0 these are the messages below, once a second each, 1 code at a time.
- the answers of the engine and the transmission to an OBD device that asks for its list (GM service 0xA9 81)
"""
TOLD = {0x772, 0x773, 0x778, 0x77C, 0x77F, 0x780, 0x78A}      # 0x772 the engine, 0x773 the brakes, 0x778 the steering; the others have had nothing to tell
ANSWERS = {0x5E8: 0x11, 0x5EA: 0x18}                          # the module that answers
CURRENT, HISTORY, LAMP = 1 << 1, 1 << 4, 1 << 7               # status bits, DTCI_* in the dbc. LAMP: the module asks for its warning light

# SAE J2178-1: the first address of each group
MODULES = ((0x10, "엔진"), (0x18, "변속기"), (0x20, "차대"), (0x28, "브레이크"), (0x30, "조향"), (0x38, "서스펜션"), (0x40, "차체"), (0x58, "에어백"),
           (0x60, "계기판"), (0x70, "조명"), (0x80, "오디오"), (0x90, None), (0x98, "공조"), (0xA0, None))
FILTER = {"P2002", "P242F", "P244A", "P244B", "P2452", "P2453", "P2454", "P2455", "P2458", "P2459", "P2463", "P24A2"}      # of the particulate filter
CAMERA = {"U026A", "U056B", "U216A"}
CAMERA_NOTE = "앞 카메라 자리에 콤마3를 연결한 차에서 생길 수 있는 코드로 보입니다(추정). 콤마3를 뗀 뒤에도 남으면 점검을 받으세요."

# SAE J2012 names, only the ones that matter on this car (1.6 diesel). U026A, U216A: GM's names. U056B: the "invalid data" twin of U026A (+0x301)
MEANINGS = {
  "U026A": "앞 카메라와 통신 끊김", "U056B": "앞 카메라에서 온 값이 이상함", "U216A": "앞 물체 감지 장치와 통신 끊김",
  "U0073": "통신선(CAN) 꺼짐", "U0100": "엔진 제어기와 통신 끊김", "U0101": "변속기 제어기와 통신 끊김", "U0121": "ABS 제어기와 통신 끊김",
  "U0131": "파워 스티어링과 통신 끊김", "U0140": "차체 제어기와 통신 끊김", "U0151": "에어백 제어기와 통신 끊김", "U0155": "계기판과 통신 끊김",
  "P0087": "연료 압력이 너무 낮음", "P0088": "연료 압력이 너무 높음", "P0101": "공기량 센서 값이 이상함", "P0128": "냉각수 온도가 충분히 오르지 않음 (서모스탯)",
  "P0171": "연료가 부족하게 섞임", "P0172": "연료가 많이 섞임", "P0217": "엔진 과열", "P0234": "터보 압력이 너무 높음", "P0299": "터보 압력이 너무 낮음",
  "P0300": "실화 (여러 실린더)", "P0301": "실화 (1번 실린더)", "P0302": "실화 (2번 실린더)", "P0303": "실화 (3번 실린더)", "P0304": "실화 (4번 실린더)",
  "P0335": "크랭크축 위치 센서", "P0340": "캠축 위치 센서", "P0380": "예열 플러그 회로", "P0401": "배기가스 재순환(EGR)이 부족함", "P0402": "배기가스 재순환(EGR)이 너무 많음",
  "P0420": "촉매 효율이 낮음", "P0421": "촉매 효율이 낮음 (예열 중)", "P0500": "차속 센서", "P0520": "엔진오일 압력 센서", "P0524": "엔진오일 압력이 너무 낮음",
  "P0562": "전압이 너무 낮음", "P0563": "전압이 너무 높음", "P0606": "엔진 제어기 내부 고장", "P0700": "변속기에 고장 있음",
  "P2002": "매연 필터(DPF) 효율이 낮음", "P242F": "매연 필터(DPF)가 재로 막힘", "P244A": "매연 필터(DPF) 압력 차가 너무 작음", "P244B": "매연 필터(DPF) 압력 차가 너무 큼",
  "P2452": "매연 필터(DPF) 압력 센서", "P2453": "매연 필터(DPF) 압력 센서 값이 이상함", "P2454": "매연 필터(DPF) 압력 센서 신호가 낮음", "P2455": "매연 필터(DPF) 압력 센서 신호가 높음",
  "P2458": "매연 필터(DPF) 재생 시간이 이상함", "P2459": "매연 필터(DPF) 재생 주기가 이상함", "P2463": "매연 필터(DPF)에 매연이 많이 쌓임", "P24A2": "매연 필터(DPF) 재생이 끝나지 않음",
  "P20EE": "질소산화물(NOx) 정화 효율이 낮음", "P2BAD": "질소산화물(NOx) 배출이 기준을 넘음",
}
FAMILIES = {"P00": "연료·공기 계통", "P01": "연료·공기 계통", "P02": "연료 분사 계통", "P03": "점화·실화 계통", "P04": "배출가스 계통", "P05": "속도·공회전 계통",
            "P06": "엔진 제어기 계통", "P07": "변속기 계통", "P08": "변속기 계통", "P09": "변속기 계통"}
KINDS = {"P": "엔진·변속기 계통", "C": "브레이크·조향 등 차대 계통", "B": "차체 계통", "U": "제어기 사이의 통신"}


def name(number):
  """0xC26A: U026A."""
  return f"{'PCBU'[number >> 14]}{number >> 12 & 3}{number & 0xFFF:03X}"


def decode(address, data):
  """(module, code, failure type, status) of one message, None when it has none."""
  if address in TOLD and len(data) >= 6:
    module, number, kind, status = data[1], data[2] << 8 | data[3], data[4], data[5]
  elif address in ANSWERS and len(data) >= 5 and data[0] == 0x81:       # number 0 ends the list
    module, number, kind, status = ANSWERS[address], data[1] << 8 | data[2], data[3], data[4]
  else:
    return None
  return (module, name(number), kind, status) if number else None


def module_name(module):
  group = None
  for first, text in MODULES:
    if module >= first:
      group = text
  return group or f"제어기 0x{module:02X}"


def explain(code):
  """{text, exact: the code itself is known, dpf: of the particulate filter, note}"""
  text = MEANINGS.get(code)
  return {"text": text or FAMILIES.get(code[:3]) or KINDS[code[0]], "exact": text is not None, "dpf": code in FILTER, "note": CAMERA_NOTE if code in CAMERA else None}
