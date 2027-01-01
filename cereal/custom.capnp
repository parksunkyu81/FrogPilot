using Cxx = import "./include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct FrogPilotAccountState @0xcb9fd56c7057593a {
  link @0 :Text;
  linkRequestTime @1 :UInt64;
  url @2 :Text;
  urlRequestTime @3 :UInt64;
}

struct FrogPilotCarParams @0xaedffd8f31e7b55d {
  alwaysOnLateralLKASButton @0 :Bool;
  canUsePedal @1 :Bool;
  canUseSDSU @2 :Bool;
  flags @3 :UInt32;
  hasDashboardSpeedLimit @4 :Bool;
  openpilotLongitudinalControlDisabled @5 :Bool;
}

struct FrogPilotCarState @0xf35cc4560bbf6ec2 {
  accelPressCount @0 :UInt64;
  alwaysOnLateralAllowed @1 :Bool;
  alwaysOnLateralEnabled @2 :Bool;
  alwaysOnLateralSteeringOff @3 :Bool;
  alwaysOnLateralWaiting @4 :Bool;
  brakeLights @5 :Bool;
  dashboardSpeedLimit @6 :Float32;
  decelPressCount @7 :UInt64;
  distancePressed @8 :Bool;
  distanceLongPressed @9 :Bool;
  distanceVeryLongPressed @10 :Bool;
  doorLockStatus @11 :DoorLockStatus;
  ecoGear @12 :Bool;
  experimentalModePressCount @13 :UInt64;
  forceCoast @14 :Bool;
  lkasButtonPressCount @15 :UInt64;
  pauseLateral @16 :Bool;
  pauseLongitudinal @17 :Bool;
  pedalInterceptorNoBrake @18 :Bool;
  sportGear @19 :Bool;
  speedSensorsDisagree @20 :Bool;
  trafficModeEnabled @21 :Bool;
  parked @22 :Bool;
  vEgo @23 :Float32;
  equinoxStandstillLaunchFailed @24 :Bool;  # Equinox custom: auto launch from a stop gave up (car did not move in 3 s)
  equinoxGear @25 :UInt8;  # Equinox custom: transmission gear (ECMPRDNL2 byte 0), 0 unknown
  equinoxGearTarget @26 :UInt8;  # Equinox custom: gear being shifted to (ECMPRDNL2 byte 1)
  equinoxEngineRpm @27 :Float32;  # Equinox custom: ECMEngineStatus.EngineRPM
  equinoxAiGapDEPRECATED @28 :Bool;  # Equinox custom: removed 2026-12-23, never reuse
  equinoxParkBrake @29 :Bool;  # Equinox custom: the park brake bit as the car sends it, Auto Hold included (carState.parkingBrake leaves that out)
  equinoxEbHolding @30 :Bool;  # Equinox custom: engine braking holds the comma pedal under the request, not just switched on (carcontroller)
  equinoxTirePressureLF @31 :Float32;  # Equinox custom: tire pressure in kPa (EquinoxTirePressure, about 1 Hz), 0 unknown
  equinoxTirePressureRF @32 :Float32;
  equinoxTirePressureLR @33 :Float32;
  equinoxTirePressureRR @34 :Float32;
  equinoxFuelCounter @35 :UInt32;  # Equinox custom: EquinoxFuelUsed as the car sends it, 24 bits, 0 not seen
  equinoxTripMovingTime @36 :Float32;  # Equinox custom: this drive, s not at a standstill (equinox_trip.py)
  equinoxTripDistance @37 :Float32;  # Equinox custom: this drive, m
  equinoxTripFuel @38 :Float32;  # Equinox custom: this drive, L, 0 unknown
  equinoxFuelLevel @39 :Float32;  # Equinox custom: tank level, %, 0 not seen
  equinoxDpfRegen @40 :UInt8;  # Equinox custom: particulate filter regeneration, 0 not seen, 1 off, 2 on (equinox_dpf.py)
  equinoxDpfRegenTime @41 :Float32;  # Equinox custom: s since this regeneration began
  equinoxDpfSoot @42 :UInt8;  # Equinox custom: % of the level that starts a regeneration, 0 unknown
  equinoxTripDpfTime @43 :Float32;  # Equinox custom: this drive, s of filter regeneration, 0 none (equinox_dpf.py)
  equinoxFuelCut @44 :Bool;  # Equinox custom: the engine gets no fuel while coasting, held a little for the HUD (equinox_trip.py)
  equinoxTripFuelCutTime @45 :Float32;  # Equinox custom: this drive, s moving without fuel, part of equinoxTripMovingTime
  equinoxTripBrakes @46 :UInt16;  # Equinox custom: this drive, times the driver pressed the brake while moving (equinox_trip.py)
  equinoxDpfRegenLeft @47 :Int8;  # Equinox custom: about so many more minutes of this regeneration, 0 any moment now, -1 not known (equinox_dpf.py)
  equinoxTrafficAuto @48 :UInt8;  # Equinox custom: what changed trafficModeEnabled last, 0 the driver, else equinox_auto_traffic.py

  enum DoorLockStatus {
    unavailable @0;
    locked @1;
    unlocked @2;
  }
}

struct FrogPilotDeviceState @0xda96579883444c35 {
  forceOnroadClearedCount @0 :UInt64;
  freeSpace @1 :Int16;
  usedSpace @2 :Int16;
}

struct FrogPilotModelDataV2 @0x80ae746ee2596b11 {
  turnDirection @0 :TurnDirection;

  # Equinox custom: the 0.8.14 lane change / turn desire (equinox_desire.py), when it runs.
  equinoxLaneChangeActive @1 :Bool;
  # The desire handed to the model this frame (log.Desire). A turn desire blinks to
  # none for a frame or two when it is re-pulsed.
  equinoxDesire @2 :UInt8;
  # A waiting lane change the car will still start by itself (0.8.14 autoLaneChangePending).
  equinoxAutoLaneChangePending @3 :Bool;
  # Why that waiting change cannot start now: 0 nothing, 1 a car in the blind zone
  # (or within 2 s after), 2 no lane or room on that side, or a wall right beyond our line.
  equinoxLaneChangeHoldReason @4 :UInt8;
  # The latched turn (log.Desire turnLeft / turnRight, 0 none), how far the car has
  # turned toward it [deg], and why the last one ended ("done", "cancel", "speed", ...).
  equinoxTurnLatched @5 :UInt8;
  equinoxTurnHeadingDeg @6 :Float32;
  equinoxTurnEndReason @7 :Text;
  # The turn came from the driver's blinker alone (no navigation).
  equinoxTurnByDriver @8 :Bool;
  # Turn shadow (EquinoxTurnDesire Shadow): the turn desire is worked out but not handed
  # to the model. equinoxDesireComputed is the desire before that (equinoxDesire is what
  # the model got).
  equinoxTurnShadow @9 :Bool;
  equinoxDesireComputed @10 :UInt8;
  # The driver's blinker is on a navigation turn's side and the car will start that turn
  # by itself (0.8.14 lateralPlan.turnAutoReady): the HUD's 회전 자동 시작.
  equinoxTurnAutoReady @11 :Bool;

  enum TurnDirection {
    none @0;
    turnLeft @1;
    turnRight @2;
  }
}

struct FrogPilotOnroadEvent @0xa5cd762cd951a455 {
  name @0 :EventName;

  # event types
  enable @1 :Bool;
  noEntry @2 :Bool;
  warning @3 :Bool;   # alerts presented only when  enabled or soft disabling
  userDisable @4 :Bool;
  softDisable @5 :Bool;
  immediateDisable @6 :Bool;
  preEnable @7 :Bool;
  permanent @8 :Bool; # alerts presented regardless of openpilot state
  overrideLateral @10 :Bool;
  overrideLongitudinal @9 :Bool;

  enum EventName {
    alwaysOnLateralSteeringOff @0;
    alwaysOnLateralWaiting @1;
    blockUser @2;
    customStartupAlert @3;
    forcingStop @4;
    goatSteerSaturated @5;
    greenLight @6;
    holidayActive @7;
    laneChangeBlockedLoud @8;
    leadDeparting @9;
    nnffLoaded @10;
    noLaneAvailable @11;
    openpilotCrashed @12;
    pedalInterceptorNoBrake @13;
    pedalInterceptorNoBrakeNoEntry @14;
    recordingFailed @15;
    recordingSaved @16;
    recordingStarted @17;
    recordingStartFailed @18;
    replayFailed @19;
    replaySaved @20;
    speedLimitChanged @21;
    speedSensorsDisagree @22;
    trafficModeActive @23;
    trafficModeInactive @24;
    turningLeft @25;
    turningRight @26;

    # Random Events
    accel30 @27;
    accel35 @28;
    accel40 @29;
    dejaVuCurve @30;
    firefoxSteerSaturated @31;
    hal9000 @32;
    openpilotCrashedRandomEvent @33;
    thisIsFineSteerSaturated @34;
    toBeContinued @35;
    vCruise69 @36;
    yourFrogTriedToKillMe @37;
    youveGotMail @38;

    # Equinox custom: steerTempUnavailableSilent with the 0.8.14 voice (핸들을 잡아주세요)
    equinoxSteerRequired @39;
    # Equinox custom: the 0.8.14 AutoTurnControl alerts (equinox_atc.py), in its Korean text
    equinoxAtcPromptLeft @40;  # 좌측 차선으로 이동하세요 / 좌회전 준비
    equinoxAtcPromptRight @41;
    equinoxAtcTurnSlowdown @42;  # ATC 회전 감속중
    equinoxAtcSlowVoice @43;  # ○○ 감속, spoken
    equinoxTurningLeft @44;  # 좌회전 중 (in place of turningLeft)
    equinoxTurningRight @45;
    # Equinox custom: the standstill auto launch gave up, the driver has to press the gas
    equinoxStandstillLaunchFailed @46;
    # Equinox custom: the car ahead pulled away and we are still standing (equinox_launch.EquinoxLeadDepart)
    equinoxLeadDeparted @47;
    # Equinox custom: the steering is about to cut out at 10 km/h with the wheel turned (equinox_corner.py)
    equinoxHoldWheel @48;
    # Equinox custom: greenLight with a voice (출발하세요) in place of the chime
    equinoxGreenLight @49;
    # Equinox custom: the diesel particulate filter regeneration began / is over (equinox_dpf.py)
    equinoxDpfStart @50;
    equinoxDpfEnd @51;
    # Equinox custom: a memory set to Auto was turned on or back since the last drive (equinox_auto_switch.py)
    equinoxAutoSwitched @52;
    # Equinox custom: at start-up the filter was so full that its regeneration is near (equinox_dpf.py)
    equinoxDpfNear @53;
    # Equinox custom: the full steering torque does not hold this corner (equinox_corner.py EquinoxSteerLimit)
    equinoxSteerLimit @54;
    # Equinox custom: Traffic went on in a jam or off after it by itself (equinox_auto_traffic.py)
    equinoxTrafficAuto @55;
  }
}

struct FrogPilotPlan @0xf98d843bfd7004a3 {
  accelerationJerk @0 :Float32;
  ceStatus @1 :UInt8;
  cscActive @2 :Bool;
  cscControllingSpeed @3 :Bool;
  cscLateralAcceleration @4 :Float32;
  cscSpeed @5 :Float32;
  cscTraining @6 :Bool;
  dangerJerk @7 :Float32;
  desiredFollowDistance @8 :Int64;
  experimentalMode @9 :Bool;
  forcingStop @10 :Bool;
  forcingStopLength @11 :Float32;
  frogpilotEvents @12 :List(FrogPilotOnroadEvent);
  gpsBearing @13 :Float32;
  increasedStoppedDistance @14 :Float32;
  laneWidthLeft @15 :Float32;
  laneWidthRight @16 :Float32;
  lateralCheck @17 :Bool;
  maxAcceleration @18 :Float32;
  minAcceleration @19 :Float32;
  redLight @20 :Bool;
  roadCurvature @21 :Float32;
  slcMapboxSpeedLimit @22 :Float32;
  slcMapSpeedLimit @23 :Float32;
  slcNextSpeedLimit @24 :Float32;
  slcOverriddenSpeed @25 :Float32;
  slcSpeedLimit @26 :Float32;
  slcSpeedLimitOffset @27 :Float32;
  slcSpeedLimitSource @28 :Text;
  speedJerk @29 :Float32;
  speedLimitChanged @30 :Bool;
  tFollow @31 :Float32;
  themeUpdateCount @32 :UInt64;
  unconfirmedSlcSpeedLimit @33 :Float32;
  vCruise @34 :Float32;
  weatherDaytime @35 :Bool;
  weatherId @36 :Int16;
  wheelImageUpdateCount @37 :UInt64;

  # Equinox custom: comma-pedal level (0.8.14 LOW / MID / HIGH / AUTO) and the lead for the pedal rate limits
  equinoxPedalLevel @38 :UInt8;  # 0 LOW, 1 MID, 2 HIGH (AUTO's current choice when AUTO)
  equinoxPedalAuto @39 :Bool;
  equinoxPedalRiseScale @40 :Float32;
  equinoxLeadDistance @41 :Float32;  # 0 with no lead
  equinoxLeadVRel @42 :Float32;
  equinoxFollowGapScale @43 :Float32;  # learned 0.8.14 gap scale (0.6-1.3)
  equinoxFollowPhase @44 :UInt8;  # 0 no lead, 1 stable, 2 closing, 3 opening

  # Equinox custom: 0.8.14 launch assist (stop accel boost), in 0.8.14 command units (pedal = acc_mult x accel)
  equinoxLaunchActive @45 :Bool;
  equinoxLaunchFloor @46 :Float32;
  equinoxLaunchBoostFactor @47 :Float32;
  equinoxLaunchCap @48 :Float32;
  equinoxLaunchState @49 :UInt8;  # lead-launch detector: 0 idle, 1 armed, 2 active, 3 releasing

  # Equinox custom: 0.8.14 StandstillAutoLaunch, shadow only (nothing is sent to the pedal)
  equinoxStandstillGoRaw @50 :Bool;  # the 0.8.14 rules would start the car now
  equinoxStandstillGo @51 :Bool;  # ... and no FrogPilot veto or floor context gate refuses it

  # Equinox custom: 0.8.14 AutoTurnControl (TmapNDA turn-by-turn, equinox_atc.py). The alert
  # texts 0.8.14 kept in module globals go to selfdrived's alert callbacks through these.
  equinoxAtcCapKph @52 :Float32;  # the slowdown cap after its 15/20 km/h floor, 0 none
  equinoxAtcTurnSlowdownKph @53 :UInt8;  # "ATC 회전 감속중 / 목표 속도 N km/h", 0 not shown
  equinoxAtcVoiceInfo @54 :UInt8;  # "○○ 감속" spoken on this frame for this xTurnInfo, 0 none
  equinoxAtcVoiceKph @55 :UInt8;
  equinoxAtcPrompt @56 :UInt8;  # lane / turn prompt up: 0 none, 1 left, 2 right
  equinoxAtcPromptKind @57 :UInt8;  # 0 manual, 1 auto (a tap moves the car), 2 turn, 3 turn at a remembered corner, 4 the same without a navigation turn
  equinoxAtcPromptVoice @58 :Bool;  # the prompt speaks: "○회전 깜빡이 변경" for a turn, else "○측 차선으로 이동, 깜빡이를 켜 주세요"
  equinoxAtcPromptLine2 @59 :Text;
  equinoxAtcPromptLine2Changed @60 :Bool;  # the second line changed: no second chime

  # Equinox custom: the TmapNDA slowdown in force (equinox_speed_limiter.py, P2): the cap
  # [km/h, cluster] and what set it (0 none, 1 camera, 2 section, 3 speed bump, 4 ATC turn),
  # the posted limit behind it and the metres to that point.
  equinoxSpeedCapKph @61 :Float32;
  equinoxSpeedSource @62 :UInt8;
  equinoxSpeedLimitKph @63 :Int16;
  equinoxSpeedLeftDist @64 :Float32;

  # Equinox custom: engine braking on the closing cue, removed 2026-12-22. The ordinals stay taken so that
  # 2026-12-16..22 logs still read right: never reuse them.
  equinoxEngineBrakeLiftDEPRECATED @65 :Bool;
  equinoxEngineBrakeCueDEPRECATED @66 :UInt8;

  # Equinox custom: the AI following gap, removed 2026-12-23. Never reuse them.
  equinoxAiGapTargetDEPRECATED @67 :Float32;
  equinoxAiGapLearnedDEPRECATED @68 :Float32;
  equinoxAiGapSignalDEPRECATED @69 :Float32;

  # Equinox custom: engine braking with the pedal eased, never fully off (equinox_engine_brake.py). Strength, chance and
  # depth are worked out at Off too; only equinoxEbActive lets the pedal ceiling in.
  equinoxEbStrength @70 :Float32;  # 0..1
  equinoxEbProb @71 :Float32;  # chance that the driver brakes within 3 s
  equinoxEbDepth @72 :Float32;  # share of the hold pedal taken away at strength 1
  equinoxEbActive @73 :Bool;
  equinoxBrakePlace @74 :UInt8;  # Equinox custom: the remembered braking places on the HUD, equinox_brake_places.py HUD_*
  equinoxAutoSwitched @75 :UInt8;  # Equinox custom: what Auto changed before this drive, equinox_auto_switch.py TELL
  equinoxSoftReturn @76 :UInt8;  # Equinox custom: after a brake release, equinox_soft_return.py: 0 nothing, 1 speed held, 2 on the way back
}

struct FrogPilotProcessState @0x9ccdc8676701b412 {
  doorCommand @0 :Text;
  doorCommandRequestTime @1 :UInt64;
  downloadingMaps @2 :Bool;
  downloadingModels @3 :Bool;
  downloadMapsRequestTime @4 :UInt64;
  downloadThemeRequestTime @5 :UInt64;
  flashedPanda @6 :Bool;
  flashingPanda @7 :Bool;
  flashPandaRequestTime @8 :UInt64;
  frogpilotToggles @9 :Text;
  issueReport @10 :Text;
  issueReportRequestTime @11 :UInt64;
  modelDownloadProgress @12 :Text;
  modelDownloadRequestTime @13 :UInt64;
  settingsBackup @14 :Text;
  settingsBackupRequestTime @15 :UInt64;
  statsSavedCount @16 :UInt64;
  themeDownloadCount @17 :UInt32;
  themeDownloadFailedCount @18 :UInt32;
  themeDownloadProgress @19 :Text;
  themeDownloadSuccessCount @20 :UInt32;
}

struct FrogPilotRadarState @0xb86e6369214c01c8 {
  leadLeft @0 :LeadData;
  leadRight @1 :LeadData;

  struct LeadData {
    dRel @0 :Float32;
    yRel @1 :Float32;
    vRel @2 :Float32;
    aRel @3 :Float32;
    vLead @4 :Float32;
    dPath @6 :Float32;
    vLat @7 :Float32;
    vLeadK @8 :Float32;
    aLeadK @9 :Float32;
    fcw @10 :Bool;
    status @11 :Bool;
    aLeadTau @12 :Float32;
    modelProb @13 :Float32;
    radar @14 :Bool;
    radarTrackId @15 :Int32 = -1;

    aLeadDEPRECATED @5 :Float32;
  }
}

struct FrogPilotSelfdriveState @0xf416ec09499d9d19 {
  alertText1 @0 :Text;
  alertText2 @1 :Text;
  alertStatus @2 :AlertStatus;
  alertSize @3 :AlertSize;
  alertType @4 :Text;
  alertSound @5 :AudibleAlert;
  hasDisableEvents @6 :Bool;
  hasPriorityAlert @7 :Bool;

  enum AlertStatus {
    normal @0;
    userPrompt @1;
    critical @2;
    frogpilot @3;
  }

  enum AlertSize {
    none @0;
    small @1;
    mid @2;
    full @3;
  }

  enum AudibleAlert {
    none @0;

    engage @1;
    disengage @2;
    refuse @3;

    warningSoft @4;
    warningImmediate @5;

    prompt @6;
    promptRepeat @7;
    promptDistracted @8;

    # Random Events
    angry @9;
    continued @10;
    dejaVu @11;
    doc @12;
    fart @13;
    firefox @14;
    goat @15;
    hal9000 @16;
    mail @17;
    nessie @18;
    noice @19;
    startup @20;
    thisIsFine @21;
    uwu @22;

    # Equinox custom: the 0.8.14 Korean voices (docs/equinox/hud_port_design.md §8.3), played
    # once each from selfdrive/assets/sounds/equinox_*.wav (the 0.8.14 lines, spoken again by
    # Microsoft SunHi and levelled for the comma 3 speaker, TASK-276).
    equinoxSteerRequired @23;  # 핸들을 잡아주세요
    equinoxAtcTurnLeft @24;  # 좌회전 깜빡이 변경
    equinoxAtcTurnRight @25;  # 우회전 깜빡이 변경
    equinoxAtcSlowLeft @26;  # 좌회전 감속
    equinoxAtcSlowRight @27;  # 우회전 감속
    equinoxAtcSlowRotary @28;  # 회전교차로 감속
    equinoxAtcSlowFork @29;  # 갈림길 감속
    equinoxAtcSlowToll @30;  # 톨게이트 감속
    equinoxAtcSlowUturn @31;  # 유턴 감속
    equinoxAtcSlowArrive @32;  # 목적지 도착 감속
    equinoxPrompt @33;  # 0.8.14 prompt chime (no longer used by the lane-move guide)
    equinoxAtcLaneLeft @34;  # 좌측 차선으로 이동, 깜빡이를 켜 주세요 (lane-move guide)
    equinoxAtcLaneRight @35;  # 우측 차선으로 이동, 깜빡이를 켜 주세요
    equinoxLeadDeparted @36;  # 앞차가 출발했습니다 (TASK-372)
    equinoxGreenLight @37;  # 출발하세요
    equinoxDpfStart @38;  # DPF 재생 시작
    equinoxDpfEnd @39;  # DPF 재생 종료
    equinoxAtcKnownLeft @40;  # 저장된 좌회전, 깜빡이를 켜 주세요 (a corner the turn memory knows)
    equinoxAtcKnownRight @41;  # 저장된 우회전, 깜빡이를 켜 주세요
    equinoxAtcKnownLeftShort @42;  # 저장된 좌회전 (without a navigation turn: the blinker is on already)
    equinoxAtcKnownRightShort @43;  # 저장된 우회전
  }
}

struct FrogPilotSignReading @0xa1680744031fdb2d {
  frameId @0 :Float32;
  mode @1 :Float32;
  nextFrameId @2 :Float32;
  nextMode @3 :Float32;
  signAgreement @4 :Float32;
  signSpeedLimit @5 :Float32;
  speedLimit @6 :Float32;
}

struct FrogPilotUIEvent @0xc2243c65e0340384 {
  union {
    distanceButtonPressed @0 :Bool;
    experimentalModePressed @1 :Void;
    screenRecorderEvent @2 :FrogPilotOnroadEvent.EventName;
    speedLimitAccepted @3 :Void;
    equinoxTrafficMode @4 :Bool;  # Equinox custom: the HUD's TR tile turns Traffic on / off
    equinoxAiGapDEPRECATED @5 :Bool;
  }
}

struct FrogPilotUIRequest @0xcd96dafb67a082d0 {
  union {
    accountLink @0 :Void;
    accountUrl @1 :Text;
    cancelMapsDownload @2 :Void;
    cancelModelDownload @3 :Void;
    cancelThemeDownload @4 :Void;
    createSettingsBackup @5 :Text;
    downloadAllModels @6 :Void;
    downloadMaps @7 :Void;
    downloadModels @8 :List(Text);
    downloadTheme @9 :List(ThemeDownload);
    flashPanda @10 :Void;
    issueReport @11 :Text;
    lockDoors @12 :Bool;
    refreshTheme @13 :Void;
    resetStats @14 :Void;
    restoreSettingsBackup @15 :Text;
    retryIssueReport @16 :Void;
    testAlert @17 :Text;
    unlinkAccount @18 :Void;
    updateChecks @19 :Void;
    updateToggles @20 :Void;
  }

  testAlertVolume @21 :Float32;

  struct ThemeDownload {
    component @0 :Text;
    theme @1 :Text;
  }
}

# Equinox custom: TmapNDA navigation for the 0.8.14 onroad HUD (frogpilot/system/equinox_nda.py).
# The fields keep the 0.8.14 RoadLimitSpeed names; routeLat/routeLon/turnLat/turnLon/restArea
# are left out (the screen does not use them); the whole route is in /dev/shm/route_map.bin.
struct EquinoxNavi @0xb057204d7deadf3f {
  active @0 :Int16;  # 0 no phone, else the TmapNDA link state
  roadLimitSpeed @1 :Int16;
  isHighway @2 :Bool;
  camType @3 :Int16;
  camLimitSpeedLeftDist @4 :Int16;
  camLimitSpeed @5 :Int16;
  sectionLimitSpeed @6 :Int16;
  sectionLeftDist @7 :Int16;
  camSpeedFactor @8 :Float32;
  bumpLeftDist @9 :Int16;  # nearest speed bump from either SDI slot, 0 none

  # Turn guidance: xTurnInfo 1 L turn, 2 R turn, 3 L fork, 4 R fork, 5 rotary, 6 toll gate,
  # 7 U-turn, 8 arrive, -1 none; xDistToTurn metres to it.
  xTurnInfo @10 :Int16;
  xDistToTurn @11 :Float32;
  tbtMainText @12 :Text;
  goPosDist @13 :Int32;  # metres to the destination, 0 no route
  goPosTime @14 :Int32;  # seconds to the destination
  sdiDescr @15 :Text;
  posRoadName @16 :Text;

  # Route map: routeMapVersion changes when /dev/shm/route_map.bin is replaced;
  # routeMapProgress is metres along it, -1 until the car is placed on it.
  miniMapValid @17 :Bool;
  routeMapVersion @18 :UInt32;
  routeMapLength @19 :Float32;
  routeMapProgress @20 :Float32;
  carLat @21 :Float64;
  carLon @22 :Float64;
  carHeading @23 :Float32;  # degrees from north, clockwise

  # Auto turn control (0.8.14 AutoTurnControl, EquinoxAtc): atcType "none" in modes 0 and 3,
  # atcDesiredSpeed the slowdown cap [km/h] in modes 2 and 3 (0 none).
  atcType @24 :Text;
  atcDesiredSpeed @25 :Float32;
  atcTargetSpeed @26 :Float32;
  atcTargetDist @27 :Float32;
  atcTargetTurnInfo @28 :Int16;

  lastPacketAgeS @29 :Float32;  # seconds since the last TmapNDA packet, -1 none since start
  linkRetry @30 :UInt8;  # 0 linked or car off, 1 trying to get the phone back, 2 tried, still not linked

  laneMemoryGoDEPRECATED @31 :UInt8;
  laneMemoryMovingDEPRECATED @32 :Bool;
  laneMemoryAheadDEPRECATED @33 :UInt8;

  # Where the car began to turn at this corner before (equinox_turn_memory.py)
  turnMemoryStart @34 :UInt8;  # close enough to it now to start the turn desire: 0 no, 1 left, 2 right, +2 wait, +4 without a navigation turn, +6 that one still ahead (shown and said only)
  turnMemoryDist @35 :Float32;  # metres to it, 0 unknown corner

  # The road limit as the phone sent it, 30 while it sends none. Only tells whether its TMAP part works
  # (equinox_navi_link.EquinoxNaviCameras), never a speed to drive: it can stay at one value for kilometres.
  phoneRoadLimit @36 :Int16;

  # The phone keeps sending one old packet while the car moves, or packets that cannot be read (equinox_navi_freeze.py):
  # the camera, section and bump fields are empty then, the turn fields are left as they are.
  phoneFrozen @37 :Bool;

  # The phone gives no camera data, and camType, camLimitSpeed and camLimitSpeedLeftDist are of a camera passed on an earlier
  # drive (equinox_camera_memory.py)
  camFromMemory @38 :Bool;
}

# Equinox custom: bringing the car to the middle of its lane (equinox_lane_centre.py), from controlsd on each model frame
struct EquinoxLaneCentre @0xbd443b539493bc68 {
  state @0 :UInt8;  # 0 off, 1 measuring, 2 holding the last value, 3 paused (blinker, lane change, turn, driver, no lines)
  offset @1 :Float32;  # m, the car left of the lane's middle, smoothed, as last measured
  learned @2 :Float32;  # m/s^2, right positive
  accel @3 :Float32;  # m/s^2, added to the model's curvature now
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct MapdDownloadLocationDetails @0xff889853e7b0987f {
  location @0 :Text;
  totalFiles @1 :UInt32;
  downloadedFiles @2 :UInt32;
}

struct MapdDownloadProgress @0xfaa35dcac85073a2 {
  active @0 :Bool;
  cancelled @1 :Bool;
  totalFiles @2 :UInt32;
  downloadedFiles @3 :UInt32;
  locations @4 :List(Text);
  locationDetails @5 :List(MapdDownloadLocationDetails);
}

struct MapdPathPoint @0xd6f78acca1bc3939 {
  latitude @0 :Float64;
  longitude @1 :Float64;
  curvature @2 :Float32;
  targetVelocity @3 :Float32;
}

struct MapdPosition @0xde9705979aca8339 {
  latitude @0 :Float64;
  longitude @1 :Float64;
}

struct MapdExtendedOut @0xa30662f84033036c {
  downloadProgress @0 :MapdDownloadProgress;
  settings @1 :Text;
  path @2 :List(MapdPathPoint);
  position @3 :MapdPosition;
  loopRateAverage @4 :Float32;
  loopRateMin @5 :Float32;
}

enum MapdInputType {
  download @0;
  reloadSettings @9;
  saveSettings @10;
  loadDefaultSettings @21;
  loadRecommendedSettings @22;
  loadPersistentSettings @26;
  cancelDownload @27;
  setJsonPathFloat @43;
  setJsonPathText @44;
  setJsonPathBool @45;
  acceptSpeedLimit @34;

  # DEPRECATED settings inputs
  setLogLevel @6;
  setLogSource @29;
  setLogJson @28;
  setTargetLateralAccel @1;
  setSpeedLimitOffset @2;
  setSpeedLimitControl @3;
  setMapCurveSpeedControl @4;
  setVisionCurveSpeedControl @5;
  setVisionCurveTargetLatA @7;
  setVisionCurveMinTargetV @8;
  setEnableSpeed @11;
  setVisionCurveUseEnableSpeed @12;
  setMapCurveUseEnableSpeed @13;
  setSpeedLimitUseEnableSpeed @14;
  setHoldLastSeenSpeedLimit @15;
  setTargetSpeedJerk @16;
  setTargetSpeedAccel @17;
  setTargetSpeedTimeOffset @18;
  setDefaultLaneWidth @19;
  setMapCurveTargetLatA @20;
  setSlowDownForNextSpeedLimit @23;
  setSpeedUpForNextSpeedLimit @24;
  setHoldSpeedLimitWhileChangingSetSpeed @25;
  setExternalSpeedLimitControl @30;
  setExternalSpeedLimit @31;
  setSpeedLimitPriority @32;
  setSpeedLimitChangeRequiresAccept @33;
  setPressGasToAcceptSpeedLimit @35;
  setAdjustSetSpeedToAcceptSpeedLimit @36;
  setAcceptSpeedLimitTimeout @37;
  setPressGasToOverrideSpeedLimit @38;
  setConditionalSpeedLimitControl @39;
  setShadowCarState @40;
  setShadowModelV2 @41;
  setShadowGpsLocation @42;
  setShadowGpsLocationExternal @46;
}

enum WaySelectionType {
  current @0;
  predicted @1;
  possible @2;
  extended @3;
  fail @4;
}

enum SpeedLimitOffsetType {
  static @0;
  percent @1;
}

struct MapdIn @0xc86a3d38d13eb3ef {
  type @0 :MapdInputType;
  float @1 :Float32;
  str @2 :Text;
  bool @3 :Bool;
  jsonPath @4 :Text;
}

enum RoadContext {
  freeway @0;
  city @1;
  unknown @2;
}

# WARNING: must be kept in perfect sync (names and values) with the
# HighwayClass enum in cereal/offline/offline.capnp — state.go casts directly
# between the two generated enum types.
# unknown either means the way's highway tag was not one of the listed values
# or the loaded map tiles predate this field.
enum HighwayClass {
  unknown @0;
  motorway @1;
  motorwayLink @2;
  trunk @3;
  trunkLink @4;
  primary @5;
  primaryLink @6;
  secondary @7;
  secondaryLink @8;
  tertiary @9;
  tertiaryLink @10;
  unclassified @11;
  residential @12;
  livingStreet @13;
}

struct MapdOut @0xa4f1eb3323f5f582 {
  wayName @0 :Text;
  wayRef @1 :Text;
  roadName @2 :Text;
  speedLimit @3 :Float32;
  nextSpeedLimit @4 :Float32;
  nextSpeedLimitDistance @5 :Float32;
  hazard @6 :Text;
  nextHazard @7 :Text;
  nextHazardDistance @8 :Float32;
  advisorySpeed @9 :Float32;
  nextAdvisorySpeed @10 :Float32;
  nextAdvisorySpeedDistance @11 :Float32;
  oneWay @12 :Bool;
  lanes @13 :UInt8;
  tileLoaded @14 :Bool;
  speedLimitSuggestedSpeed @15 :Float32;
  suggestedSpeed @16 :Float32;
  estimatedRoadWidth @17 :Float32;
  roadContext @18 :RoadContext;
  distanceFromWayCenter @19 :Float32;
  visionCurveSpeed @20 :Float32;
  mapCurveSpeed @21 :Float32;
  waySelectionType @22 :WaySelectionType;
  speedLimitAccepted @23 :Bool;
  highwayClass @24 :HighwayClass;
  wayId @25 :Int64;
  conditionalSpeedLimit @26 :Text;
  isForward @27 :Bool;  # Travel follows the way's stored node order.
}

struct ThePondRequest @0x81c2f05a394cf4af {
  request @0 :FrogPilotUIRequest;
}
