using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct CustomReserved0 @0x81c2f05a394cf4af {
}

struct CustomReserved1 @0xaedffd8f31e7b55d {
}

struct FrogPilotCarState @0xf35cc4560bbf6ec2 {
  leadDistanceBars @0 :UInt8;
  pedalFaulted @1 :Bool;
  pedalLost @2 :Bool;
  smartDSUOutdated @3 :Bool;
}

struct CustomReserved3 @0xda96579883444c35 {
}

struct CustomReserved4 @0x80ae746ee2596b11 {
}

struct FrogPilotOnroadEvent @0xa5cd762cd951a455 {
  events @0 :List(OnroadEvent);

  struct OnroadEvent {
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
      bookmarkNotSaved @0;
      cruiseStillOn @1;
      dashcamCruiseOn @2;
      openpilotCrashed @3;
      pedalBrakeHold @4;
      pedalFault @5;
      pedalLost @6;
      pedalMissing @7;
      regenLimited @8;
      steeringOnly @9;
      equinoxStandstillLaunchFailed @10;
      equinoxLateralWaiting @11;
      equinoxBrakePlacesOn @12;
      equinoxBrakePlacesOff @13;
      equinoxHoldWheel @14;
      equinoxSteerLimit @15;
      equinoxTurningLeft @16;
      equinoxTurningRight @17;
      equinoxAtcPromptLeft @18;
      equinoxAtcPromptRight @19;
      equinoxAtcTurnSlowdown @20;
      equinoxAtcSlowVoice @21;
      equinoxTurnMemoryOn @22;
      equinoxTurnMemoryOff @23;
      equinoxCameraMemoryOn @24;
      equinoxCameraMemoryOff @25;
      equinoxSteerRequired @26;
      equinoxLeadDeparted @27;
      equinoxGreenLight @28;
      equinoxDpfStart @29;
      equinoxDpfEnd @30;
      equinoxDpfNear @31;
    }
  }
}

struct FrogPilotToggles @0xf98d843bfd7004a3 {
  toggles @0 :Text;
}

struct FrogPilotUIRequest @0xb86e6369214c01c8 {
  updateToggles @0 :Void;
}

struct FrogPilotLongitudinalPlan @0xf416ec09499d9d19 {
  jerkFactor @0 :Float32;
  maxAcceleration @1 :Float32;
  minAcceleration @2 :Float32;
  tFollow @3 :Float32;
  vCruise @4 :Float32;
}

struct CustomReserved9 @0xa1680744031fdb2d {
}

struct CustomReserved10 @0xcb9fd56c7057593a {
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct EquinoxModel @0xcd96dafb67a082d0 {
  equinoxLaneChangeActive @0 :Bool;  # equinox_desire.py made this frame's desire, else openpilot's own and the rest is 0
  equinoxDesire @1 :UInt8;  # log.Desire given to the driving model
  equinoxDesireComputed @2 :UInt8;  # ... before Turn Steering (off) took a turn out
  equinoxTurnShadow @3 :Bool;
  equinoxTurnDirection @4 :UInt8;  # log.Desire, the turn to show
  equinoxAutoLaneChangePending @5 :Bool;
  equinoxLaneChangeHoldReason @6 :UInt8;  # why a waiting lane change cannot start: 1 a car beside, 2 no room
  equinoxTurnLatched @7 :UInt8;
  equinoxTurnHeadingDeg @8 :Float32;
  equinoxTurnEndReason @9 :Text;
  equinoxTurnByDriver @10 :Bool;
  equinoxTurnAutoReady @11 :Bool;
}

struct EquinoxLaneCentre @0xb057204d7deadf3f {
  state @0 :UInt8;  # 0 off, 1 measuring, 2 holding the last value, 3 paused (blinker, lane change, turn, driver, no lines)
  offset @1 :Float32;  # m, the car left of the lane's middle, smoothed, as last measured
  learned @2 :Float32;  # m/s^2, right positive
  accel @3 :Float32;  # m/s^2, added to the model's curvature now
}

struct OPGMCarState @0xbd443b539493bc68 {
  singlePedalMode @0 :Bool;
}

struct RealFastCarState @0xfc6241ed8877b611 {
  minSteerSpeed @0 :Float32;
  steeringAvailable @1 :Bool = true;
}

# TmapNDA on the phone (equinox_nda.py)
struct EquinoxNavi @0xa30662f84033036c {
  active @0 :Int16;  # 0 no phone, else what the phone calls its link state
  isHighway @1 :Bool;
  lastPacketAgeS @2 :Float32;  # -1 none since start
  linkRetry @3 :UInt8;  # 0 linked or car off, 1 trying to get the phone back, 2 tried, still not linked
  phoneFrozen @4 :Bool;  # it keeps sending one old packet while the car moves, or packets that cannot be read; no camera, section or bump then

  camType @5 :Int16;
  camLimitSpeedLeftDist @6 :Int16;
  camLimitSpeed @7 :Int16;
  sectionLimitSpeed @8 :Int16;
  sectionLeftDist @9 :Int16;
  camSpeedFactor @10 :Float32;
  bumpLeftDist @11 :Int16;  # nearest speed bump from either SDI slot, 0 none

  # Turn guidance: xTurnInfo 1 L turn, 2 R turn, 3 L fork, 4 R fork, 5 rotary, 6 toll gate,
  # 7 U-turn, 8 arrive, -1 none; xDistToTurn metres to it.
  xTurnInfo @12 :Int16;
  xDistToTurn @13 :Float32;
  tbtMainText @14 :Text;
  goPosDist @15 :Int32;  # metres to the destination, 0 no route
  goPosTime @16 :Int32;  # seconds to the destination
  sdiDescr @17 :Text;
  posRoadName @18 :Text;

  # Route map: routeMapVersion changes when /dev/shm/route_map.bin is replaced;
  # routeMapProgress is metres along it, -1 until the car is placed on it.
  miniMapValid @19 :Bool;
  routeMapVersion @20 :UInt32;
  routeMapLength @21 :Float32;
  routeMapProgress @22 :Float32;
  carLat @23 :Float64;
  carLon @24 :Float64;
  carHeading @25 :Float32;  # degrees from north, clockwise

  # Auto turn control (0.8.14 AutoTurnControl, EquinoxAtc): atcType "none" in modes 0 and 3,
  # atcDesiredSpeed the slowdown cap [km/h] in modes 2 and 3 (0 none).
  atcType @26 :Text;
  atcDesiredSpeed @27 :Float32;
  atcTargetSpeed @28 :Float32;
  atcTargetDist @29 :Float32;
  atcTargetTurnInfo @30 :Int16;

  # Where the car began to turn at this corner before (equinox_turn_memory.py)
  turnMemoryStart @31 :UInt8;  # close enough to it now to start the turn desire: 0 no, 1 left, 2 right, +2 wait, +4 without a navigation turn, +6 that one still ahead (shown and said only)
  turnMemoryDist @32 :Float32;  # metres to it, 0 unknown corner

  # The road limit as the phone sent it, 30 while it sends none. Only tells whether its TMAP part works
  # (equinox_navi_link.EquinoxNaviCameras), never a speed to drive: it can stay at one value for kilometres.
  phoneRoadLimit @33 :Int16;

  # The phone gives no camera data, and camType, camLimitSpeed and camLimitSpeedLeftDist are of a camera passed on an earlier
  # drive (equinox_camera_memory.py)
  camFromMemory @34 :Bool;
}

struct EquinoxPlan @0xc86a3d38d13eb3ef {
  equinoxPedalLevel @0 :UInt8;  # 0 LOW, 1 MID, 2 HIGH
  equinoxPedalAuto @1 :Bool;  # AUTO picks the level
  equinoxPedalRiseScale @2 :Float32;
  equinoxLeadDistance @3 :Float32;  # 0 with no lead
  equinoxLeadVRel @4 :Float32;
  equinoxLaunchActive @5 :Bool;
  equinoxLaunchFloor @6 :Float32;
  equinoxLaunchBoostFactor @7 :Float32;
  equinoxLaunchCap @8 :Float32;
  equinoxLaunchState @9 :UInt8;  # lead-launch detector: 0 idle, 1 armed, 2 active, 3 releasing
  equinoxStandstillGoRaw @10 :Bool;  # the 0.8.14 rules would start the car now
  equinoxStandstillGo @11 :Bool;  # ... nothing refuses it, and the setting is on
  equinoxRedLight @12 :Bool;
  equinoxEbStrength @13 :Float32;  # 0..1, worked out at Off too; only equinoxEbActive lets the pedal ceiling in
  equinoxEbProb @14 :Float32;  # chance that the driver brakes within 3 s
  equinoxEbDepth @15 :Float32;  # share of the hold pedal taken away at strength 1
  equinoxEbActive @16 :Bool;
  equinoxFollowGapScale @17 :Float32;  # learned width of the following band, 0.6 to 1.3
  equinoxFollowPhase @18 :UInt8;  # 0 no lead, 1 stable, 2 closing, 3 opening
  equinoxSoftReturn @19 :UInt8;  # the acceleration is held back: 0 no, 1 after a brake, 2 coming back, 3 a brake is likely on a free road
  equinoxBrakePlace @20 :UInt8;  # remembered place: 0 none, 1 just kept, 2 ahead, 3 easing the pedal for it

  # Navigation turns (equinox_atc.py)
  equinoxAtcCapKph @21 :Float32;  # the slowdown cap after its 15/20 km/h floor, 0 none
  equinoxAtcTurnSlowdownKph @22 :UInt8;  # the turn's speed while the car slows for it, 0 not shown
  equinoxAtcVoiceInfo @23 :UInt8;  # the slowdown for this xTurnInfo begins on this frame, 0 none
  equinoxAtcVoiceKph @24 :UInt8;
  equinoxAtcPrompt @25 :UInt8;  # lane / turn prompt up: 0 none, 1 left, 2 right
  equinoxAtcPromptKind @26 :UInt8;  # 0 manual, 1 auto (a tap moves the car), 2 turn, 3 turn at a remembered corner, 4 the same without a navigation turn
  equinoxAtcPromptVoice @27 :Bool;  # the prompt is heard
  equinoxAtcPromptLine2 @28 :Text;
  equinoxAtcPromptLine2Changed @29 :Bool;

  # The lowest cap of cameras, sections, speed bumps and turns (equinox_speed_limiter.py)
  equinoxSpeedCapKph @30 :Float32;  # cluster speed, 0 none
  equinoxSpeedSource @31 :UInt8;  # 0 none, 1 camera, 2 section, 3 speed bump, 4 navigation turn
  equinoxSpeedLimitKph @32 :Int16;
  equinoxSpeedLeftDist @33 :Float32;

  # Voices for a car that stands (the settings GreenLightAlert, LeadDepartingAlert)
  equinoxGreenLight @34 :Bool;  # the light it stopped for has turned green
  equinoxLeadDeparted @35 :Bool;  # on one frame: the car ahead left 2 s ago

  equinoxDesiredGap @36 :Float32;  # m, the distance to the car ahead the plan wants, 0 with no lead
}

struct EquinoxCarState @0xa4f1eb3323f5f582 {
  equinoxMainPaused @0 :Bool;  # MAIN is on, which only pauses the pedal
  equinoxGear @1 :UInt8;
  equinoxGearTarget @2 :UInt8;
  equinoxEngineRpm @3 :Float32;
  equinoxParkBrake @4 :Bool;
  equinoxTirePressureLF @5 :Float32;  # kPa, 0 unknown
  equinoxTirePressureRF @6 :Float32;
  equinoxTirePressureLR @7 :Float32;
  equinoxTirePressureRR @8 :Float32;
  equinoxFuelCounter @9 :UInt32;
  equinoxFuelLevel @10 :Float32;  # %
  equinoxFuelCut @11 :Bool;
  equinoxDpfRegen @12 :UInt8;  # 0 not seen, 1 off, 2 regenerating (equinox_dpf.py)
  equinoxDpfSoot @13 :UInt8;  # %, 0 unknown
  equinoxEbHolding @14 :Bool;  # engine braking holds the comma pedal under the request, not just switched on
  equinoxStandstillLaunchFailed @15 :Bool;  # the start from a stop gave up: the car did not move in 3 s
  equinoxLateralAllowed @16 :Bool;  # always on lateral may steer, even if something pauses it now
  equinoxLateralActive @17 :Bool;  # ... and nothing pauses it
  equinoxLateralWaiting @18 :Bool;  # after CAN was lost: steering waits for the driver to engage
  equinoxDpfRegenTime @19 :Float32;  # s
  equinoxDpfRegenLeft @20 :Int8;  # about so many more min, 0 any moment now, -1 unknown
  equinoxTripDpfTime @21 :Float32;  # s of regeneration in this drive

  # This drive, for the summary in P (equinox_trip.py)
  equinoxTripMovingTime @22 :Float32;  # s not at a standstill
  equinoxTripDistance @23 :Float32;  # m
  equinoxTripFuel @24 :Float32;  # L, 0 unknown
  equinoxTripFuelCutTime @25 :Float32;  # s moving without fuel, part of equinoxTripMovingTime
  equinoxTripBrakes @26 :UInt16;  # times the driver pressed the brake while moving
}
