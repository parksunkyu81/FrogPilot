#!/usr/bin/env python3
# Bench testing without a harness: writes Equinox CarParams so "Force Drive State -> ONROAD" can be used
# on a device that has never been connected to the car.
from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.gm.values import CAR
from openpilot.common.params import Params

from openpilot.frogpilot.common import frogpilot_variables

if __name__ == "__main__":
  candidate = CAR.CHEVROLET_EQUINOX_CC
  CarInterface = interfaces[candidate]
  CP = CarInterface.get_non_essential_params(candidate)
  FPCP = CarInterface.get_frogpilot_params(candidate, gen_empty_fingerprint(), [], CP, frogpilot_variables.get_frogpilot_toggles())

  params = Params()
  for p in ("CarParams", "CarParamsCache", "CarParamsPersistent"):
    params.put(p, CP.to_bytes())
  for p in ("FrogPilotCarParams", "FrogPilotCarParamsPersistent"):
    params.put(p, FPCP.to_bytes())

  print(f"Wrote CarParams for {candidate}")
