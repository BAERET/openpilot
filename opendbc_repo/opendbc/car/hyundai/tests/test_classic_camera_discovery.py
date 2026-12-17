from unittest.mock import Mock

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carcontroller, carstate, hyundaican, hyundaicanfd
from opendbc.car.hyundai.values import CAR, HyundaiFlags


@pytest.fixture
def camera(monkeypatch):
  params = Mock()
  params.get_int.side_effect = lambda key: int(key == "HyundaiCameraSCC")
  params.get_bool.side_effect = lambda key: key == "ControlsReady"
  params.get_float.return_value = 0.
  params.get.return_value = '{0: {}, 1: {}, 2: {}}'
  for module in (carstate, carcontroller, hyundaicanfd):
    monkeypatch.setattr(module, "Params", lambda: params)
  cp = structs.CarParams(carFingerprint=CAR.KIA_SORENTO, wheelbase=2.78, steerRatio=15.5,
                        flags=int(HyundaiFlags.CAMERA_SCC | HyundaiFlags.USE_FCA),
                        openpilotLongitudinalControl=True, safetyConfigs=[{"safetyModel": "hyundai", "safetyParam": 12}])
  state = carstate.CarState(cp)
  parsers = state.get_can_parsers(cp)
  cam = parsers[Bus.cam]

  def tick(frame, messages=()):
    for parser in parsers.values():
      parser.update([(frame * 10_000_000, list(messages))])
    state.monitor_fingerprint(parsers, False)
    return state._camera_scc_template_time(cam)

  # AEB reads SCC12 even when startup registration missed all three messages.
  _ = cam.vl["SCC12"]
  for i in range(1, carstate.READY_COUNT_OK + 2):
    assert not tick(i)
  assert state.lkas11 is state.scc11 is state.scc12 is None
  return state, cam, CANPacker("hyundai_kia_generic"), tick


def frames(packer, bus=2, count=1):
  return [packer.make_can_msg("LKAS11", bus, {"CF_Lkas_MsgCount": count}),
          packer.make_can_msg("SCC11", bus, {"AliveCounterACC": count}),
          packer.make_can_msg("SCC12", bus, {"CR_VSM_Alive": count})]


def test_late_camera_recovery(camera):
  state, cam, packer, tick = camera
  msgs = frames(packer)
  assert not tick(27000, msgs)
  assert state.scc12 is cam.vl["SCC12"]
  assert state.lkas11 is state.scc11 is None
  assert not hyundaican.create_acc_commands_scc(packer, False, 0, None, 0, None, 0, False, False, False, state, 0)

  assert not tick(27001, msgs[:1])
  assert tick(27002, msgs[1:]) == 27001 * 10_000_000
  assert state.scc11 is cam.vl["SCC11"]
  assert state.lkas11 is cam.vl["LKAS11"]
  assert state.scc14 is None
  assert tick(27003, frames(packer, count=2)) == 27003 * 10_000_000
  assert state.lkas11["CF_Lkas_MsgCount"] == state.scc11["AliveCounterACC"] == 2
  assert not tick(27019, msgs[1:])  # LKAS11 is now stale
  assert tick(27020, msgs[:1]) == 27019 * 10_000_000


@pytest.mark.parametrize("source", [0, 1, 128, 130])
def test_wrong_bus_or_echo(camera, source):
  state, cam, packer, tick = camera
  for i in range(300, 304):
    assert not tick(i, frames(packer, bus=source))
  assert not cam.seen_addresses
  assert state.lkas11 is state.scc11 is state.scc12 is None


@pytest.mark.parametrize("missing", [0, 1, 2])
def test_incomplete_camera_frame(camera, missing):
  state, _, packer, tick = camera
  msgs = frames(packer)
  address, data, bus = msgs[missing]
  msgs[missing] = (address, data[:-1], bus)
  for i in range(300, 304):
    assert not tick(i, msgs)
  assert (state.lkas11, state.scc11, state.scc12)[missing] is None
  assert tick(304, frames(packer))
  assert tick(305, msgs) == 304 * 10_000_000  # A truncated update cannot refresh a live template.


@pytest.mark.parametrize("fault", [True, False])
def test_lateral_request_after_recovery(camera, fault):
  state, _, packer, tick = camera
  tick(300, frames(packer))
  assert tick(301, frames(packer))
  state.out = structs.CarState(accFaulted=fault, vEgo=15., vEgoRaw=15.)
  state.modelV2 = None
  state.is_metric = True
  controller = carcontroller.CarController({Bus.pt: "hyundai_kia_generic"}, state.CP)
  controller.frame = 254
  controller.lkas11_active = True
  control = structs.CarControl(latActive=True)
  control.actuators.torque = .1
  out, messages = controller.update(control.as_reader(), state, 3_020_000_000)
  sent = {addr: data for addr, data, bus in messages if bus == 0}
  assert {0x340, 0x420, 0x421} <= sent.keys()
  assert (int.from_bytes(sent[0x340], "little") >> 27) & 1 == int(not fault)
  assert (out.torqueOutputCan == 0) == fault
