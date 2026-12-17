"""Bus 2 debug helper logic with synthetic pandaStates; no device or logs needed."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.debug.bus2_health import BusSample, bus_sample, classify, core_for_bus, fmt_bus
from openpilot.selfdrive.debug.bus2_timeline import intervals


def can(rx=0, err=0, ep=False, bo=False):
  return NS(totalRxCnt=rx, totalErrorCnt=err, errorPassive=ep, busOff=bo,
            receiveErrorCnt=127 if ep else 0, transmitErrorCnt=0, lastError='noError')


def panda(harness='normal', c0=None, c2=None):
  return NS(harnessStatus=harness, canState0=c0 or can(), canState1=can(), canState2=c2 or can())


def test_flipped_harness_swaps_logical_buses():
  assert [core_for_bus('normal', b) for b in range(3)] == [0, 1, 2]
  assert [core_for_bus('flipped', b) for b in range(3)] == [2, 1, 0]
  ps = panda('flipped', c0=can(rx=7, ep=True), c2=can(rx=9))
  assert bus_sample(ps, 2).rx == 7 and bus_sample(ps, 2).error_passive
  assert bus_sample(ps, 0).rx == 9


def s(rx, err=0, ep=False, bo=False):
  return BusSample(rx, err, ep, bo, 0, 0, 'noError')


@pytest.mark.parametrize('b0,b2,expected', [
  (s(200), s(200), 'ok'),
  (s(200), s(100, ep=True), 'error_passive'),
  (s(200), s(100, bo=True), 'bus_off'),
  (s(200), s(100, err=2100), 'rx_errors'),
  (s(200), s(200, err=1), 'rx_errors'),
  (s(200), s(10), 'no_data'),
  (s(200), s(100), 'no_rx_bus2'),
  (s(100), s(200), 'no_rx_bus0'),
  (s(100), s(100), 'idle'),
])
def test_classify(b0, b2, expected):
  assert classify(b0, b2, s(100), s(100), 1.0) == expected


def test_classify_needs_previous_sample():
  assert classify(s(1), s(1), None, None, 0.0) == 'no_data'


def test_format_handles_counter_reset():
  text = fmt_bus('b2', s(5), s(10), 1.0)
  assert 'rx/s=   nan' in text and text.startswith('b2[ep=0 bo=0')


def test_intervals_merge_short_gaps():
  points = [(0, False), (1, True), (2, True), (3.5, True), (10, True), (11, False)]
  assert intervals(points, 2.0) == [[1, 3.5], [10, 10]]
