"""bus2Waiting alert and selfdrived wiring; no device or Panda needed."""
import ast
import os
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from openpilot.cereal import log
from openpilot.common.basedir import BASEDIR
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Alert, Priority
from openpilot.selfdrive.ui.translations.potools import parse_po
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR

EventName = log.OnroadEvent.EventName
AlertSize = log.SelfdriveState.AlertSize
ROOT = Path(__file__).resolve().parents[1]


def test_alert_definition():
  alerts = EVENTS[EventName.bus2Waiting]
  assert set(alerts) == {ET.PERMANENT, ET.NO_ENTRY}
  permanent = alerts[ET.PERMANENT]
  assert isinstance(permanent, Alert)
  assert permanent.alert_text_1 == "Waiting for bus2 response"
  assert permanent.alert_size == AlertSize.mid and permanent.alert_text_2
  # While disengaged, it must win over the permanent CAN alerts the same fault raises.
  assert permanent.priority > EVENTS[EventName.pandaCanFault][ET.PERMANENT].priority
  assert permanent.priority > Priority.LOW  # canError/canBusMissing parser alerts


def test_alert_text_fits():
  fonts = os.path.join(BASEDIR, "openpilot/selfdrive/assets/fonts")
  draw = ImageDraw.Draw(Image.new('RGB', (0, 0)))
  bold = ImageFont.truetype(os.path.join(fonts, "Inter-Bold.ttf"), 88)
  regular = ImageFont.truetype(os.path.join(fonts, "Inter-SemiBold.ttf"), 66)
  for alert in EVENTS[EventName.bus2Waiting].values():
    for font, text in ((bold, alert.alert_text_1), (regular, alert.alert_text_2)):
      left, _, right, _ = draw.textbbox((0, 0), text, font)
      assert right - left <= 2160 - 300, text


def test_translations():
  expected = {"ko": "bus2 응답을 기다리는 중입니다."}
  for language in ("ko", "zh-CHS"):
    _, entries = parse_po(TRANSLATIONS_DIR / f"app_{language}.po")
    catalog = {entry.msgid: entry.msgstr for entry in entries}
    for alert in EVENTS[EventName.bus2Waiting].values():
      for text in (alert.alert_text_1, alert.alert_text_2):
        if text in ("Waiting for bus2 response", "openpilot is available once bus2 recovers"):
          assert catalog.get(text), (language, text)
    if language in expected:
      assert catalog["Waiting for bus2 response"] == expected[language]


def update_events_body():
  tree = ast.parse((ROOT / 'selfdrived.py').read_text(encoding='utf8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SelfdriveD')
  return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'update_events').body


def test_event_added_before_initialization_gate():
  body = update_events_body()
  ifs = [(i, ast.unparse(n.test)) for i, n in enumerate(body) if isinstance(n, ast.If)]
  wait = next(i for i, test in ifs if test == 'bus2_waiting')
  init = next(i for i, test in ifs if test == 'not self.initialized')
  assert wait < init
  assert 'EventName.bus2Waiting' in ast.unparse(body[wait])


def test_wait_suppresses_only_safety_mismatch():
  source = ast.unparse(ast.Module(body=update_events_body(), type_ignores=[]))
  loop = source[source.index("for i, pandaState in enumerate(self.sm['pandaStates'])"):]
  loop = loop[:loop.index("EventName.controlsMismatch")]
  suppress = loop.index("if bus2_waiting:\n        safety_mismatch = False")
  # Rx-check failures and the mismatch counter still raise controlsMismatch.
  assert suppress < loop.index("pandaState.safetyRxChecksInvalid or self.mismatch_counter >= 200")
