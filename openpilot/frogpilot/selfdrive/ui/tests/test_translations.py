import json
import os
import re

os.environ["RAYLIB_BACKEND"] = "headless"

from fontTools.ttLib import TTFont
from pathlib import Path

from openpilot.common.basedir import BASEDIR
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.translations.potools import extract_strings, parse_po
from openpilot.system.ui.lib.application import FONT_DIR, NOTO_FONTS
from openpilot.system.ui.lib.multilang import EQUINOX_KO_FILE, LANGUAGES_FILE, PLURAL_SELECTORS, TRANSLATIONS_DIR

from openpilot.frogpilot.common import frogpilot_paths
from openpilot.frogpilot.selfdrive.ui import equinox_alert_ko

CATALOG_DIR = Path(str(TRANSLATIONS_DIR))

LANGUAGES = json.loads(LANGUAGES_FILE.read_text(encoding="utf-8")).values()


class TestTranslations(OpenpilotTestCase):
  def test_every_text_translated(self):
    _, template = parse_po(CATALOG_DIR / "app.pot")

    for language in set(LANGUAGES) - {"en"}:
      _, entries = parse_po(CATALOG_DIR / f"app_{language}.po")

      translated = {entry.msgid for entry in entries if entry.msgstr or (entry.msgstr_plural and all(entry.msgstr_plural.values()))}
      assert translated == {entry.msgid for entry in template}, language

  def test_font_characters(self):
    for language in LANGUAGES:
      _, entries = parse_po(CATALOG_DIR / f"app_{language}.po")

      text = "".join([entry.msgstr + "".join(entry.msgstr_plural.values()) for entry in entries])

      characters = TTFont(str(FONT_DIR / NOTO_FONTS.get(language, "Inter-Regular.ttf"))).getBestCmap()
      assert characters and set(map(ord, text)) <= {ord("\n"), *characters}, language

  def test_frogpilot_text_listed(self):
    _, template = parse_po(CATALOG_DIR / "app.pot")

    files = [str(path) for path in Path(frogpilot_paths.FROGPILOT_DIR).rglob("*.py")]
    _, equinox = parse_po(EQUINOX_KO_FILE)  # Equinox custom: its settings are in Korean only, in a file of their own
    assert {entry.msgid for entry in extract_strings(files, BASEDIR)} <= {entry.msgid for entry in template + equinox}

  # Equinox custom
  def test_equinox_settings_in_korean(self):
    _, template = parse_po(CATALOG_DIR / "app.pot")
    _, entries = parse_po(EQUINOX_KO_FILE)

    menu = os.path.join(frogpilot_paths.FROGPILOT_DIR, "selfdrive/ui/layouts/settings/frogpilot_menu.py")
    assert {entry.msgid for entry in extract_strings([menu], BASEDIR)} - {entry.msgid for entry in template} == {entry.msgid for entry in entries}

    for entry in entries:
      assert re.search("[가-힣]", entry.msgstr), entry.msgid
      for tag in ("<b>", "</b>", "<br>"):
        assert entry.msgstr.count(tag) == entry.msgid.count(tag), entry.msgid

  def test_equinox_korean_font(self):
    characters = TTFont(equinox_alert_ko.REGULAR_FONT).getBestCmap()
    for path in (EQUINOX_KO_FILE, CATALOG_DIR / "app_ko.po"):
      _, entries = parse_po(path)
      text = "".join([entry.msgstr + "".join(entry.msgstr_plural.values()) for entry in entries])
      assert characters and set(map(ord, text)) <= {ord("\n"), *characters}, path

    assert set(map(ord, equinox_alert_ko.LETTERS)) <= characters.keys()

  def test_plural_rules(self):
    assert set(LANGUAGES) <= PLURAL_SELECTORS.keys()
