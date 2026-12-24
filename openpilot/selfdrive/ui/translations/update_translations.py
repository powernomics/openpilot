#!/usr/bin/env python3
from itertools import chain
import json
import os
from pathlib import Path
from openpilot.common.basedir import BASEDIR
from openpilot.system.ui.lib.multilang import SYSTEM_UI_DIR, UI_DIR, TRANSLATIONS_DIR, multilang
from openpilot.selfdrive.ui.translations.potools import POEntry, extract_strings, generate_pot, merge_po, init_po

LANGUAGES_FILE = os.path.join(str(TRANSLATIONS_DIR), "languages.json")
POT_FILE = os.path.join(str(TRANSLATIONS_DIR), "app.pot")
OFFROAD_ALERTS_FILE = "openpilot/selfdrive/selfdrived/alerts_offroad.json"
ALERT_SOURCES = (
  "openpilot/selfdrive/car/card.py",
  "openpilot/selfdrive/selfdrived/events.py",
  "openpilot/selfdrive/selfdrived/selfdrived.py",
  "openpilot/sunnypilot/mads/events.py",
  "openpilot/selfdrive/ui/mici/layouts/offroad_alerts.py",
  "openpilot/system/hardware/chestnut/status.py",
)


def update_translations():
  files = []
  for root, _, filenames in chain(os.walk(SYSTEM_UI_DIR),
                                  os.walk(os.path.join(str(UI_DIR), "widgets")),
                                  os.walk(os.path.join(str(UI_DIR), "layouts")),
                                  os.walk(os.path.join(str(UI_DIR), "onroad"))):
    for filename in filenames:
      if filename.endswith(".py"):
        files.append(os.path.relpath(os.path.join(root, filename), BASEDIR))

  # Extract translatable strings and generate .pot template
  entries = extract_strings([*files, *ALERT_SOURCES], BASEDIR)
  known_text = {entry.msgid for entry in entries}
  offroad_alerts = json.loads((Path(BASEDIR) / OFFROAD_ALERTS_FILE).read_text(encoding="utf-8"))
  for text in dict.fromkeys(alert["text"] for alert in offroad_alerts.values()):
    if text != "%1" and text not in known_text:
      entries.append(POEntry(msgid=text, source_refs=[OFFROAD_ALERTS_FILE]))
  generate_pot(entries, POT_FILE)

  # Generate/update translation files for each language
  for name in multilang.languages.values():
    po_file = os.path.join(str(TRANSLATIONS_DIR), f"app_{name}.po")
    if os.path.exists(po_file):
      merge_po(po_file, POT_FILE)
    else:
      init_po(POT_FILE, po_file, name)


if __name__ == "__main__":
  update_translations()
