"""Fun name for a build of this fork, shown next to the version number. It is display only: servers, logs and the
updater keep using the plain number from version.h."""
import os

from openpilot.common.basedir import BASEDIR

CODENAME_FILE = os.path.join("openpilot", "sunnypilot", "common", "codename.txt")
MAX_LEN = 24


def get_codename(path: str = BASEDIR) -> str:
  try:
    with open(os.path.join(path, CODENAME_FILE), encoding="utf-8") as f:
      return f.readline().strip().replace("/", "-")[:MAX_LEN]  # "/" separates the fields of the version text
  except (OSError, UnicodeDecodeError):
    return ""


def with_codename(version: str, path: str = BASEDIR) -> str:
  name = get_codename(path)
  return f"{version} {name}" if version and name else version
