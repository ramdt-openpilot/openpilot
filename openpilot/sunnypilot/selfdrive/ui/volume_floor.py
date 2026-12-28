"""Owner volume floor for alert sounds (shared comma, 2026-12-12: "I can't turn it up").

openpilot has no volume control: soundd sets the volume from the cabin noise the microphone hears, so in a quiet car
alerts play near MIN_VOLUME (about an eighth of full scale on a comma 3X). The owner can set a floor, as a fraction of
full output 0.0-1.0, in a file; soundd re-reads it every few seconds, so it can be changed without a restart. Missing,
empty or unreadable file = 0.0 (stock behaviour). Louder alerts only; nothing is ever made quieter.
  echo 0.5 > /data/sound_volume_floor      rm /data/sound_volume_floor
A file, not a param: this build ships a precompiled params library (no new param keys).
"""
VOLUME_FLOOR_FILE = "/data/sound_volume_floor"
RELOAD_S = 5.0


def read_volume_floor(path: str = VOLUME_FLOOR_FILE) -> float:
  try:
    with open(path) as f:
      v = float(f.read().strip())
  except (OSError, ValueError):
    return 0.0
  if v != v:  # NaN
    return 0.0
  return min(max(v, 0.0), 1.0)


def apply_floor(volume: float, floor: float) -> float:
  return max(volume, floor)
