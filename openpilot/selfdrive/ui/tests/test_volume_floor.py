import pytest

from openpilot.sunnypilot.selfdrive.ui.volume_floor import apply_floor, read_volume_floor


class TestVolumeFloor:
  def test_read(self, tmp_path):
    f = tmp_path / "sound_volume_floor"
    assert read_volume_floor(str(f)) == 0.0          # missing: stock
    for text, want in (("0.5", 0.5), (" 0.7\n", 0.7), ("2", 1.0), ("-1", 0.0), ("", 0.0), ("loud", 0.0), ("nan", 0.0)):
      f.write_text(text)
      assert read_volume_floor(str(f)) == want, text

  def test_floor_only_raises(self):
    assert apply_floor(0.1, 0.5) == 0.5
    assert apply_floor(0.9, 0.5) == 0.9
    assert apply_floor(0.3, 0.0) == 0.3

  def test_soundd_quiet_cabin(self):
    pytest.importorskip("msgq")  # needs the device's native messaging; runs in the on-device install check
    from openpilot.selfdrive.ui.soundd import MAX_VOLUME, MIN_VOLUME, Soundd
    s = Soundd.__new__(Soundd)  # no audio device needed for the volume math
    s.volume_floor = 0.0
    quiet = s.calculate_volume(0.0)
    assert quiet < 0.2                               # stock: quiet cabin -> near minimum
    s.volume_floor = 0.6
    assert s.calculate_volume(0.0) == 0.6
    assert s.calculate_volume(200.0) == MAX_VOLUME   # loud cabin unchanged
    assert MIN_VOLUME < 0.6 <= MAX_VOLUME
