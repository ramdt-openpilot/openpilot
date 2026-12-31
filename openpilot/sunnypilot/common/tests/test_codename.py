from openpilot.common.version import get_version
from openpilot.sunnypilot.common.codename import CODENAME_FILE, MAX_LEN, get_codename, with_codename


def _tree(tmp_path, text):
  f = tmp_path / CODENAME_FILE
  f.parent.mkdir(parents=True)
  f.write_text(text, encoding="utf-8")
  return str(tmp_path)


def test_this_build_has_a_name_and_a_plain_number():
  assert get_codename()
  assert get_codename() not in get_version()  # servers and logs get the number only
  assert with_codename(get_version()) == f"{get_version()} {get_codename()}"


def test_no_file_or_empty_file_shows_the_number_alone(tmp_path):
  assert with_codename("2027.001.000", str(tmp_path)) == "2027.001.000"
  assert with_codename("2027.001.000", _tree(tmp_path, "\n")) == "2027.001.000"


def test_name_cannot_break_the_version_text(tmp_path):
  # the software page splits "version / branch / commit / date" on " / "
  shown = with_codename("2027.001.000", _tree(tmp_path, "A / B" + "x" * 99 + "\nsecond line"))
  assert len((shown + " / branch / abc1234 / Dec 30").split(" / ")) == 4
  assert len(shown) <= len("2027.001.000 ") + MAX_LEN


def test_missing_version_stays_missing():
  assert with_codename("") == ""
