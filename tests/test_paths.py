import os
from pathlib import Path
import shutil
import warnings

import pytest

import tasgnss as tas


DATA = Path(__file__).resolve().parents[1] / "data" / "20210610"


def test_paths_and_wildcard(tmp_path, monkeypatch):
    folder = tmp_path / "[实验] 接收机 A"
    folder.mkdir()
    shutil.copyfile(DATA / "test.obs", folder / "观测.obs")
    shutil.copytree(DATA / "sta", folder / "星历")
    monkeypatch.chdir(tmp_path)
    obs, nav, _ = tas.read_obs([Path("[实验] 接收机 A/观测.obs")],
                               ((folder / "星历/hksc161d.21*").as_posix(),), strict=True)
    assert obs.n > 0 and nav.n > 0 and nav.ng > 0
    epochs = tas.split_obs(obs)
    assert len(epochs) == 203
    assert tas.wls_pnt_pos(epochs[0], nav, use_cache=False)["status"]


@pytest.mark.skipif(os.name != "nt", reason="Windows extended-length paths")
def test_read_long_path(tmp_path):
    folder = tmp_path
    while len(str(folder)) < 270:
        folder /= "long folder"
    physical = Path("\\\\?\\" + str(folder))
    physical.mkdir(parents=True)
    shutil.copyfile(DATA / "test.obs", physical / "数据.obs")
    shutil.copytree(DATA / "sta", physical / "星历")
    obs, nav, _ = tas.read_obs(folder / "数据.obs", folder / "星历" / "*.21*", strict=True)
    assert obs.n > 0 and nav.n > 0


def test_read_diagnostics(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    with warnings.catch_warnings(record=True) as messages:
        warnings.simplefilter("always")
        obs, _, _ = tas.read_obs(["missing.obs", DATA / "test.obs"], None)
    assert obs.n > 0
    if os.name == "nt":
        assert any(str(tmp_path / "missing.obs") in str(w.message) for w in messages)
    else:
        assert not messages
    with pytest.raises(FileNotFoundError, match="missing"):
        tas.read_obs(DATA / "test.obs", "missing*.nav", strict=True)
    invalid = tmp_path / "bad.obs"
    invalid.write_text("invalid RINEX", encoding="ascii")
    with pytest.raises(OSError, match="bad.obs"):
        tas.read_obs(invalid, None, strict=True)


@pytest.mark.skipif(os.name != "posix", reason="RTKLIB POSIX case folding")
def test_native_matcher_before_diagnostics(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    shutil.copyfile(DATA / "test.obs", "Rover.OBS")
    shutil.copyfile(DATA / "sta" / "hksc161d.21n", "Station.21N")
    for strict in (False, True):
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            obs, nav, _ = tas.read_obs("rover.obs", Path("station.21n*"), strict=strict)
        assert obs.n > 0 and nav.n > 0


@pytest.mark.skipif(os.name != "nt", reason="Windows RINEX diagnostics")
def test_windows_bytes_and_bracket_diagnostics(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    folder = Path("[实验] A")
    folder.mkdir()
    (folder / "损坏.obs").write_bytes(b"invalid RINEX")
    pattern = str(folder / "*.obs")
    encodings = ["utf-8"]
    sample_names = pattern + "损坏观测"
    if sample_names.encode("mbcs", "replace").decode("mbcs", "replace") == sample_names:
        encodings.append("mbcs")
    for encoding in encodings:
        with pytest.warns(RuntimeWarning, match="could not read") as messages:
            obs, _, _ = tas.read_obs(pattern.encode(encoding), None)
        assert obs.n == 0 and len(messages) == 1
        with pytest.raises(OSError, match="could not read"):
            tas.read_obs(pattern.encode(encoding), None, strict=True)
        with pytest.raises(FileNotFoundError, match="missing.obs"):
            tas.read_obs(str(folder / "missing.obs").encode(encoding), None, strict=True)

    valid = folder / "观测.rnx"
    shutil.copyfile(DATA / "test.obs", valid)
    for encoding in encodings:
        obs, _, _ = tas.read_obs(str(valid).encode(encoding), None, strict=True)
        assert obs.n > 0
