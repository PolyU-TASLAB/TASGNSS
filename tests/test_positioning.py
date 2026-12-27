"""Run with rtklib=origin and rtklib=demo5 in separate interpreters."""
import gc
import pickle
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace

import numpy as np
import pytest

import tasgnss as tas
from tasgnss.core import prl


ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data" / "20210610"
SOLVERS = (tas.wls_pnt_pos, tas.irls_pnt_pos, tas.wls_pnt_pos_vel)


@pytest.fixture(scope="module")
def sample():
    obs, nav, _ = tas.read_obs(DATA / "test.obs", (DATA / "sta" / "hksc161d.21*").as_posix())
    epochs = tas.split_obs(obs)
    assert len(epochs) == 203
    return epochs, nav


@pytest.fixture(autouse=True)
def clear_cache():
    tas.cache_data.clear()
    yield
    tas.cache_data.clear()


@pytest.mark.parametrize("solve", SOLVERS)
def test_no_cache_and_empty_inputs(sample, solve):
    epochs, nav = sample
    o = epochs[0]
    n = o.n
    result = solve(o, nav, use_cache=False, return_residual=True)
    assert result["status"], result["msg"]
    assert np.isfinite(result["pos"]).all()
    assert not tas.cache_data
    assert o.n == n
    assert not solve(prl.obs_t(), nav)["status"]
    assert not solve(o, prl.nav_t())["status"]
    assert o.n == n


def test_cache_invalidation_and_manual_input(sample):
    epochs, nav = sample
    o = epochs[0]
    result = tas.wls_pnt_pos(o, nav)
    assert result["status"]
    assert result["data"][0, 9] == pytest.approx(33.)
    assert result["raw_data"][0]["SNR"][0] == pytest.approx(33.)
    key = object()
    tas.cache_data[id(key)] = pickle.loads(pickle.dumps(tas.cache_data[id(o)]))
    assert type(tas.cache_data[id(key)]) is list
    manual = tas.wls_pnt_pos(key, None)
    assert manual["status"]
    np.testing.assert_allclose(manual["pos"], result["pos"], atol=0.001, rtol=0)
    assert not tas.wls_pnt_pos(o, prl.nav_t())["status"]
    assert id(o) not in tas.cache_data


def test_epoch_lifetime_and_writable_views(sample):
    epochs, nav = sample
    if not hasattr(epochs[0], "copy"):
        pytest.skip("legacy observation has no deep copy")
    o = epochs[0].copy()
    first = tas.wls_pnt_pos(o, nav)
    assert first["status"]
    assert o.n == epochs[0].n
    sat = first["data"][0, 0]
    i = next(i for i in range(o.n) if o.data[i].sat == sat)
    o.data[i].P[0] += 4.
    second = tas.wls_pnt_pos(o, nav)
    assert second["solve_data"]["pr"][0, 0] == pytest.approx(
        first["solve_data"]["pr"][0, 0] + 4., abs=1e-6)
    identity = id(o)
    del o
    gc.collect()
    assert identity not in tas.cache_data


def test_missing_tgd():
    nav = prl.nav_t()
    assert tas.gettgd(2, nav, 0) == 0.
    nav.eph = prl.Arr1Deph_t(1)
    nav.n = 1
    nav.eph[0].sat = 1
    nav.eph[0].tgd[0] = 1.e-8
    assert tas.gettgd(1, nav, 0) == pytest.approx(prl.CLIGHT * 1.e-8)
    assert tas.gettgd(2, nav, 0) == 0.


def test_irls_weights(sample):
    epochs, nav = sample
    o = epochs[0]
    wls = tas.wls_pnt_pos(o, nav, use_cache=False)
    for weight in (1., 0.25):
        result = tas.irls_pnt_pos(o, nav, use_cache=False, return_residual=True,
                                  robust_kernel=lambda residual: np.full_like(residual, weight))
        assert result["status"]
        np.testing.assert_allclose(result["pos"], wls["pos"], atol=0.001, rtol=0)
        expected = np.sqrt(weight / result["solve_data"]["var"])
        np.testing.assert_allclose(np.diag(result["residual_info"]["W"]), expected)
    bad = tas.irls_pnt_pos(o, nav, use_cache=False, robust_kernel=np.zeros_like)
    assert not bad["status"]


def test_gogps_profiles_and_epoch_fallback():
    snr = np.array([10., 30., 49.999, 50., 55.])
    el = np.deg2rad([90., 30., 10., 10., 10.])
    for model, a in (("paper", 20.), ("matlab", 30.)):
        expected = np.ones_like(snr)
        for i, (s, angle) in enumerate(zip(snr, el)):
            if s < 50:
                slope = (30 / 10**(40/a) - 1) / (10 - 50)
                expected[i] = 10**((50-s)/a) * (1 + slope * (s-50)) / np.sin(angle)**2
        np.testing.assert_allclose(tas.gogps_variance(snr, el, model=model), expected)
        np.testing.assert_allclose(tas.goGPSW(zip(snr, el), model=model), 1 / expected)
    assert tas.goGPSvar(30, np.pi / 6) == pytest.approx(26.)
    assert tas.goGPSvar(50, 0.1) == 1.
    np.testing.assert_array_equal(tas.gogps_weight(0., el, model="matlab"), np.ones(5))
    np.testing.assert_array_equal(tas.gogps_weight(snr, 0., model="matlab"), np.ones(5))
    assert tas.gogps_weight([0., 30.], [0., 0.5], model="matlab")[0] == 0.


def test_rtklib_variance():
    el = np.deg2rad(30.)
    gps = 2.43 if prl.__name__ == "pyrtklib5" else 0.27
    assert tas.RTKLIBvar(el, "G") == pytest.approx(gps)
    assert tas.RTKLIBvar(el, "G", model="legacy") == pytest.approx(0.45)
    np.testing.assert_allclose(tas.RTKLIBW([("R", el), ("1", el)]),
                               1 / (gps * np.array([1.5, 3.])**2))
    assert tas.rtklib_variance(0., "G") == pytest.approx(tas.RTKLIBvar(np.deg2rad(5.), "G"))


def test_wls_weight_conventions(sample):
    epochs, nav = sample
    o = epochs[0]
    _, _, _, _, data, cdata, _ = tas.preprocess_obs(o, nav)
    q = tas.gogps_variance(data[:, 9], data[:, 12])
    solutions = []
    for kwargs in (dict(w=1 / np.sqrt(q)), dict(weight=1 / q), dict(variance=q)):
        sol = tas.wls_pnt_pos(o, nav, use_cache=False, return_residual=True, **kwargs)
        assert sol["status"], sol["msg"]
        info = sol["residual_info"]
        np.testing.assert_allclose(info["weight"], np.diag(1 / q))
        np.testing.assert_allclose(info["W"], info["sqrt_weight"])
        solutions.append(sol["pos"])
    np.testing.assert_allclose(solutions, [solutions[0]] * 3, rtol=0., atol=1.e-6)
    default = tas.wls_pnt_pos(o, nav, use_cache=False, return_residual=True)
    np.testing.assert_allclose(np.diag(default["residual_info"]["weight"]), 1 / cdata["var"])
    with pytest.raises(ValueError):
        tas.wls_pnt_pos(o, nav, w=1, variance=q)
    for kwargs in (dict(w=np.zeros_like(q)), dict(weight=-1), dict(variance=0),
                   dict(weight=np.nan), dict(w=np.inf), dict(variance=q[:-1]),
                   dict(weight=np.eye(1, len(q)).ravel())):
        assert not tas.wls_pnt_pos(o, nav, use_cache=False, **kwargs)["status"]


def test_invalid_initial_position_retries_without_mutating_defaults(sample, monkeypatch):
    epochs, nav = sample
    calls = []
    default_systems = prl.prcopt_default.navsys

    def no_fix(obs, nav, opt=None):
        calls.append(None if opt is None else opt.navsys)
        return prl.sol_t(), False, "no solution"

    monkeypatch.setattr(tas.core, "get_obs_pnt", no_fix)
    assert not tas.wls_pnt_pos(epochs[0], nav)["status"]
    assert calls == [None, prl.SYS_ALL]
    assert prl.prcopt_default.navsys == default_systems


def test_ros_observations(sample, monkeypatch):
    epochs, nav = sample
    o = epochs[0]
    *_, data, _, raw = tas.preprocess_obs(o, nav, use_cache=False)
    monkeypatch.setitem(sys.modules, "rospy", SimpleNamespace(loginfo=lambda _: None))
    monkeypatch.setitem(sys.modules, "ros_wrapper.msg", SimpleNamespace(
        GnssObservation=SimpleNamespace, GnssEphemMsg=SimpleNamespace, GnssProcessedData=SimpleNamespace))
    node = runpy.run_path(str(ROOT / "ros_wrapper/scripts/ros_wrapper_node.py"))["RosWrapperNode"]
    messages = []
    fake = SimpleNamespace(obs_pub=SimpleNamespace(publish=messages.append))
    node.publish_observations(fake, data, raw, o.data[0].time)
    assert len(messages) == len(data)
    for msg, row in zip(messages, raw):
        assert msg.week == 2161
        assert msg.tow == pytest.approx(358555.005, abs=1e-5)
        assert msg.SNR == [float(s) for s in row["SNR"] if s > 0]
