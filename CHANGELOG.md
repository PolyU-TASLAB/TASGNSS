# Changelog

All notable historical changes and announcements for `TASGNSS` are archived in this file.

---

## v0.1.6 (2026-12)

- Full compatibility with `pyrtklib` and `pyrtklib5` `v0.3.0` (`Python 3.8–3.14`), while remaining backward-compatible with `pyrtklib 0.2.7` and `pyrtklib5 0.2.8` (adaptive `SNR_UNIT` dB-Hz scaling, `code2bias` / 3D `cbias`, and `demo5` frequency macros).
- Added native `pathlib.Path`, Windows Unicode / Chinese directory, `/` & `\` wildcard, and `>260`-character extended-length path support in `tas.read_obs`, with `RuntimeWarning` or `strict=True` (`FileNotFoundError` / `OSError`) diagnostics.
- Made `preprocess_obs` non-destructive, added `weakref`-tracked epoch lifetimes (reflecting zero-copy in-place observation edits and eliminating Python `id()`-reuse cache collisions), and added `use_cache=False`.
- Introduced unambiguous `wls_pnt_pos(..., variance=..., weight=..., w=...)` arguments with weighted geometry rank checks, vectorized `gogps_variance` / `gogps_weight` (`"paper"` and `"matlab"` profiles), `rtklib_variance` / `rtklib_weight` (`"rtklib"` and `"legacy"` models), and inverse-variance-weighted `irls_pnt_pos`.
- Fixed 15-tuple observation unpacking, `time2gpst` week/TOW extraction, per-satellite `raw_data` indexing, and backend-aware `prl` import in `ros_wrapper_node.py`; exported `wls_pnt_pos_vel` in `tasgnss.__all__`.

---

## 2025.11.07 (v0.1.5)

- Replaced deprecated `torch.pinv(A)` with `torch.linalg.pinv(A)` in the positioning solver.
- Added `irls_pnt_pos` for iteratively reweighted robust estimation.

## 2025.10.02

- Added runtime RTKLIB backend switching via the `rtklib=demo5` environment variable (`pyrtklib5` vs default `pyrtklib`).
