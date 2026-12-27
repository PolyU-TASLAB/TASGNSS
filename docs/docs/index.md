# TASGNSS

A Pythonic GNSS positioning and preprocessing package developed by the [Trustworthy AI and Autonomous Systems (TAS) Laboratory](https://polyu-taslab.github.io/), The Hong Kong Polytechnic University, built on [`pyrtklib`](https://github.com/IPNL-POLYU/pyrtklib) and [`pyrtklib5`](https://github.com/IPNL-POLYU/pyrtklib_demo5).

## Overview

`TASGNSS` processes multi-GNSS RINEX observations and ephemerides to compute receiver position, velocity, clock bias/drift, atmospheric corrections, and residuals via Weighted Least Squares (WLS) and Iteratively Reweighted Least Squares (IRLS), supporting standard GNSS positioning as well as differentiable deep-learning-aided positioning ([`TDL-GNSS`](https://github.com/ebhrz/TDL-GNSS)).

## What's New in `v0.1.6`

- **Full `pyrtklib` & `pyrtklib5` `v0.3.0` support (`Python 3.8–3.14`)**: Pairs with the memory-safe, zero-copy NumPy `v0.3.0` backends (RTKLIB `v2.4.3-b34` and RTKLIB demo5 `v2.5.1`), automatically adapting `SNR` dB-Hz scaling, 3D `cbias` / `code2bias`, and demo5 frequency constants while remaining compatible with `pyrtklib 0.2.7` / `pyrtklib5 0.2.8`.
- **First-class Windows Unicode, long-path & `pathlib.Path` support**: `tas.read_obs` natively accepts `pathlib.Path`, `str`, `bytes`, `/` or `\` wildcards, Chinese / non-ASCII paths, and Windows paths exceeding `260` characters (`MAX_PATH`), with `strict=True` diagnostics.
- **Non-destructive preprocessing & `weakref`-safe epoch cache**: Preserves caller `obs_t` objects in place, reflects zero-copy edits automatically, and eliminates Python `id()`-reuse cache collisions.
- **Explicit WLS / IRLS statistical weighting**: `wls_pnt_pos` accepts `variance=...`, `weight=...`, or legacy row-scale `w=...` with rank checks, alongside vectorized `gogps_variance` / `gogps_weight` (`"paper"` and `"matlab"` profiles) and `rtklib_variance` / `rtklib_weight`.

## Installation & Backend Selection

```bash
pip install -U tasgnss
# Or install with the RTKLIB demo5 v2.5.1 backend (pyrtklib5):
pip install -U "tasgnss[demo5]"
```

By default, `tasgnss` uses `pyrtklib` (RTKLIB `v2.4.3-b34`). Set `rtklib=demo5` **before importing `tasgnss`** to switch to `pyrtklib5` (RTKLIB demo5 `v2.5.1`):

```bash
rtklib=demo5 python your_script.py
```

or in Python:

```python
import os
os.environ["rtklib"] = "demo5"  # Must be set before importing tasgnss
import tasgnss as tas
```

## Key Features

- Weighted Least Squares (`wls_pnt_pos`, `wls_pnt_pos_vel`) and Robust IRLS (`irls_pnt_pos`) positioning
- Multi-GNSS constellation support (GPS, GLONASS, Galileo, BeiDou, QZSS)
- Ionospheric, tropospheric, satellite clock, relativistic, and Sagnac corrections
- Vectorized goGPS and RTKLIB elevation/SNR variance & weight models
- Differentiable PyTorch integration for tightly coupled deep learning + GNSS

## Documentation

- [API Reference](api.md)
- [Appendix: WLS Mathematical Formulation, Weighting & DOP](appendix.md)
