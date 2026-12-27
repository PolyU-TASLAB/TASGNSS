# TAS-GNSS Python Package

A Python package for GNSS positioning and processing by [Trustworthy AI and Autonomous Systems (TAS) Laboratory](https://polyu-taslab.github.io/), The Hong Kong Polytechnic University.


## News

### 0.1.6

**`0.1.6` is a major reliability and interface upgrade** designed to pair with the overhauled **`pyrtklib` / `pyrtklib5` `v0.3.0`** architecture (which replaces raw C pointer wrappers with AddressSanitizer-verified memory safety, a brand-new zero-copy NumPy interface, and full Windows Unicode / long-path support, keeping legacy `Arr1D*` / `.ptr` only for backward compatibility). On the `TASGNSS` side, `0.1.6` eliminates in-place observation mutation and Python `id()`-reuse cache hazards via `weakref`-tracked epoch lifetimes that automatically reflect zero-copy edits, adds native `pathlib.Path` and Windows Unicode/long-path RINEX loading with `strict` diagnostics, and introduces **new, unambiguous public interfaces** for weighting and variance modeling (`wls_pnt_pos(..., weight=..., variance=...)`, `gogps_variance` / `gogps_weight`, and `rtklib_variance` / `rtklib_weight`). **New code should use these explicit interfaces**; the older `goGPSvar` / `goGPSW` / `RTKLIBvar` / `RTKLIBW` helpers, row-scale `w=`, `nav=None` precomputed cache entries, and legacy `pyrtklib 0.2.7` / `pyrtklib5 0.2.8` backends remain supported **for backward compatibility**.

- **Backend compatibility (`pyrtklib` & `pyrtklib5` `0.3.0`)**: The default backend supports `pyrtklib` `0.2.7` and `0.3.0` (RTKLIB `2.4.3-b34`). For the demo5 backend (RTKLIB demo5 `v2.5.1` in `pyrtklib5 0.3.0`, also compatible with `0.2.8`), install `pip install -U "tasgnss[demo5]"` and set `rtklib=demo5` before importing `tasgnss`. Adapts `SNR` dB-Hz scaling (`SNR_UNIT`), `code2bias` / 3D `cbias`, and demo5 frequency macros automatically.
- **Full Windows Unicode, long-path & `pathlib.Path` support**: Paired with `pyrtklib` / `pyrtklib5` `0.3.0`, `tas.read_obs` natively accepts `pathlib.Path`, `str`, `bytes` (UTF-8 and legacy Windows ANSI/GBK), and sequences of paths with either `/` or `\` separators—supporting **Chinese / non-ASCII directory and file names**, literal bracketed folder names (e.g., `[exp]`), wildcards (`*` / `?`), and **Windows paths exceeding 260 characters (`MAX_PATH`)**, plus `RuntimeWarning` or `strict=True` (`FileNotFoundError` / `OSError`) diagnostics.
- **Non-destructive preprocessing & lifetime-safe caching**: `preprocess_obs` preserves the caller's `obs_t` in place, retries multi-GNSS (`SYS_ALL`) initialization when GPS-only SPP fails without mutating global defaults, and tracks cached epochs with weak references so entries auto-evict on garbage collection. With `nav` supplied, solvers refresh corrections (reflecting in-place zero-copy edits) and warm-start unchanged models; `use_cache=False` bypasses all cache reads/writes, and precomputed seven-item `cache_data[id(o)]` entries remain supported with `nav=None`.
- **Unified WLS/IRLS weighting & variance models**: `wls_pnt_pos` accepts explicit `variance=...`, statistical `weight=...`, or row-scale `w=...` with weighted geometry rank checks (`status=False` on rank deficiency or invalid weights). Added vectorized `gogps_variance` / `gogps_weight` (`"paper"` and `"matlab"` profiles) and `rtklib_variance` / `rtklib_weight` (`"rtklib"` and `"legacy"` models). `irls_pnt_pos` now combines robust kernel weights with inverse measurement variance.
- **ROS wrapper & public exports**: Fixed 15-tuple observation unpacking, `time2gpst` GPS week/TOW calculation, per-satellite `raw_data` indexing, and backend-aware `prl` import in `ros_wrapper_node.py`; exported `wls_pnt_pos_vel` in `tasgnss.__all__`.


### 2025.11.07
* Fix a ciritical bug in solver (torch.pinv(A)->torch.linalg.pinv(A))
* Add "irls_pnt_pos" which can support robust estimation

### 2025.10.02
We now support switching between RTKLIB backends. Set the environment variable rtklib to "demo5" to use pyrtklib5 (based on [rtklib_demo5 2.5.0 EX](https://github.com/rtklibexplorer/RTKLIB)). If unset or set to any other value, the library will default to the original pyrtklib, which is built on RTKLIB 2.4.3.
This update enables users to choose the backend that best fits their application — whether for compatibility or to leverage new features in the demo5 branch.
To update the demo5 backend, run
```
pip install -U pyrtklib5
```
To activate this version, you can set the environment before your program:
```bash
rtklib=demo5 python your_script.py
```
or set in your program as:
```python
import os
os.environ['rtklib']='demo5'
# attention, must set before import this lib
import tasgnss as tas
```


## Installation

Install the package using pip online:

```bash
pip install tasgnss
# Or include the RTKLIB demo5 backend (pyrtklib5):
pip install "tasgnss[demo5]"
```
or install by github clone:

```bash
git clone https://github.com/PolyU-TASLAB/TASGNSS.git
cd TASGNSS && pip install .
```

## Usage

After installation, you can import and use the package:

```python
import tasgnss as tas

obs,nav,sta = tas.read_obs('data/20210610/test.obs','data/20210610/sta/hksc161d.21*')
obss = tas.split_obs(obs,False)
obss = tas.filter_obs(obss,1623296137.0,1623296340.0)
print("total epochs:",len(obss))
for o in obss:
    print(f"Epoch: {tas.obs2utc(o.data[0].time)}")
    sol_wls = tas.wls_pnt_pos(o,nav)
    print(sol_wls)
```

You can try to run the example:
```bash
cd example && python3 example.py
```

### File paths

`tas.read_obs` accepts strings, `pathlib.Path` objects, or lists and tuples of
paths. Relative paths use the current working directory. In a script, anchor
the data directory at `Path(__file__).resolve().parent` when appropriate.
For Windows paths containing non-ASCII characters, use pyrtklib or pyrtklib5
0.3.0 or newer.

```python
from pathlib import Path
import tasgnss as tas

folder = Path("D:/GNSS 数据/20210610")
obs, nav, sta = tas.read_obs(folder / "test.obs", folder / "sta" / "*.21*", strict=True)
```

By default, successful reads are kept. Windows also warns about missing
or unreadable inputs. Linux and macOS keep the original RTKLIB filename
matching and quiet failure behavior. On all platforms, use `strict=True`
to raise `FileNotFoundError` for missing inputs or `OSError` for failed reads.
Each wildcard is one input.

### Custom WLS weights

Choose one input to `wls_pnt_pos` in processed observation order.
For an observation with variance 4, the three equivalent calls are

| Argument | Meaning | Example |
|---|---|---|
| `variance` | Positive variance | `variance=4` |
| `weight` | Statistical weight, typically inverse variance | `weight=0.25` |
| `w` | Existing row scale applied to both the Jacobian and residual | `w=0.5` |

Omitting all three uses the total variance from preprocessing. Use `w=1`
for ordinary least squares. The goGPS baseline can pass inverse variances
directly to `weight` for an epoch `o` and navigation data `nav`.

```python
import numpy as np
import tasgnss as tas

data = tas.preprocess_obs(o, nav)[4]
if data is not None:
    # SNR in dB-Hz and elevation in radians, in the solver's row order
    features = data[:, [9, 12]].astype(np.float64)
    precision = tas.goGPSW(features)
    result = tas.wls_pnt_pos(o, None, weight=precision, use_cache=True)
```

The default goGPS profile keeps the paper parameters used by TDL-GNSS
(`a=20`, `A=30`, thresholds 10 and 50 dB-Hz). For the legacy MATLAB
standalone combined model, use `tas.goGPSW(features, model="matlab")`.
It uses `a=30` and falls back to equal weights for an epoch with all-zero
SNR or all-zero elevation. In both profiles the full variance factor is 1
at and above 50 dB-Hz.

Existing learned scales still go directly to `w`, `wp` or `wv`.
When using `w` with inverse variances, pass `w=np.sqrt(precision)`.
Check `result["status"]` for invalid weights or insufficient rank.
The RTKLIB elevation variance now follows the selected backend's
single-frequency defaults. To reproduce the earlier elevation term, use
`RTKLIBvar(el, sys, model="legacy")` or `variance_model="legacy"` during
preprocessing or solving with fresh navigation data.

## ROS Wrapper Usage

The `ros_wrapper` package provides a ROS node that processes GNSS data and publishes ROS messages. To use it:

1. Make sure you have ROS installed and sourced.
2. Build the package:
   ```bash
   cd /path/to/your/ros/workspace
   catkin_make
   source devel/setup.bash
   ```
3. Run the ROS wrapper node:
   ```bash
   rosrun ros_wrapper ros_wrapper_node.py
   ```
   
   You can specify the observation and navigation files, as well as the UTC time range using ROS parameters:
   ```bash
   rosrun ros_wrapper ros_wrapper_node.py _obs_file:='data/20210610/test.obs' _nav_file:='data/20210610/sta/hksc161d.21*' _start_utc:=1623296137.0 _end_utc:=1623296340.0
   ```

   The node will publish the following topics:
   - `/gnss_observations`: GNSS observation data
   - `/gnss_ephemeris`: GNSS ephemeris data
   - `/gnss_processed_data`: Processed GNSS data

## Documentation

For detailed documentation, please visit: [Document](https://polyu-taslab.github.io/TASGNSS/)


