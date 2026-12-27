# Appendix

This is not an academic material, and the objective of this README is just to briefly introduce the GNSS principles to beginners, and the most important, to let beginners quickly run up the GNSS positioning.
## Basic ideal GNSS model

$$ P = r + C(\delta{t_r}-\delta{t^s}) + I + T + \epsilon $$

$$ r = \sqrt{{(x^s-x_r)}^2+{(y^s-y_r)}^2+{(z^s-z_r)}^2}+sagnac $$

where $r$ is the geomitric distance between the satellite and the receiver, $x^s,y^s,z^s$ are the satellite's coordinates in ECEF and $x_r,y_r,z_r$ are the receiver's coordinates in ECEF. $P$ is the pseudorange and $C$ is the speed of light. $\delta{t_r}$ and $\delta{t^s}$ represent the receiver clock bias and satellite clock bias, respectively. $I$ is the ionospheric delay and $T$ is the troposiphere deley. $\epsilon$ denotes the gaussian white noise.

## Basic weighted least squares solution

A typical GNSS positioning process is to solve the receiver's position - the $x_r,y_r,z_r$ in equation (1). We assume we only need to solve the four unknowns, including $x_r,y_r,z_r$ and $\delta{t_r}$. (If you are doing PPP, then other paramerters are also need to be estimated, here is just a brief introduction to GNSS single point positioning.). The observation function is defined below:

$$ \hat{P}_i = h_i(x,y,z,\delta{t})  $$

Here, $i$ denotes the $i_{th}$ satellite. This means the number of the observation functions is equal to the number of satellites and the measurements.

### WLS Solution Process

Linearize the observation equation at the current state estimate $\mathbf{x}_0 = [x_r, y_r, z_r, \delta{t_r}]^T$:

$$ P_i = h_i(\mathbf{x}_0) + \frac{\partial h_i}{\partial \mathbf{x}}\bigg|_{\mathbf{x}_0} \Delta\mathbf{x} + \epsilon_i $$

Expressed in matrix form, where $\mathbf{P}$ is the vector of residuals $P_i - h_i(\mathbf{x}_0)$:

$$ \mathbf{P} = \mathbf{H} \Delta\mathbf{x} + \mathbf{\epsilon} $$

where $\mathbf{H}$ is the design matrix (Jacobian matrix), and $\Delta\mathbf{x}$ is the state increment. The weighted least squares solution is:

$$ \Delta\mathbf{x} = (\mathbf{H}^T \mathbf{W} \mathbf{H})^{-1} \mathbf{H}^T \mathbf{W} \mathbf{P} $$

For independent observations with variances $v_i$, the statistical weight matrix is
$\mathbf{W} = \operatorname{diag}(1/v_i)$. The solver scales each equation by
$w_i = 1/\sqrt{v_i}$. With $\mathbf{D} = \operatorname{diag}(w_i)$, we have
$\mathbf{W} = \mathbf{D}^T\mathbf{D}$. The solver uses least squares on the scaled system

$$ \mathbf{D}\mathbf{H}\Delta\mathbf{x} \approx \mathbf{D}\mathbf{P}. $$

The argument `w` in `wls_pnt_pos` contains the row scales $w_i$.
`residual_info["W"]` and `residual_info["sqrt_weight"]` both hold
$\mathbf{D}$, while `residual_info["weight"]` holds $\mathbf{W}$.
For example, an observation with
variance 4 gets a row scale of 0.5 and a statistical weight of 0.25.

Both `goGPSW` and `RTKLIBW` return statistical weights. Use
`weight=tas.goGPSW(features)` for an array with SNR in dB-Hz and
elevation in radians. With `RTKLIBW`, each input row contains the
constellation letter and elevation in radians. Keep the observations
in the order returned by `preprocess_obs`. The inputs `wp` and `wv`
in `wls_pnt_pos_vel` are row scales, like `w`.

The solver updates $\mathbf{x} \leftarrow \mathbf{x} + \Delta\mathbf{x}$
until $\|\Delta\mathbf{x}\| \leq 10^{-3}$ or it reaches the iteration limit.

### goGPS standalone weighting

The paper profile preserves TDL-GNSS's calibration with `a=20`. The optional
`model="matlab"` profile uses the [legacy MATLAB parameter constants](https://github.com/goGPS-Project/goGPS_MATLAB/blob/620096f100ba264c252cddb21dd8a29d09eeb248/goGPS/obj/settings/Main_Settings.m#L93)
with `a=30`. Both use the combined SNR and elevation formula from
[cofactor_matrix_SA, branch 4](https://github.com/goGPS-Project/goGPS_MATLAB/blob/620096f100ba264c252cddb21dd8a29d09eeb248/goGPS/positioning/cofactor_matrix_SA.m#L55-L84).
At SNR ≥ 50 dB-Hz the entire variance factor becomes 1, even at low elevation.
Pass one epoch at a time for MATLAB's all-zero SNR or elevation fallback.
TASGNSS expects radians. The MATLAB function takes degrees.

The [MATLAB standalone solver](https://github.com/goGPS-Project/goGPS_MATLAB/blob/620096f100ba264c252cddb21dd8a29d09eeb248/goGPS/positioning/least_squares/LS_SA_code.m#L131-L146)
uses the inverse cofactor matrix once. The following inputs give the same
objective for finite positive factors `q`.

| Input data | TASGNSS call |
|---|---|
| Variance factors | `tas.wls_pnt_pos(o, nav, variance=q)` |
| Statistical weights | `tas.wls_pnt_pos(o, nav, weight=1/q)` |
| Row scales | `tas.wls_pnt_pos(o, nav, w=1/np.sqrt(q))` |

### Corrections Required in Practical GNSS Applications

In practical GNSS positioning, besides the basic geometric distance and clock bias, the following corrections need to be considered:

1. **Ionospheric Delay (I)**: Delay caused by signal propagation through the ionosphere, inversely proportional to the square of the frequency. Obtained from `get_atmosphere_delay` in preprocessing.
2. **Tropospheric Delay (T)**: Delay caused by signal propagation through the troposphere, related to elevation angle and meteorological conditions. Obtained from `get_atmosphere_delay` in preprocessing.
3. **Satellite Clock Bias ($\delta{t^s}$)**: Deviation of the satellite atomic clock from system time, provided by navigation messages. Obtained from `get_sat_pos`.
4. **Relativistic Effects**: Includes relativistic frequency shift of satellite clocks and Sagnac effect during signal propagation. Corrected in RTKLIB's `satpos` function; the satellite positions obtained are already corrected.
5. **Earth Rotation Correction**: Coordinate system changes due to Earth's rotation during signal propagation, corrected by Sagnac effect using `get_sagnac_corr`.


In the code implementation, these corrections are already accounted for in `pseudorange_observe_func` and `doppler_observe_func`.

### Example Usage

Here's an example of how to use the preprocessing and observation functions to obtain corrected observations:

```python
# Step 1: Preprocess observations to obtain corrections
from tasgnss import preprocess_obs, pseudorange_observe_func, doppler_observe_func

# Assuming 'o' is your observation data and 'nav' is navigation data
p, p_t, v, v_t, data, cdata, raw_data = preprocess_obs(o, nav, use_cache=True)

# The 'cdata' dictionary contains all necessary corrections:
# - cdata['satpos'][:,:3]: Satellite positions (already corrected for relativistic effects)
# - cdata['sdt'][:,0]: Satellite clock biases (from get_sat_pos)
# - cdata['I']: Ionospheric delays (from get_atmosphere_delay)
# - cdata['T']: Tropospheric delays (from get_atmosphere_delay)
# - cdata['sagnac']: Sagnac correction (Earth rotation correction)

# Step 2: Use observation functions to compute estimated pseudoranges and Doppler
# Initialize receiver position and clock bias
import numpy as np
pos = np.array([x0, y0, z0])  # Initial position estimate
clock_bias = np.zeros(len(SYS_NAME))  # Clock bias for each GNSS system

# Create system mask for clock bias
from tasgnss import SYS_NAME
p_t_mask = np.eye(len(SYS_NAME))[np.array([list(SYS_NAME).index(s) for s in cdata['sys']])]

# Compute estimated pseudoranges
estimated_psr, H_psr = pseudorange_observe_func(
    pos,
    np.dot(p_t_mask, clock_bias),
    cdata['satpos'][:,:3],
    cdata["sdt"][:,0],
    cdata['I'],
    cdata['T'],
    cdata['sagnac'],
    cdata['sys']
)

# Compute estimated Doppler
estimated_dop, H_dop = doppler_observe_func(
    v,  # Velocity estimate
    v_t,  # Clock drift estimate
    pos,
    cdata['satpos'][:,:3],
    cdata['satpos'][:,3:],
    cdata["sdt"][:,1],
    cdata['sys']
)

# The residuals can be computed as:
residual_psr = cdata['pr'] - estimated_psr
residual_dop = cdata['dop'] - estimated_dop
```

This example shows how the various corrections are obtained through preprocessing and then applied in the observation functions to compute estimated observations.

## Dilution of Precision (DOP)

Dilution of Precision (DOP) is a measure of how satellite geometry affects positioning accuracy. Poor satellite geometry (e.g., all satellites clustered in one part of the sky) results in higher DOP values and lower positioning accuracy, while good satellite geometry (e.g., satellites well-distributed across the sky) results in lower DOP values and higher positioning accuracy.

The most common DOP metrics are:
- **GDOP** (Geometric DOP): Overall effect on 3D position and time
- **PDOP** (Position DOP): Effect on 3D position (x, y, z)
- **HDOP** (Horizontal DOP): Effect on horizontal position (x, y)
- **VDOP** (Vertical DOP): Effect on vertical position (z)
- **TDOP** (Time DOP): Effect on time solution

### DOP Calculation

For geometry-only DOP, use unit weights. For weighted estimates, use
$\mathbf{W} = \mathbf{D}^T\mathbf{D}$, where $\mathbf{D}$ is the row scaling
matrix returned in `residual_info["W"]`. With a full-rank design matrix,
the inverse normal matrix is

$$ \mathbf{C} = (\mathbf{H}^T \mathbf{W} \mathbf{H})^{-1}
              = ((\mathbf{D}\mathbf{H})^T (\mathbf{D}\mathbf{H}))^{-1}. $$

The position columns of $\mathbf{H}$ use ECEF coordinates. Rotate the
position block of $\mathbf{C}$ into the local east, north, up frame before
computing horizontal and vertical DOP. Each observed constellation has its
own clock column. Remove unused clock columns before checking rank.

For a single clock and unit weights, let $C_{EE}$, $C_{NN}$ and $C_{UU}$
denote the diagonal entries after rotation, and $C_{tt}$ the clock entry
with clock bias expressed in metres. Then

$$ \mathrm{HDOP}=\sqrt{C_{EE}+C_{NN}},\quad \mathrm{VDOP}=\sqrt{C_{UU}},\quad
\mathrm{TDOP}=\sqrt{C_{tt}}. $$

$$ \mathrm{PDOP}=\sqrt{\mathrm{HDOP}^2+\mathrm{VDOP}^2},\quad
\mathrm{GDOP}=\sqrt{\mathrm{PDOP}^2+\mathrm{TDOP}^2}. $$

### Using wls_pnt_pos for DOP Calculation

This example uses unit weights for geometric PDOP. With the default variance
model, the same matrix calculation gives a weighted position uncertainty
whose scale depends on the observation variances.

```python
import numpy as np
import tasgnss as tas

result = tas.wls_pnt_pos(o, nav, w=1, return_residual=True)
if result["status"]:
    info = result["residual_info"]
    H = info["H"]
    active = np.any(H[:, 3:] != 0, axis=0)
    H = np.column_stack((H[:, :3], H[:, 3:][:, active]))
    A = info["W"] @ H
    if np.linalg.matrix_rank(A) == A.shape[1]:
        C = np.linalg.inv(A.T @ A)
        pdop = np.sqrt(np.trace(C[:3, :3]))
```
