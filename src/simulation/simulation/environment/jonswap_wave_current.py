# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Generate JONSWAP wave fields and their induced water current."""

import numpy as np


def jonswap_spectrum(f, alpha, g, f_p, gamma):
    """Return the JONSWAP spectrum at each supplied frequency."""
    frequency = np.clip(f, 1e-10, None)
    sigma = np.where(frequency <= f_p, 0.07, 0.09)
    exponent = -(
        (frequency - f_p) ** 2
        / (2 * sigma**2 * f_p**2)
    )
    spectrum = (
        alpha
        * g**2
        / ((2 * np.pi) ** 4 * frequency**5)
        * np.exp(-5 / 4 * (f_p / frequency) ** 4)
        * gamma ** np.exp(exponent)
    )
    return spectrum


def direction_distribution(theta, theta0=0):
    """Return the cosine-squared directional spreading distribution."""
    theta_diff = theta - theta0
    theta_diff = (theta_diff + np.pi) % (2 * np.pi) - np.pi
    mask = np.abs(theta_diff) <= np.pi / 2
    distribution = np.zeros_like(theta)
    distribution[mask] = (
        (2 / np.pi) * np.cos(theta_diff[mask]) ** 2
    )
    return distribution


def solve_k(omega, h, g=9.81, tol=1e-6, max_iter=100):
    """Solve the finite-depth dispersion relation for wave number."""
    wave_number = omega**2 / g
    for _ in range(max_iter):
        tanh_kh = np.tanh(wave_number * h)
        residual = g * wave_number * tanh_kh - omega**2
        derivative = (
            g * tanh_kh
            + g
            * wave_number
            * h
            * (1 - tanh_kh**2)
        )
        delta = residual / (derivative + 1e-12)
        wave_number -= delta
        if np.max(np.abs(delta)) < tol:
            break
    return wave_number


alpha = 0.01
gamma = 3.3
f_p = 0.1

g = 9.81
theta0 = 0
t = 5
h = 45

n_freq, n_dir = 10, 10
f = np.linspace(0.05, 3 * f_p, n_freq)
theta = np.linspace(-np.pi / 2, np.pi / 2, n_dir)
F, Theta = np.meshgrid(f, theta, indexing='ij')

S_f = jonswap_spectrum(F, alpha, g, f_p, gamma)
D_theta = direction_distribution(Theta, theta0)
S_total = S_f * D_theta

a = np.sqrt(
    2
    * S_total
    * (f[1] - f[0])
    * (theta[1] - theta[0])
)

omega = 2 * np.pi * F
k = solve_k(omega, h)

a_ext = a[..., np.newaxis, np.newaxis]
k_ext = k[..., np.newaxis, np.newaxis]
omega_ext = omega[..., np.newaxis, np.newaxis]
theta_ext = Theta[..., np.newaxis, np.newaxis]

kx = k_ext * np.cos(theta_ext)
ky = k_ext * np.sin(theta_ext)


def calculate_wave(
    x_max,
    y_max,
    t,
    x_min=0,
    y_min=0,
    resolution=1.5,
    rand_phase=None,
):
    """Calculate the wave elevation field and component phases."""
    if rand_phase is None:
        rand_phase = np.random.rand(*F.shape) * 2 * np.pi

    phi_ext = rand_phase[..., np.newaxis, np.newaxis]
    x_count = int((x_max - x_min) / resolution)
    y_count = int((y_max - y_min) / resolution)
    x_grid = np.linspace(x_min, x_max, x_count)
    y_grid = np.linspace(y_min, y_max, y_count)
    x_mesh, y_mesh = np.meshgrid(x_grid, y_grid)

    phase = (
        kx * x_mesh
        + ky * y_mesh
        - omega_ext * t
        + phi_ext
    )
    elevation = np.sum(a_ext * np.cos(phase), axis=(0, 1))
    return elevation, phase


def calculate_current(phase, z, h=30):
    """Calculate horizontal current induced by the wave components."""
    if isinstance(h, np.ndarray):
        from scipy.ndimage import zoom

        shape_x, shape_y = phase.shape[-2:]
        shape_hx, shape_hy = h.shape
        zoom_factor = (shape_x / shape_hx, shape_y / shape_hy)
        h = zoom(h, zoom_factor, order=1)
        h = h[np.newaxis, np.newaxis, ...]

    kh = k_ext * h
    coefficient = (
        a_ext
        * omega_ext
        * np.cosh(k_ext * (-z + h))
        / np.sinh(kh + 1e-12)
    )
    current_u = np.sum(
        coefficient * np.cos(theta_ext) * np.cos(phase),
        axis=(0, 1),
    )
    current_v = np.sum(
        coefficient * np.sin(theta_ext) * np.cos(phase),
        axis=(0, 1),
    )
    return current_u, current_v


def constrain(x_min, value, x_max):
    """Clamp a scalar value to the closed interval."""
    if x_min <= value <= x_max:
        return value
    if value < x_min:
        return x_min
    return x_max


def get_cur_idx(
    x_max,
    y_max,
    x,
    y,
    x_min=0,
    y_min=0,
    resolution=1.5,
):
    """Return legacy grid indices and interpolation residuals."""
    x = constrain(x_min, x, x_max - 0.1)
    y = constrain(y_min, y, y_max - 0.1)
    x_count = int((x_max - x_min) / resolution)
    y_count = int((y_max - y_min) / resolution)
    x_grid = np.linspace(x_min, x_max, x_count)
    y_grid = np.linspace(y_min, y_max, y_count)
    x_idx = np.where(x >= x_grid)[0][-1]
    y_idx = np.where(y >= y_grid)[0][-1]
    x_resid = x - x_grid[x_idx]
    y_resid = y - y_grid[y_idx]

    # Preserve the historical return order. The point-query helpers rely on
    # this paired swap, even though the names are counter-intuitive.
    return y_idx, x_idx, y_resid, x_resid


def interpolate(
    u_11,
    u_12,
    u_21,
    u_22,
    x_resid,
    y_resid,
    resolution,
):
    """Bilinearly interpolate four neighboring grid values."""
    u1 = (
        (resolution - x_resid) / resolution * u_11
        + x_resid / resolution * u_12
    )
    u2 = (
        (resolution - x_resid) / resolution * u_21
        + x_resid / resolution * u_22
    )
    return (
        (resolution - y_resid) / resolution * u1
        + y_resid / resolution * u2
    )


def get_pointwave(
    Z,
    x_max,
    y_max,
    x,
    y,
    x_min=0,
    y_min=0,
    resolution=1.5,
):
    """Interpolate wave elevation at one horizontal position."""
    x_idx, y_idx, x_resid, y_resid = get_cur_idx(
        x_max,
        y_max,
        x,
        y,
        x_min,
        y_min,
        resolution=resolution,
    )
    return interpolate(
        Z[x_idx, y_idx],
        Z[x_idx + 1, y_idx],
        Z[x_idx, y_idx + 1],
        Z[x_idx + 1, y_idx + 1],
        x_resid,
        y_resid,
        resolution,
    )


def get_pointcurrent(
    U,
    V,
    x_max,
    y_max,
    x,
    y,
    x_min=0,
    y_min=0,
    resolution=1.5,
):
    """Interpolate both current components at one horizontal position."""
    x_idx, y_idx, x_resid, y_resid = get_cur_idx(
        x_max,
        y_max,
        x,
        y,
        x_min,
        y_min,
        resolution=resolution,
    )
    point_u = interpolate(
        U[x_idx, y_idx],
        U[x_idx + 1, y_idx],
        U[x_idx, y_idx + 1],
        U[x_idx + 1, y_idx + 1],
        x_resid,
        y_resid,
        resolution,
    )
    point_v = interpolate(
        V[x_idx, y_idx],
        V[x_idx + 1, y_idx],
        V[x_idx, y_idx + 1],
        V[x_idx + 1, y_idx + 1],
        x_resid,
        y_resid,
        resolution,
    )
    return point_u, point_v


class JonswapCurrentField:
    """Provide deterministic point currents from one seeded wave field."""

    def __init__(
        self,
        area_x_m,
        area_y_m,
        *,
        water_depth_m,
        amplitude=1.0,
        resolution_m=5.0,
        seed=0,
    ):
        """Store field geometry and create one fixed random phase set."""
        values = (
            area_x_m,
            area_y_m,
            water_depth_m,
            resolution_m,
        )
        if not all(np.isfinite(float(value)) for value in values):
            raise ValueError('field geometry must be finite')
        if any(float(value) <= 0.0 for value in values):
            raise ValueError('field geometry must be positive')
        if not np.isfinite(float(amplitude)) or amplitude < 0.0:
            raise ValueError('amplitude must be finite and non-negative')
        if int(area_x_m / resolution_m) < 2:
            raise ValueError('x resolution must create at least two points')
        if int(area_y_m / resolution_m) < 2:
            raise ValueError('y resolution must create at least two points')
        self.area_x_m = float(area_x_m)
        self.area_y_m = float(area_y_m)
        self.water_depth_m = float(water_depth_m)
        self.amplitude = float(amplitude)
        self.resolution_m = float(resolution_m)
        self.seed = _validate_seed(seed)
        self.reset()

    def reset(self, seed=None):
        """Reset the fixed component phases from one explicit seed."""
        if seed is not None:
            self.seed = _validate_seed(seed)
        rng = np.random.default_rng(self.seed)
        self._phase_offset = rng.uniform(0.0, 2.0 * np.pi, F.shape)

    def sample(self, positions_m, time_s):
        """Return horizontal NED current rows for ``[x, y, depth]``."""
        positions = np.asarray(positions_m, dtype=float)
        if positions.ndim != 2 or positions.shape[1] != 3:
            raise ValueError('positions_m must have shape (N, 3)')
        if not np.all(np.isfinite(positions)):
            raise ValueError('positions_m must contain finite values')
        if not np.isfinite(float(time_s)):
            raise ValueError('time_s must be finite')
        _, phase = calculate_wave(
            self.area_x_m,
            self.area_y_m,
            float(time_s),
            resolution=self.resolution_m,
            rand_phase=self._phase_offset,
        )
        rows = []
        for x_m, y_m, depth_m in positions:
            depth_m = float(np.clip(
                depth_m,
                0.0,
                self.water_depth_m,
            ))
            current_u, current_v = calculate_current(
                phase,
                depth_m,
                h=self.water_depth_m,
            )
            point_u, point_v = get_pointcurrent(
                current_u,
                current_v,
                self.area_x_m,
                self.area_y_m,
                x_m,
                y_m,
                resolution=self.resolution_m,
            )
            rows.append((point_u, point_v))
        return self.amplitude * np.asarray(rows, dtype=float)


def _validate_seed(seed):
    if not isinstance(seed, int) or seed < 0:
        raise ValueError('seed must be a non-negative integer')
    return seed
