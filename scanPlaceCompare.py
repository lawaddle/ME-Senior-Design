from build123d import *
import numpy as np
import pandas as pd
import datetime

RAY_START_Z_MM = (120.0+80.0+77.0)
NUM_POINTS = 300

# 600 mm x 600 mm bed bounds (change to -300.0 / 300.0 if bed origin is at center)
BED_X_MIN_MM = 0.0
BED_X_MAX_MM = 450.0
BED_Y_MIN_MM = 0.0
BED_Y_MAX_MM = 450.0

# Height deviation inspection settings (in mm)
HEIGHT_TOL_MM = 0.75
PART_ACTIVE_Z_MM = 0.5

# Memory tuning knobs
PARTICLE_BATCH_SIZE = 5000
MAX_PF_MEASUREMENTS = 25000  # Set to None to use all points during particle filter

def get_height_at_xy(obj, x_meas: float, y_meas: float, ray_z: float = RAY_START_Z_MM) -> float:
    """Cast a -Z ray from (x_meas, y_meas, ray_z) in mm and return highest hit Z, or 0.0."""
    vertical_axis = Axis((x_meas, y_meas, ray_z), (0, 0, -1))
    intercepts = vertical_axis.intersect(obj)
    try:
        top_vertex = intercepts.vertices().sort_by(Axis.Z)[-1]
        return float(top_vertex.Z)
    except (AttributeError, IndexError):
        return 0.0


def build_cad_height_grid(part, x_min: float, x_max: float, y_min: float, y_max: float, n: int):
    """Build a 2D height lookup grid in CAD coordinates (mm)."""
    x_arr = np.linspace(x_min, x_max, n)
    y_arr = np.linspace(y_min, y_max, n)
    height_grid = np.zeros((n, n), dtype=np.float64)

    for ix, x_val in enumerate(x_arr):
        for iy, y_val in enumerate(y_arr):
            height_grid[ix, iy] = get_height_at_xy(part, float(x_val), float(y_val))
        print("row: " + str(ix + 1) + " out of " + str(n) + " completed for cad grid")

    return x_arr, y_arr, height_grid


def bilinear_sample_grid(
    x_arr: np.ndarray,
    y_arr: np.ndarray,
    grid: np.ndarray,
    pts_x: np.ndarray,
    pts_y: np.ndarray,
    out_of_bounds_val: float = 0.0,
) -> np.ndarray:
    """Vectorized bilinear interpolation on a regular CAD height grid."""
    nx, ny = len(x_arr), len(y_arr)
    dx = (x_arr[-1] - x_arr[0]) / (nx - 1)
    dy = (y_arr[-1] - y_arr[0]) / (ny - 1)

    u = (pts_x - x_arr[0]) / dx
    v = (pts_y - y_arr[0]) / dy

    in_bounds = (u >= 0.0) & (u <= nx - 1) & (v >= 0.0) & (v <= ny - 1)

    u_clamped = np.clip(u, 0.0, nx - 1.000001)
    v_clamped = np.clip(v, 0.0, ny - 1.000001)

    x0 = np.floor(u_clamped).astype(np.int64)
    y0 = np.floor(v_clamped).astype(np.int64)
    x1 = np.minimum(x0 + 1, nx - 1)
    y1 = np.minimum(y0 + 1, ny - 1)

    wx = u_clamped - x0
    wy = v_clamped - y0

    h00 = grid[x0, y0]
    h10 = grid[x1, y0]
    h01 = grid[x0, y1]
    h11 = grid[x1, y1]

    interp = (
        (1.0 - wx) * (1.0 - wy) * h00
        + wx * (1.0 - wy) * h10
        + (1.0 - wx) * wy * h01
        + wx * wy * h11
    )
    return np.where(in_bounds, interp, out_of_bounds_val)


def bed_to_cad_xy(
    x_bed: np.ndarray,
    y_bed: np.ndarray,
    part_x_mm: float,
    part_y_mm: float,
    theta_rad: float,
):
    """Map bed coordinates (mm) into CAD local coordinates (mm) for pose (part_x_mm, part_y_mm, theta_rad)."""
    cos_t = np.cos(theta_rad)
    sin_t = np.sin(theta_rad)
    dx_bed = x_bed - part_x_mm
    dy_bed = y_bed - part_y_mm
    x_cad = cos_t * dx_bed + sin_t * dy_bed
    y_cad = -sin_t * dx_bed + cos_t * dy_bed
    return x_cad, y_cad


def load_measurements_csv(csv_path: str):
    """Load x_bed_mm, y_bed_mm, height_mm columns from CSV."""
    #elapsed_s, x_steps, y_steps, z_steps, x_mm, y_mm, sensor_voltage_v, distance_mm, relative_mm, alarm



    df = pd.read_csv(csv_path)
    x_meas = df.iloc[:, 5].to_numpy(dtype=np.float64)
    y_meas = df.iloc[:, 6].to_numpy(dtype=np.float64)
    z_meas = df.iloc[:, 9].to_numpy(dtype=np.float64)
    z_meas = 200 - z_meas
    z_meas[z_meas > (120+80+62)] = 0
    return x_meas, y_meas, z_meas


# def systematic_resample(weights: np.ndarray, rng: np.random.Generator) -> np.ndarray:
#     """Low-variance systematic resampling."""
#     n_particles = len(weights)
#     positions = (rng.random() + np.arange(n_particles)) / n_particles
#     cumsum = np.cumsum(weights)
#     cumsum[-1] = 1.0
#     return np.searchsorted(cumsum, positions)


def systematic_resample(weights: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """Low-variance systematic resampling."""
    n_particles = len(weights)
    positions = (rng.random() + np.arange(n_particles)) / n_particles
    cumsum = np.cumsum(weights, dtype=np.float64)
    cumsum[-1] = 1.0
    return np.searchsorted(cumsum, positions)


def _evaluate_particle_huber_sums(
    particles_batch: np.ndarray,
    x_arr: np.ndarray,
    y_arr: np.ndarray,
    cad_grid: np.ndarray,
    x_meas: np.ndarray,
    y_meas: np.ndarray,
    z_meas: np.ndarray,
    huber_delta_mm: float,
) -> np.ndarray:
    """Compute sum of Huber losses across measurements for a batch of particles."""
    px = particles_batch[:, 0][:, None].astype(np.float32)
    py = particles_batch[:, 1][:, None].astype(np.float32)
    th = particles_batch[:, 2][:, None].astype(np.float32)

    cos_t = np.cos(th)
    sin_t = np.sin(th)

    xm = x_meas[None, :].astype(np.float32)
    ym = y_meas[None, :].astype(np.float32)
    zm = z_meas[None, :].astype(np.float32)

    dx_bed = xm - px
    dy_bed = ym - py

    x_cad = cos_t * dx_bed + sin_t * dy_bed
    y_cad = -sin_t * dx_bed + cos_t * dy_bed

    # Free intermediate delta arrays promptly
    del dx_bed, dy_bed

    expected_z = bilinear_sample_grid(
        x_arr,
        y_arr,
        cad_grid,
        x_cad.ravel(),
        y_cad.ravel(),
        out_of_bounds_val=0.0,
    ).reshape(particles_batch.shape[0], -1)

    del x_cad, y_cad

    residuals = zm - expected_z
    del expected_z

    abs_res = np.abs(residuals)
    delta = np.float32(huber_delta_mm)
    half_delta_sq = np.float32(0.5 * huber_delta_mm * huber_delta_mm)

    # In-place / minimal allocation Huber loss
    quad_mask = abs_res <= delta
    huber_cost = np.where(
        quad_mask,
        np.float32(0.5) * residuals * residuals,
        delta * abs_res - half_delta_sq,
    )
    return np.sum(huber_cost, axis=1, dtype=np.float64)


def run_bed_particle_filter(
    x_arr: np.ndarray,
    y_arr: np.ndarray,
    cad_grid: np.ndarray,
    x_meas: np.ndarray,
    y_meas: np.ndarray,
    z_meas: np.ndarray,
    bed_bounds: tuple[float, float, float, float] = (0.0, 600.0, 0.0, 600.0),
    num_particles: int = 12000,
    num_iterations: int = 50,
    sigma_z_mm: float = 0.25,
    huber_delta_mm: float = 2.0,
    part_z_threshold_mm: float = 0.5,
    particle_batch_size: int = PARTICLE_BATCH_SIZE,
    max_measurements: int | None = MAX_PF_MEASUREMENTS,
    seed: int = 42,
):
    """
    Global 2D + full 360-degree particle filter on a 600x600 mm bed (all lengths in mm).
    Uses batched particle evaluation to keep peak RAM low.
    """
    rng = np.random.default_rng(seed)
    bx_min, bx_max, by_min, by_max = bed_bounds
    bed_span_x = bx_max - bx_min
    bed_span_y = by_max - by_min

    # Optional measurement subsampling for faster, low-memory pose search
    if max_measurements is not None and len(x_meas) > max_measurements:
        sample_idx = rng.choice(len(x_meas), size=max_measurements, replace=False)
        x_pf = x_meas[sample_idx]
        y_pf = y_meas[sample_idx]
        z_pf = z_meas[sample_idx]
    else:
        x_pf, y_pf, z_pf = x_meas, y_meas, z_meas

    n_pf_pts = len(x_pf)

    weights_cad = np.maximum(cad_grid, 0.0, dtype=np.float64)
    cad_mass = float(np.sum(weights_cad))
    if cad_mass > 0.0:
        # Compute CAD centroid without creating full 2D meshgrids
        col_sums = np.sum(weights_cad, axis=1)
        row_sums = np.sum(weights_cad, axis=0)
        cad_cx = float(np.sum(x_arr * col_sums) / cad_mass)
        cad_cy = float(np.sum(y_arr * row_sums) / cad_mass)
    else:
        cad_cx = 0.5 * (x_arr[0] + x_arr[-1])
        cad_cy = 0.5 * (y_arr[0] + y_arr[-1])
    del weights_cad

    cad_radius = 0.5 * np.hypot(x_arr[-1] - x_arr[0], y_arr[-1] - y_arr[0])

    on_part = z_pf > part_z_threshold_mm
    if np.any(on_part):
        w_meas = z_pf[on_part]
        meas_cx = float(np.sum(x_pf[on_part] * w_meas) / np.sum(w_meas))
        meas_cy = float(np.sum(y_pf[on_part] * w_meas) / np.sum(w_meas))
    else:
        meas_cx = float(np.mean(x_pf))
        meas_cy = float(np.mean(y_pf))

    n_guided = int(0.75 * num_particles)
    n_global = num_particles - n_guided

    particles = np.empty((num_particles, 3), dtype=np.float64)

    theta_guided = np.linspace(-np.pi, np.pi, n_guided, endpoint=False)
    theta_guided = rng.permutation(theta_guided) + rng.uniform(
        -np.pi / n_guided, np.pi / n_guided, size=n_guided
    )
    rot_cad_x = np.cos(theta_guided) * cad_cx - np.sin(theta_guided) * cad_cy
    rot_cad_y = np.sin(theta_guided) * cad_cx + np.cos(theta_guided) * cad_cy

    jitter_r = max(cad_radius * 0.6, 25.0)
    particles[:n_guided, 0] = meas_cx - rot_cad_x + rng.normal(0.0, jitter_r, size=n_guided)
    particles[:n_guided, 1] = meas_cy - rot_cad_y + rng.normal(0.0, jitter_r, size=n_guided)
    particles[:n_guided, 2] = theta_guided

    particles[n_guided:, 0] = rng.uniform(bx_min, bx_max, size=n_global)
    particles[n_guided:, 1] = rng.uniform(by_min, by_max, size=n_global)
    particles[n_guided:, 2] = rng.uniform(-np.pi, np.pi, size=n_global)

    sigma_schedule = np.geomspace(max(sigma_z_mm * 14.0, 3.5), sigma_z_mm, num_iterations)

    best_pose = particles[0].copy()
    best_huber_score = np.inf
    sum_huber = np.empty(num_particles, dtype=np.float64)

    for step, sig in enumerate(sigma_schedule):
        for start in range(0, num_particles, particle_batch_size):
            end = min(start + particle_batch_size, num_particles)
            sum_huber[start:end] = _evaluate_particle_huber_sums(
                particles_batch=particles[start:end],
                x_arr=x_arr,
                y_arr=y_arr,
                cad_grid=cad_grid,
                x_meas=x_pf,
                y_meas=y_pf,
                z_meas=z_pf,
                huber_delta_mm=huber_delta_mm,
            )

        mean_huber = sum_huber / max(n_pf_pts, 1)
        step_best_idx = int(np.argmin(mean_huber))
        if mean_huber[step_best_idx] < best_huber_score:
            best_huber_score = float(mean_huber[step_best_idx])
            best_pose = particles[step_best_idx].copy()

        log_weights = -sum_huber / (sig ** 2)
        log_weights -= np.max(log_weights)
        weights = np.exp(log_weights)
        weights /= np.sum(weights)

        indices = systematic_resample(weights, rng)
        particles = particles[indices]

        if step < int(0.4 * num_iterations):
            n_inject = max(1, int(0.04 * num_particles))
            inject_idx = rng.choice(num_particles, size=n_inject, replace=False)
            inj_th = rng.uniform(-np.pi, np.pi, size=n_inject)
            inj_rcx = np.cos(inj_th) * cad_cx - np.sin(inj_th) * cad_cy
            inj_rcy = np.sin(inj_th) * cad_cx + np.cos(inj_th) * cad_cy
            particles[inject_idx, 0] = meas_cx - inj_rcx + rng.normal(0.0, jitter_r, size=n_inject)
            particles[inject_idx, 1] = meas_cy - inj_rcy + rng.normal(0.0, jitter_r, size=n_inject)
            particles[inject_idx, 2] = inj_th

        progress = step / max(num_iterations - 1, 1)
        decay = (1.0 - progress) ** 1.8 + 0.01
        pos_noise_x = max(cad_radius * 0.25, bed_span_x * 0.03) * decay
        pos_noise_y = max(cad_radius * 0.25, bed_span_y * 0.03) * decay
        rot_noise = np.deg2rad(15.0) * decay

        particles[:, 0] += rng.normal(0.0, pos_noise_x, size=num_particles)
        particles[:, 1] += rng.normal(0.0, pos_noise_y, size=num_particles)
        particles[:, 2] += rng.normal(0.0, rot_noise, size=num_particles)
        particles[:, 2] = (particles[:, 2] + np.pi) % (2.0 * np.pi) - np.pi

    part_x, part_y, part_th = best_pose
    return {
        "part_x_mm": float(part_x),
        "part_y_mm": float(part_y),
        "theta_rad": float(part_th),
        "theta_deg": float(np.rad2deg(part_th)),
    }

def refine_pose_exact_cad(
    part,
    initial_pose: dict,
    x_meas: np.ndarray,
    y_meas: np.ndarray,
    z_meas: np.ndarray,
    num_candidates: int = 40,
    xy_radius_mm: float = 1.5,
    deg_radius: float = 1.5,
    seed: int = 42,
):
    """
    Evaluates exact build123d ray intersections ONLY at transformed CSV (x_meas, y_meas)
    points around the coarse particle-filter estimate.
    """
    rng = np.random.default_rng(seed)
    px0 = initial_pose["part_x_mm"]
    py0 = initial_pose["part_y_mm"]
    th0 = initial_pose["theta_rad"]

    candidates = np.column_stack([
        px0 + rng.normal(0.0, xy_radius_mm, size=num_candidates),
        py0 + rng.normal(0.0, xy_radius_mm, size=num_candidates),
        th0 + rng.normal(0.0, np.deg2rad(deg_radius), size=num_candidates),
    ])
    candidates[0] = [px0, py0, th0]

    best_pose = candidates[0].copy()
    best_rmse = np.inf

    for px, py, th in candidates:
        cos_t, sin_t = np.cos(th), np.sin(th)
        dx_bed = x_meas - px
        dy_bed = y_meas - py
        x_cad = cos_t * dx_bed + sin_t * dy_bed
        y_cad = -sin_t * dx_bed + cos_t * dy_bed

        expected_z = np.array(
            [get_height_at_xy(part, float(xc), float(yc)) for xc, yc in zip(x_cad, y_cad)],
            dtype=np.float64,
        )
        rmse = float(np.sqrt(np.mean((z_meas - expected_z) ** 2)))
        if rmse < best_rmse:
            best_rmse = rmse
            best_pose = np.array([px, py, th])

    return {
        "x_bed_mm": float(best_pose[0]),
        "y_bed_mm": float(best_pose[1]),
        "theta_rad": float(best_pose[2]),
        "theta_deg": float(np.rad2deg(best_pose[2])),
        "rmse_z_mm": best_rmse,
    }

def run_bed_particle_filter_old(
    x_arr: np.ndarray,
    y_arr: np.ndarray,
    cad_grid: np.ndarray,
    x_meas: np.ndarray,
    y_meas: np.ndarray,
    z_meas: np.ndarray,
    bed_bounds: tuple[float, float, float, float] = (0.0, 600.0, 0.0, 600.0),
    num_particles: int = 12000,
    num_iterations: int = 50,
    sigma_z_mm: float = 0.25,
    huber_delta_mm: float = 2.0,
    part_z_threshold_mm: float = 0.5,
    seed: int = 42,
):
    """
    Global 2D + full 360-degree particle filter on a 600x600 mm bed (all lengths in mm).
    """
    rng = np.random.default_rng(seed)
    bx_min, bx_max, by_min, by_max = bed_bounds
    bed_span_x = bx_max - bx_min
    bed_span_y = by_max - by_min

    weights_cad = np.maximum(cad_grid, 0.0)
    xx, yy = np.meshgrid(x_arr, y_arr, indexing="ij")
    if np.sum(weights_cad) > 0:
        cad_cx = float(np.sum(xx * weights_cad) / np.sum(weights_cad))
        cad_cy = float(np.sum(yy * weights_cad) / np.sum(weights_cad))
    else:
        cad_cx = 0.5 * (x_arr[0] + x_arr[-1])
        cad_cy = 0.5 * (y_arr[0] + y_arr[-1])

    cad_radius = 0.5 * np.hypot(x_arr[-1] - x_arr[0], y_arr[-1] - y_arr[0])

    on_part = z_meas > part_z_threshold_mm
    if np.any(on_part):
        w_meas = z_meas[on_part]
        meas_cx = float(np.sum(x_meas[on_part] * w_meas) / np.sum(w_meas))
        meas_cy = float(np.sum(y_meas[on_part] * w_meas) / np.sum(w_meas))
    else:
        meas_cx = float(np.mean(x_meas))
        meas_cy = float(np.mean(y_meas))

    n_guided = int(0.75 * num_particles)
    n_global = num_particles - n_guided

    particles = np.empty((num_particles, 3), dtype=np.float64)

    theta_guided = np.linspace(-np.pi, np.pi, n_guided, endpoint=False)
    theta_guided = rng.permutation(theta_guided) + rng.uniform(
        -np.pi / n_guided, np.pi / n_guided, size=n_guided
    )
    rot_cad_x = np.cos(theta_guided) * cad_cx - np.sin(theta_guided) * cad_cy
    rot_cad_y = np.sin(theta_guided) * cad_cx + np.cos(theta_guided) * cad_cy

    jitter_r = max(cad_radius * 0.6, 25.0)
    particles[:n_guided, 0] = meas_cx - rot_cad_x + rng.normal(0.0, jitter_r, size=n_guided)
    particles[:n_guided, 1] = meas_cy - rot_cad_y + rng.normal(0.0, jitter_r, size=n_guided)
    particles[:n_guided, 2] = theta_guided

    particles[n_guided:, 0] = rng.uniform(bx_min, bx_max, size=n_global)
    particles[n_guided:, 1] = rng.uniform(by_min, by_max, size=n_global)
    particles[n_guided:, 2] = rng.uniform(-np.pi, np.pi, size=n_global)

    sigma_schedule = np.geomspace(max(sigma_z_mm * 14.0, 3.5), sigma_z_mm, num_iterations)

    best_pose = None
    best_huber_score = np.inf

    for step, sig in enumerate(sigma_schedule):
        px = particles[:, 0][:, None]
        py = particles[:, 1][:, None]
        th = particles[:, 2][:, None]

        cos_t = np.cos(th)
        sin_t = np.sin(th)

        dx_bed = x_meas[None, :] - px
        dy_bed = y_meas[None, :] - py

        X_cad = cos_t * dx_bed + sin_t * dy_bed
        Y_cad = -sin_t * dx_bed + cos_t * dy_bed

        expected_z = bilinear_sample_grid(
            x_arr,
            y_arr,
            cad_grid,
            X_cad.ravel(),
            Y_cad.ravel(),
            out_of_bounds_val=0.0,
        ).reshape(num_particles, -1)

        residuals = z_meas[None, :] - expected_z
        abs_res = np.abs(residuals)

        huber_cost = np.where(
            abs_res <= huber_delta_mm,
            0.5 * residuals ** 2,
            huber_delta_mm * (abs_res - 0.5 * huber_delta_mm),
        )
        mean_huber = np.mean(huber_cost, axis=1)

        log_weights = -np.sum(huber_cost, axis=1) / (sig ** 2)
        log_weights -= np.max(log_weights)
        weights = np.exp(log_weights)
        weights /= np.sum(weights)

        # Rank candidate poses by robust Huber cost so missing/extra pieces don't skew selection
        step_best_idx = int(np.argmin(mean_huber))
        if mean_huber[step_best_idx] < best_huber_score:
            best_huber_score = float(mean_huber[step_best_idx])
            best_pose = particles[step_best_idx].copy()

        indices = systematic_resample(weights, rng)
        particles = particles[indices]

        if step < int(0.4 * num_iterations):
            n_inject = max(1, int(0.04 * num_particles))
            inject_idx = rng.choice(num_particles, size=n_inject, replace=False)
            inj_th = rng.uniform(-np.pi, np.pi, size=n_inject)
            inj_rcx = np.cos(inj_th) * cad_cx - np.sin(inj_th) * cad_cy
            inj_rcy = np.sin(inj_th) * cad_cx + np.cos(inj_th) * cad_cy
            particles[inject_idx, 0] = meas_cx - inj_rcx + rng.normal(0.0, jitter_r, size=n_inject)
            particles[inject_idx, 1] = meas_cy - inj_rcy + rng.normal(0.0, jitter_r, size=n_inject)
            particles[inject_idx, 2] = inj_th

        progress = step / max(num_iterations - 1, 1)
        decay = (1.0 - progress) ** 1.8 + 0.01
        pos_noise_x = max(cad_radius * 0.25, bed_span_x * 0.03) * decay
        pos_noise_y = max(cad_radius * 0.25, bed_span_y * 0.03) * decay
        rot_noise = np.deg2rad(15.0) * decay

        particles[:, 0] += rng.normal(0.0, pos_noise_x, size=num_particles)
        particles[:, 1] += rng.normal(0.0, pos_noise_y, size=num_particles)
        particles[:, 2] += rng.normal(0.0, rot_noise, size=num_particles)
        particles[:, 2] = (particles[:, 2] + np.pi) % (2.0 * np.pi) - np.pi

    part_x, part_y, part_th = best_pose
    return {
        "part_x_mm": float(part_x),
        "part_y_mm": float(part_y),
        "theta_rad": float(part_th),
        "theta_deg": float(np.rad2deg(part_th)),
    }


def compare_pose_heights(
    x_arr: np.ndarray,
    y_arr: np.ndarray,
    cad_grid: np.ndarray,
    x_meas: np.ndarray,
    y_meas: np.ndarray,
    z_meas: np.ndarray,
    pose: dict,
    tol_mm: float = HEIGHT_TOL_MM,
    part_z_thresh_mm: float = PART_ACTIVE_Z_MM,
) -> pd.DataFrame:
    """
    Compare measured heights against expected CAD heights at the estimated pose.
    dz_mm = z_meas_mm - z_cad_expected_mm
      - dz_mm > +tol_mm : higher than CAD (possible additional or shifted/misaligned piece)
      - dz_mm < -tol_mm : lower than CAD (possible missing or shifted/misaligned piece)
      - |dz_mm| <= tol_mm: matches CAD within tolerance
    """
    x_cad, y_cad = bed_to_cad_xy(
        x_meas,
        y_meas,
        pose["part_x_mm"],
        pose["part_y_mm"],
        pose["theta_rad"],
    )

    z_cad_expected = bilinear_sample_grid(
        x_arr,
        y_arr,
        cad_grid,
        x_cad,
        y_cad,
        out_of_bounds_val=0.0,
    )

    dz_mm = z_meas - z_cad_expected
    abs_dz_mm = np.abs(dz_mm)

    status = np.full(len(z_meas), "match", dtype=object)
    status[dz_mm > tol_mm] = "higher_than_cad"
    status[dz_mm < -tol_mm] = "lower_than_cad"

    # Optional finer hint for missing vs extra vs misalignment/shift
    likely_cause = np.full(len(z_meas), "ok", dtype=object)
    likely_cause[(dz_mm > tol_mm) & (z_cad_expected <= part_z_thresh_mm)] = "possible_additional_piece_or_shift"
    likely_cause[(dz_mm > tol_mm) & (z_cad_expected > part_z_thresh_mm)] = "higher_feature_or_misalignment"
    likely_cause[(dz_mm < -tol_mm) & (z_meas <= part_z_thresh_mm)] = "possible_missing_piece_or_shift"
    likely_cause[(dz_mm < -tol_mm) & (z_meas > part_z_thresh_mm)] = "lower_feature_or_misalignment"

    df_comp = pd.DataFrame({
        "x_bed_mm": x_meas,
        "y_bed_mm": y_meas,
        "x_cad_mm": x_cad,
        "y_cad_mm": y_cad,
        "z_meas_mm": z_meas,
        "z_cad_expected_mm": z_cad_expected,
        "dz_mm": dz_mm,
        "abs_dz_mm": abs_dz_mm,
        "status": status,
        "likely_cause": likely_cause,
    })

    total_pts = len(df_comp)
    anomalies = df_comp[df_comp["status"] != "match"]
    higher_pts = df_comp[df_comp["status"] == "higher_than_cad"]
    lower_pts = df_comp[df_comp["status"] == "lower_than_cad"]

    print("\n--- Height Comparison Summary (vs. CAD at Best Pose) ---")
    print(f"Tolerance: +/- {tol_mm:.3f} mm")
    print(f"Total points: {total_pts} | Matching: {total_pts - len(anomalies)} | Deviations: {len(anomalies)}")
    print(f"Higher than CAD (dz > +{tol_mm:.3f} mm): {len(higher_pts)} pts (max dz = {dz_mm.max():+.3f} mm)")
    print(f"Lower than CAD  (dz < -{tol_mm:.3f} mm): {len(lower_pts)} pts (min dz = {dz_mm.min():+.3f} mm)")
    print(f"Overall RMSE (mm): {np.sqrt(np.mean(dz_mm ** 2)):.3f} mm | MAE (mm): {np.mean(abs_dz_mm):.3f} mm")

    if len(anomalies) > 0:
        print("\nDeviation breakdown by likely cause:")
        print(anomalies["likely_cause"].value_counts().to_string())

    return df_comp


def main():
    now = datetime.datetime.now()
    print(now)
    part = import_step("./stepFileForScanning.step")
    bounds = part.bounding_box()

    x_min, x_max = float(bounds.min.X), float(bounds.max.X)
    y_min, y_max = float(bounds.min.Y), float(bounds.max.Y)

    print(f"CAD Bounds X (mm): [{x_min:.3f}, {x_max:.3f}]")
    print(f"CAD Bounds Y (mm): [{y_min:.3f}, {y_max:.3f}]")

    x_arr, y_arr, cad_grid = build_cad_height_grid(
        part, x_min, x_max, y_min, y_max, NUM_POINTS
    )

    # x_arr = np.loadtxt('x_arr.csv', delimiter=',')
    # y_arr = np.loadtxt('y_arr.csv', delimiter=',')
    # cad_grid = np.loadtxt('cad_grid.csv', delimiter=',')
    print("cad heights made")
    now = datetime.datetime.now()
    print(now)

    x_meas, y_meas, z_meas = load_measurements_csv("./snake_hgc1200_log.csv")

    print("measurements loaded")
    now = datetime.datetime.now()
    print(now)

    coarse_pose = run_bed_particle_filter(
        x_arr=x_arr,
        y_arr=y_arr,
        cad_grid=cad_grid,
        x_meas=x_meas,
        y_meas=y_meas,
        z_meas=z_meas,
        bed_bounds=(BED_X_MIN_MM, BED_X_MAX_MM, BED_Y_MIN_MM, BED_Y_MAX_MM),
        num_particles=15000,
        num_iterations=75,
        sigma_z_mm=0.25,
        huber_delta_mm=2.0,
        part_z_threshold_mm=PART_ACTIVE_Z_MM,
        particle_batch_size=PARTICLE_BATCH_SIZE,
        max_measurements=MAX_PF_MEASUREMENTS,
    )

    print("Estimated part pose on 600x600 mm bed:", coarse_pose)
    now = datetime.datetime.now()
    print(now)

    # refined_pose = refine_pose_exact_cad(
    #     part=part,
    #     initial_pose=coarse_pose,
    #     x_meas=x_meas,
    #     y_meas=y_meas,
    #     z_meas=z_meas,
    #     num_candidates=20,
    #     xy_radius_mm=2.0,
    #     deg_radius=1.0,
    # )
    # print("Refined pose (exact CAD at CSV XY):", refined_pose)
    # now = datetime.datetime.now()
    # print(now)

    df_comp = compare_pose_heights(
        x_arr=x_arr,
        y_arr=y_arr,
        cad_grid=cad_grid,
        x_meas=x_meas,
        y_meas=y_meas,
        z_meas=z_meas,
        pose=coarse_pose,
        tol_mm=HEIGHT_TOL_MM,
        part_z_thresh_mm=PART_ACTIVE_Z_MM,
    )

    df_comp.to_csv("height_comparison.csv", index=False)
    print("\nSaved detailed per-point comparison to height_comparison.csv")
    now = datetime.datetime.now()
    print(now)


if __name__ == "__main__":
    main()