"""Pure metrics and half-field safety geometry for automated motion limit tuning."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence


def normalize_angle(angle: float) -> float:
    """Wrap an angle in radians to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


@dataclass(frozen=True)
class SafeHalfBox:
    """Axis-aligned safe operating box in meters inside one half of the field."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    center_x: float
    center_y: float
    line_span_m: float
    circle_radius_m: float

    def contains(self, x_m: float, y_m: float) -> bool:
        """Return True if (x_m, y_m) is inside the safe box."""
        return self.x_min <= x_m <= self.x_max and self.y_min <= y_m <= self.y_max


def is_full_field_mode(half_side: str) -> bool:
    """Return True when the configured workspace covers the full field."""
    return half_side.strip().lower() in ('full', 'all', 'both', 'whole')


def compute_safe_half_box(
    half_side: str = 'full',
    field_length_m: float = 4.5,
    field_width_m: float = 3.0,
    penalty_depth_m: float = 0.8,
    edge_margin_m: float = 0.30,
    area_margin_m: float = 0.15,
    center_margin_m: float = 0.25,
    center_x_override: float | None = None,
    center_y_override: float | None = None,
    max_abs_x: float | None = None,
    max_abs_y: float | None = None,
) -> SafeHalfBox:
    """Compute a safe workspace inside the full field or one half-field, clear of borders and penalty areas.

    Args:
        half_side: 'full' (entire field, default), 'positive' (+X), or 'negative' (-X).
        field_length_m: Total field length in meters (default SSL-EL: 4.5 m).
        field_width_m: Total field width in meters (default SSL-EL: 3.0 m).
        penalty_depth_m: Penalty area depth in meters (conservative default 0.8 m).
        edge_margin_m: Safety margin from touchlines/goal lines (m).
        area_margin_m: Extra clearance outside the penalty area line (m).
        center_margin_m: Safety margin from the halfway line x=0 when using half-field mode (m).
        center_x_override: Optional explicit center X in meters.
        center_y_override: Optional explicit center Y in meters.
        max_abs_x: Optional camera/field outer X clamp in meters.
        max_abs_y: Optional camera/field outer Y clamp in meters.
    """
    half_len = max(1.0, field_length_m / 2.0)
    half_wid = max(0.8, field_width_m / 2.0)

    # Outer X boundary stays outside both the goal line margin and the penalty area.
    outer_x = min(half_len - edge_margin_m, half_len - penalty_depth_m - area_margin_m)
    inner_x = center_margin_m
    full_field = is_full_field_mode(half_side)
    min_outer_x = 0.45 if full_field else (inner_x + 0.35)
    if max_abs_x is not None and max_abs_x > min_outer_x:
        outer_x = min(outer_x, float(max_abs_x))
    if not full_field and outer_x <= inner_x + 0.3:
        outer_x = max(inner_x + 0.4, half_len - edge_margin_m)
    elif full_field and outer_x < 0.45:
        outer_x = max(0.45, half_len - edge_margin_m)

    side = half_side.strip().lower()
    if full_field:
        x_min = -outer_x
        x_max = outer_x
    elif side in ('negative', 'neg', 'left', 'blue', '-x', '-'):
        x_min = -outer_x
        x_max = -inner_x
    else:
        x_min = inner_x
        x_max = outer_x

    y_lim = max(0.4, half_wid - edge_margin_m)
    if max_abs_y is not None and max_abs_y > 0.45:
        y_lim = min(y_lim, float(max_abs_y))
    y_min = -y_lim
    y_max = y_lim

    cx = 0.5 * (x_min + x_max) if center_x_override is None else float(center_x_override)
    cy = 0.0 if center_y_override is None else float(center_y_override)
    cx = min(max(cx, x_min + 0.2), x_max - 0.2)
    cy = min(max(cy, y_min + 0.2), y_max - 0.2)

    avail_x = min(cx - x_min, x_max - cx)
    avail_y = min(cy - y_min, y_max - cy)
    # Keep extra inner buffer for circle and straight-line endpoints.
    if full_field:
        circle_r = max(0.20, min(0.80, min(avail_x, avail_y) - 0.20))
        line_span = max(0.40, min(1.60, 2.0 * (avail_y - 0.20)))
    else:
        circle_r = max(0.20, min(0.42, min(avail_x, avail_y) - 0.08))
        line_span = max(0.40, min(1.00, 2.0 * (avail_y - 0.15)))

    return SafeHalfBox(
        x_min=x_min,
        x_max=x_max,
        y_min=y_min,
        y_max=y_max,
        center_x=cx,
        center_y=cy,
        line_span_m=line_span,
        circle_radius_m=circle_r,
    )


def compute_linear_endpoints(
    box: SafeHalfBox,
    start_x_m: float,
    start_y_m: float,
) -> tuple[tuple[float, float], tuple[float, float]]:
    """Compute a pair of safe straight-line shuttle endpoints anchored near the robot's pose.

    Starts from (or clamped near) the robot's current pose inside `box` and picks the Y
    direction with more available room, avoiding an unnecessary centering maneuver before
    Stage A trials.
    """
    x_pad = min(0.12, max(0.0, 0.25 * (box.x_max - box.x_min)))
    y_pad = min(0.08, max(0.0, 0.15 * (box.y_max - box.y_min)))

    x_lo = box.x_min + x_pad
    x_hi = box.x_max - x_pad
    x_line = min(max(start_x_m, x_lo), x_hi) if x_lo <= x_hi else box.center_x

    y_lo = box.y_min + y_pad
    y_hi = box.y_max - y_pad
    y0 = min(max(start_y_m, y_lo), y_hi) if y_lo <= y_hi else box.center_y

    avail_pos = y_hi - y0
    avail_neg = y0 - y_lo
    span = min(box.line_span_m, max(avail_pos, avail_neg))
    if span < 0.35 and (y_hi - y_lo) >= 0.40:
        half_span = 0.5 * min(box.line_span_m, y_hi - y_lo)
        return (x_line, box.center_y - half_span), (x_line, box.center_y + half_span)

    if avail_pos >= avail_neg:
        y1 = min(y_hi, y0 + span)
    else:
        y1 = max(y_lo, y0 - span)
    return (x_line, y0), (x_line, y1)


@dataclass(frozen=True)
class Sample:
    """Single synchronized vision + command sample recorded during a trial."""

    t: float
    x_m: float
    y_m: float
    yaw: float
    cmd_vx: float
    cmd_vy: float
    cmd_w: float
    target_x_m: float
    target_y_m: float
    target_yaw: float


@dataclass(frozen=True)
class TrialMetrics:
    """Quantitative quality metrics for a single auto-tune trial."""

    samples: int
    duration_s: float
    rmse_pos_mm: float
    mae_pos_mm: float
    max_pos_err_mm: float
    final_pos_err_mm: float
    rmse_yaw_deg: float
    final_yaw_err_deg: float
    stall_ratio_lin: float
    stall_ratio_ang: float
    jerk_lin_rms: float
    jerk_ang_rms: float
    hunting_lin_flips: int
    hunting_ang_flips: int
    settling_time_s: float | None
    aborted: bool
    abort_reason: str
    score: float


def compute_trial_metrics(
    samples: Sequence[Sample],
    mode: str,
    aborted: bool = False,
    abort_reason: str = '',
    pos_settle_mm: float = 55.0,
    yaw_settle_deg: float = 9.0,
    settle_hold_s: float = 0.25,
) -> TrialMetrics:
    """Compute tracking, stall, smoothness, hunting and settling metrics for a trial.

    Args:
        samples: Time-ordered sequence of synchronized samples.
        mode: One of 'linear', 'angular', or 'compound'.
        aborted: Whether safety guard aborted this trial early.
        abort_reason: Text description if aborted.
        pos_settle_mm: Position tolerance to consider settled (mm).
        yaw_settle_deg: Orientation tolerance to consider settled (deg).
        settle_hold_s: Continuous hold duration required to confirm settling (s).
    """
    n = len(samples)
    if n < 3:
        return TrialMetrics(
            samples=n,
            duration_s=0.0,
            rmse_pos_mm=9999.0,
            mae_pos_mm=9999.0,
            max_pos_err_mm=9999.0,
            final_pos_err_mm=9999.0,
            rmse_yaw_deg=180.0,
            final_yaw_err_deg=180.0,
            stall_ratio_lin=1.0,
            stall_ratio_ang=1.0,
            jerk_lin_rms=999.0,
            jerk_ang_rms=999.0,
            hunting_lin_flips=999,
            hunting_ang_flips=999,
            settling_time_s=None,
            aborted=True,
            abort_reason=abort_reason or 'insufficient_samples',
            score=1e6,
        )

    t0 = samples[0].t
    duration_s = max(0.0, samples[-1].t - t0)

    pos_errs_mm: list[float] = []
    yaw_errs_deg: list[float] = []
    for s in samples:
        pos_errs_mm.append(math.hypot(s.x_m - s.target_x_m, s.y_m - s.target_y_m) * 1000.0)
        yaw_errs_deg.append(abs(math.degrees(normalize_angle(s.target_yaw - s.yaw))))

    mae_pos_mm = sum(pos_errs_mm) / n
    rmse_pos_mm = math.sqrt(sum(e * e for e in pos_errs_mm) / n)
    max_pos_err_mm = max(pos_errs_mm)
    tail_k = min(3, n)
    final_pos_err_mm = sum(pos_errs_mm[-tail_k:]) / tail_k
    rmse_yaw_deg = math.sqrt(sum(e * e for e in yaw_errs_deg) / n)
    final_yaw_err_deg = sum(yaw_errs_deg[-tail_k:]) / tail_k

    # Estimate linear and angular speeds from vision samples (skip duplicate vision frames).
    vis_v_series: list[tuple[float, float]] = []
    vis_w_series: list[tuple[float, float]] = []
    lin_cmd_active = 0
    lin_stalled = 0
    ang_cmd_active = 0
    ang_stalled = 0

    prev_pos_sample = samples[0]
    prev_yaw_sample = samples[0]
    for s in samples[1:]:
        dt_pos = s.t - prev_pos_sample.t
        moved_m = math.hypot(s.x_m - prev_pos_sample.x_m, s.y_m - prev_pos_sample.y_m)
        if dt_pos >= 0.045:
            v_est = moved_m / dt_pos
            vis_v_series.append((s.t, v_est))
            cmd_v = math.hypot(s.cmd_vx, s.cmd_vy)
            if cmd_v > 0.05:
                lin_cmd_active += 1
                if v_est < 0.04:
                    lin_stalled += 1
            prev_pos_sample = s

        dt_yaw = s.t - prev_yaw_sample.t
        dyaw = normalize_angle(s.yaw - prev_yaw_sample.yaw)
        if dt_yaw >= 0.045:
            w_est = dyaw / dt_yaw
            vis_w_series.append((s.t, w_est))
            if abs(s.cmd_w) > 0.15:
                ang_cmd_active += 1
                if abs(w_est) < 0.12:
                    ang_stalled += 1
            prev_yaw_sample = s

    stall_ratio_lin = (lin_stalled / lin_cmd_active) if lin_cmd_active > 0 else 0.0
    stall_ratio_ang = (ang_stalled / ang_cmd_active) if ang_cmd_active > 0 else 0.0

    # Roughness / spike index: RMS of speed derivatives (captures chopper spikes / jerky motion).
    dv_rates: list[float] = []
    for (t_a, v_a), (t_b, v_b) in zip(vis_v_series, vis_v_series[1:]):
        dt = t_b - t_a
        if dt > 1e-3:
            dv_rates.append((v_b - v_a) / dt)
    jerk_lin_rms = math.sqrt(sum(r * r for r in dv_rates) / len(dv_rates)) if dv_rates else 0.0

    dw_rates: list[float] = []
    for (t_a, w_a), (t_b, w_b) in zip(vis_w_series, vis_w_series[1:]):
        dt = t_b - t_a
        if dt > 1e-3:
            dw_rates.append((w_b - w_a) / dt)
    jerk_ang_rms = math.sqrt(sum(r * r for r in dw_rates) / len(dw_rates)) if dw_rates else 0.0

    # Hunting / chattering near the target: count command sign reversals when close to target.
    hunting_lin_flips = 0
    hunting_ang_flips = 0
    prev_cmd_vx = 0.0
    prev_cmd_vy = 0.0
    prev_cmd_w = 0.0
    for s, pos_err, yaw_err in zip(samples, pos_errs_mm, yaw_errs_deg):
        if pos_err < 120.0:
            if math.hypot(s.cmd_vx, s.cmd_vy) > 0.05 and math.hypot(prev_cmd_vx, prev_cmd_vy) > 0.05:
                if (s.cmd_vx * prev_cmd_vx + s.cmd_vy * prev_cmd_vy) < 0.0:
                    hunting_lin_flips += 1
            if math.hypot(s.cmd_vx, s.cmd_vy) > 0.05:
                prev_cmd_vx, prev_cmd_vy = s.cmd_vx, s.cmd_vy
        if yaw_err < 25.0:
            if abs(s.cmd_w) > 0.15 and abs(prev_cmd_w) > 0.15:
                if s.cmd_w * prev_cmd_w < 0.0:
                    hunting_ang_flips += 1
            if abs(s.cmd_w) > 0.15:
                prev_cmd_w = s.cmd_w

    # Settling time (first timestamp where robot enters and stays within tolerance for settle_hold_s).
    settling_time_s: float | None = None
    in_band_since: float | None = None
    for s, pos_err, yaw_err in zip(samples, pos_errs_mm, yaw_errs_deg):
        if mode == 'linear':
            ok = pos_err <= pos_settle_mm
        elif mode == 'angular':
            ok = yaw_err <= yaw_settle_deg
        else:
            ok = pos_err <= pos_settle_mm and yaw_err <= yaw_settle_deg

        if ok:
            if in_band_since is None:
                in_band_since = s.t
            elif (s.t - in_band_since) >= settle_hold_s:
                settling_time_s = in_band_since - t0
                break
        else:
            in_band_since = None

    settle_penalty = (settling_time_s if settling_time_s is not None else duration_s + 2.0)

    if aborted:
        score = 1e5 + rmse_pos_mm
    elif mode == 'linear':
        score = (
            1.0 * rmse_pos_mm
            + 2.0 * final_pos_err_mm
            + 250.0 * stall_ratio_lin
            + 18.0 * jerk_lin_rms
            + 12.0 * hunting_lin_flips
            + 25.0 * settle_penalty
        )
    elif mode == 'angular':
        score = (
            4.0 * rmse_yaw_deg
            + 6.0 * final_yaw_err_deg
            + 250.0 * stall_ratio_ang
            + 6.0 * jerk_ang_rms
            + 15.0 * hunting_ang_flips
            + 25.0 * settle_penalty
        )
    else:  # compound
        score = (
            1.2 * rmse_pos_mm
            + 2.5 * rmse_yaw_deg
            + 220.0 * (stall_ratio_lin + stall_ratio_ang)
            + 15.0 * jerk_lin_rms
            + 4.0 * jerk_ang_rms
            + 10.0 * (hunting_lin_flips + hunting_ang_flips)
        )

    return TrialMetrics(
        samples=n,
        duration_s=duration_s,
        rmse_pos_mm=rmse_pos_mm,
        mae_pos_mm=mae_pos_mm,
        max_pos_err_mm=max_pos_err_mm,
        final_pos_err_mm=final_pos_err_mm,
        rmse_yaw_deg=rmse_yaw_deg,
        final_yaw_err_deg=final_yaw_err_deg,
        stall_ratio_lin=stall_ratio_lin,
        stall_ratio_ang=stall_ratio_ang,
        jerk_lin_rms=jerk_lin_rms,
        jerk_ang_rms=jerk_ang_rms,
        hunting_lin_flips=hunting_lin_flips,
        hunting_ang_flips=hunting_ang_flips,
        settling_time_s=settling_time_s,
        aborted=aborted,
        abort_reason=abort_reason,
        score=score,
    )


def _interp_series(times: Sequence[float], values: Sequence[float], t_query: float) -> float:
    """Piecewise-linear interpolation on a monotonically increasing time series."""
    if not times:
        return 0.0
    if t_query <= times[0]:
        return values[0]
    if t_query >= times[-1]:
        return values[-1]
    lo, hi = 0, len(times) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if times[mid] <= t_query:
            lo = mid
        else:
            hi = mid
    dt = times[hi] - times[lo]
    if dt <= 1e-9:
        return values[lo]
    alpha = (t_query - times[lo]) / dt
    return values[lo] + alpha * (values[hi] - values[lo])


def estimate_latency_s(
    sample_groups: Sequence[Sequence[Sample]],
    max_lag_s: float = 0.22,
    lag_step_s: float = 0.01,
    clamp_max_s: float = 0.14,
) -> tuple[float, float]:
    """Estimate end-to-end command-to-vision latency via normalized velocity cross-correlation.

    Correlates commanded velocity u(t - lag) against vision-differentiated velocity y(t)
    across one or more recorded trials (linear, angular, or compound).

    Returns:
        (estimated_latency_s, peak_correlation) where estimated_latency_s is safely clamped
        to [0.0, clamp_max_s] and peak_correlation is in [-1.0, 1.0].
    """
    segments: list[tuple[list[float], list[float], list[float], list[float], list[float], list[float], list[float]]] = []
    for grp in sample_groups:
        if len(grp) < 8:
            continue
        t_cmd: list[float] = []
        cvx: list[float] = []
        cvy: list[float] = []
        cw: list[float] = []
        t_vis: list[float] = []
        vvx: list[float] = []
        vvy: list[float] = []
        vw: list[float] = []

        for s in grp:
            t_cmd.append(s.t)
            cvx.append(s.cmd_vx)
            cvy.append(s.cmd_vy)
            cw.append(s.cmd_w)

        prev = grp[0]
        for s in grp[1:]:
            dt = s.t - prev.t
            if dt >= 0.02:
                t_mid = 0.5 * (s.t + prev.t)
                t_vis.append(t_mid)
                vvx.append((s.x_m - prev.x_m) / dt)
                vvy.append((s.y_m - prev.y_m) / dt)
                vw.append(normalize_angle(s.yaw - prev.yaw) / dt)
                prev = s

        if len(t_vis) >= 6 and (t_vis[-1] - t_vis[0]) > max_lag_s + 0.15:
            segments.append((t_cmd, cvx, cvy, cw, t_vis, vvx, vvy, vw))

    if not segments:
        return 0.045, 0.0

    num_lags = max(1, int(round(max_lag_s / lag_step_s)) + 1)
    best_lag = 0.045
    best_corr = -2.0

    for k in range(num_lags):
        lag = k * lag_step_s
        num = 0.0
        den_u = 0.0
        den_y = 0.0

        for t_cmd, cvx, cvy, cw, t_vis, vvx, vvy, vw in segments:
            t_start = max(t_vis[0], t_cmd[0] + lag)
            t_end = min(t_vis[-1], t_cmd[-1])
            if t_end <= t_start + 0.10:
                continue
            t = t_start
            while t <= t_end:
                ux = _interp_series(t_cmd, cvx, t - lag)
                uy = _interp_series(t_cmd, cvy, t - lag)
                uw = _interp_series(t_cmd, cw, t - lag) * 0.25  # scale rad/s to ~m/s magnitude
                yx = _interp_series(t_vis, vvx, t)
                yy = _interp_series(t_vis, vvy, t)
                yw = _interp_series(t_vis, vw, t) * 0.25
                num += ux * yx + uy * yy + uw * yw
                den_u += ux * ux + uy * uy + uw * uw
                den_y += yx * yx + yy * yy + yw * yw
                t += lag_step_s

        if den_u > 1e-6 and den_y > 1e-6:
            corr = num / math.sqrt(den_u * den_y)
            if corr > best_corr:
                best_corr = corr
                best_lag = lag

    if best_corr < 0.20:
        return 0.045, max(0.0, best_corr)
    return min(clamp_max_s, max(0.0, best_lag)), best_corr
