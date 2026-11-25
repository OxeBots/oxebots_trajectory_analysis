"""Comment-preserving match_config.yaml reader/updater and headless validation plotting."""

from __future__ import annotations

import math
import os
import re
from typing import Mapping, Sequence

from oxebots_trajectory_analysis.autotune_metrics import Sample

CALIBRATED_KEYS: tuple[str, ...] = (
    'min_linear_speed',
    'min_angular_speed',
    'p_gain_linear',
    'd_gain_linear',
    'p_gain_angular',
    'd_gain_angular',
    'lookahead_distance',
    'latency_comp_s',
)

DEFAULT_MOTION_PARAMS: dict[str, float] = {
    'min_linear_speed': 0.0,
    'min_angular_speed': 0.0,
    'p_gain_linear': 2.0,
    'd_gain_linear': 0.0,
    'p_gain_angular': 2.2,
    'd_gain_angular': 0.25,
    'lookahead_distance': 140.0,
    'latency_comp_s': 0.045,
}

_SECTION_RE = re.compile(r'^([^\s#][^:]*):\s*(?:#.*)?$')
_KEY_VAL_RE = re.compile(r'^(\s+)([A-Za-z0-9_]+)\s*:\s*([^#\n]*?)(?:\s*(#.*))?$')


def resolve_match_config_source_path(hint_file: str | None = None) -> str | None:
    """Locate the editable src/oxebots_bringup/config/match_config.yaml path."""
    candidates: list[str] = []
    if hint_file:
        candidates.append(hint_file)

    curr = os.path.abspath(__file__)
    for marker in (
        '/build/oxebots_trajectory_analysis',
        '/install/oxebots_trajectory_analysis',
        '/src/oxebots_trajectory_analysis',
    ):
        if marker in curr:
            ws_root = curr.split(marker)[0]
            candidates.append(
                os.path.join(ws_root, 'src', 'oxebots_bringup', 'config', 'match_config.yaml')
            )

    candidates.append('/software_ws/src/oxebots_bringup/config/match_config.yaml')
    candidates.append(
        os.path.join(os.getcwd(), 'src', 'oxebots_bringup', 'config', 'match_config.yaml')
    )

    for path in candidates:
        if path and os.path.isfile(path):
            return os.path.abspath(path)
    return None


def _find_global_params_bounds(lines: list[str]) -> tuple[int, int, str]:
    """Return (start_idx, end_idx, param_indent) for the /** -> ros__parameters block."""
    in_global = False
    params_start = -1
    param_indent = '    '
    for idx, line in enumerate(lines):
        stripped = line.strip()
        if not in_global:
            if stripped.startswith('/**:'):
                in_global = True
            continue
        if params_start < 0:
            if stripped.startswith('ros__parameters:'):
                params_start = idx + 1
            elif stripped and not stripped.startswith('#') and _SECTION_RE.match(line):
                break
            continue
        # Inside /** -> ros__parameters: stop at next top-level YAML key (indent 0).
        if stripped and not stripped.startswith('#') and not line[0].isspace():
            return params_start, idx, param_indent
        m = _KEY_VAL_RE.match(line)
        if m:
            param_indent = m.group(1)
    if params_start >= 0:
        return params_start, len(lines), param_indent
    return -1, -1, param_indent


def read_motion_params_from_match_config(path: str) -> dict[str, float]:
    """Read current calibrated motion parameters from the /** section of match_config.yaml."""
    params = dict(DEFAULT_MOTION_PARAMS)
    if not path or not os.path.isfile(path):
        return params

    with open(path, 'r', encoding='utf-8') as f:
        lines = f.read().splitlines()

    start_idx, end_idx, _ = _find_global_params_bounds(lines)
    if start_idx < 0:
        return params

    for line in lines[start_idx:end_idx]:
        m = _KEY_VAL_RE.match(line)
        if not m:
            continue
        key = m.group(2)
        if key in CALIBRATED_KEYS:
            try:
                params[key] = float(m.group(3).strip())
            except ValueError:
                pass
    return params


def _format_param_value(key: str, val: float) -> str:
    if key == 'lookahead_distance':
        return f'{val:.1f}'
    if key in ('min_linear_speed', 'min_angular_speed', 'latency_comp_s'):
        return f'{val:.3f}'
    return f'{val:.2f}'


def update_motion_params_in_match_config(
    path: str,
    updates: Mapping[str, float],
) -> bool:
    """Update or insert calibrated motion keys inside /** -> ros__parameters without losing comments."""
    if not path or not os.path.isfile(path):
        return False

    with open(path, 'r', encoding='utf-8') as f:
        raw = f.read()
    had_trailing_nl = raw.endswith('\n')
    lines = raw.splitlines()

    start_idx, end_idx, param_indent = _find_global_params_bounds(lines)
    if start_idx < 0:
        return False

    filtered = {k: float(v) for k, v in updates.items() if k in CALIBRATED_KEYS and math.isfinite(float(v))}
    if not filtered:
        return False

    remaining = dict(filtered)
    last_param_line = start_idx - 1
    for idx in range(start_idx, end_idx):
        m = _KEY_VAL_RE.match(lines[idx])
        if not m:
            continue
        last_param_line = idx
        key = m.group(2)
        if key in remaining:
            indent = m.group(1)
            comment = f'  {m.group(4)}' if m.group(4) else ''
            lines[idx] = f'{indent}{key}: {_format_param_value(key, remaining.pop(key))}{comment}'

    if remaining:
        insert_pos = last_param_line + 1
        new_lines = [
            f'{param_indent}{key}: {_format_param_value(key, remaining[key])}'
            for key in CALIBRATED_KEYS
            if key in remaining
        ]
        lines[insert_pos:insert_pos] = new_lines

    out = '\n'.join(lines) + ('\n' if had_trailing_nl else '')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(out)
    return True


def save_validation_plot(
    image_path: str,
    title: str,
    ref_points_m: Sequence[tuple[float, float]],
    samples: Sequence[Sample],
    summary_lines: Sequence[str],
) -> bool:
    """Render a headless high-DPI trajectory validation plot (Agg backend, no GUI required)."""
    if not samples or not ref_points_m:
        return False
    try:
        import matplotlib

        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except Exception:
        return False

    os.makedirs(os.path.dirname(image_path), exist_ok=True)
    ref_x = [p[0] * 1000.0 for p in ref_points_m]
    ref_y = [p[1] * 1000.0 for p in ref_points_m]
    rob_x = [s.x_m * 1000.0 for s in samples]
    rob_y = [s.y_m * 1000.0 for s in samples]

    fig, ax = plt.subplots(figsize=(7.5, 7.5), dpi=180)
    fig.patch.set_facecolor('#111927')
    ax.set_facecolor('#111927')
    ax.plot(ref_x, ref_y, '--o', color='#00d4ff', markersize=2.5, linewidth=1.6, label='Rota Desejada')
    ax.plot(rob_x, rob_y, '-o', color='#ffcc00', markersize=2.2, linewidth=1.6, label='Trajetória Real')
    ax.scatter([rob_x[0]], [rob_y[0]], color='#22c55e', s=65, zorder=5, label='Início')
    ax.scatter([rob_x[-1]], [rob_y[-1]], color='#ef4444', marker='*', s=130, zorder=6, label='Fim')

    all_x = ref_x + rob_x
    all_y = ref_y + rob_y
    margin = 220.0
    ax.set_xlim(min(all_x) - margin, max(all_x) + margin)
    ax.set_ylim(min(all_y) - margin, max(all_y) + margin)
    ax.set_aspect('equal', adjustable='box')
    ax.grid(True, linestyle='--', alpha=0.25, color='#94a3b8')
    ax.set_title(title, color='white', fontsize=12, pad=10)
    ax.set_xlabel('X [mm]', color='white')
    ax.set_ylabel('Y [mm]', color='white')
    ax.tick_params(colors='#cbd5e1')
    for spine in ax.spines.values():
        spine.set_color('#475569')

    if summary_lines:
        ax.text(
            0.02,
            0.98,
            '\n'.join(summary_lines),
            transform=ax.transAxes,
            va='top',
            ha='left',
            fontsize=8.5,
            color='white',
            bbox={'boxstyle': 'round,pad=0.4', 'facecolor': '#1e293b', 'edgecolor': '#475569', 'alpha': 0.9},
        )
    ax.legend(loc='lower right', facecolor='#1e293b', edgecolor='#475569', labelcolor='white', fontsize=8.5)
    fig.tight_layout()
    fig.savefig(image_path, dpi=180)
    plt.close(fig)
    return True
