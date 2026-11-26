"""Unit tests for half-field safe box geometry and motion auto-tune metrics."""

import math
import os
import tempfile
import unittest

from oxebots_trajectory_analysis.autotune_metrics import (
    Sample,
    compute_linear_endpoints,
    compute_safe_half_box,
    compute_trial_metrics,
    estimate_latency_s,
)
from oxebots_trajectory_analysis.match_config_updater import (
    read_motion_params_from_match_config,
    update_motion_params_in_match_config,
)


class TestAutotuneMetrics(unittest.TestCase):
    """Verify safe half-field bounds and ranking of smooth vs stalled/hunting runs."""

    def test_positive_half_box_stays_clear_of_center_and_penalty_area(self) -> None:
        box = compute_safe_half_box(
            half_side='positive',
            field_length_m=4.5,
            field_width_m=3.0,
            penalty_depth_m=0.8,
        )
        # Positive half: X in [0.25, 1.30] -> well inside [0, 2.25] and outside penalty area (1.45)
        self.assertGreaterEqual(box.x_min, 0.20)
        self.assertLessEqual(box.x_max, 2.25 - 0.8 - 0.10)
        self.assertGreater(box.center_x, 0.0)
        # Circle fits completely inside the safe box.
        self.assertTrue(box.contains(box.center_x + box.circle_radius_m, box.center_y))
        self.assertTrue(box.contains(box.center_x - box.circle_radius_m, box.center_y))
        self.assertTrue(box.contains(box.center_x, box.center_y + box.line_span_m / 2.0))
        self.assertTrue(box.contains(box.center_x, box.center_y - box.line_span_m / 2.0))

    def test_negative_half_box_mirrors_positive_half(self) -> None:
        pos = compute_safe_half_box(half_side='positive')
        neg = compute_safe_half_box(half_side='negative')
        self.assertAlmostEqual(neg.center_x, -pos.center_x, places=6)
        self.assertLess(neg.x_max, 0.0)
        self.assertAlmostEqual(neg.circle_radius_m, pos.circle_radius_m, places=6)

    def test_full_field_box_is_centered_and_clears_both_penalty_areas(self) -> None:
        box = compute_safe_half_box(
            half_side='full',
            field_length_m=4.5,
            field_width_m=3.0,
            penalty_depth_m=0.8,
        )
        self.assertAlmostEqual(box.center_x, 0.0, places=6)
        self.assertAlmostEqual(box.center_y, 0.0, places=6)
        self.assertAlmostEqual(box.x_min, -1.30, places=3)
        self.assertAlmostEqual(box.x_max, 1.30, places=3)
        self.assertAlmostEqual(box.y_min, -1.20, places=3)
        self.assertAlmostEqual(box.y_max, 1.20, places=3)
        self.assertAlmostEqual(box.circle_radius_m, 0.80, places=3)
        self.assertAlmostEqual(box.line_span_m, 1.60, places=3)
        self.assertTrue(box.contains(box.center_x + box.circle_radius_m, box.center_y))
        self.assertTrue(box.contains(box.center_x - box.circle_radius_m, box.center_y))
        self.assertTrue(box.contains(box.center_x, box.center_y + box.circle_radius_m))
        self.assertTrue(box.contains(box.center_x, box.center_y - box.circle_radius_m))
        p0, p1 = compute_linear_endpoints(box, 0.0, -0.80)
        self.assertTrue(box.contains(*p0))
        self.assertTrue(box.contains(*p1))
        self.assertAlmostEqual(abs(p1[1] - p0[1]), 1.60, places=2)

    def test_smooth_linear_trial_beats_stalled_and_hunting_trials(self) -> None:
        # 1) Smooth motion reaching target (0.85, 0.45) in ~2 s and settling cleanly.
        smooth = []
        for k in range(100):
            t = k * 0.03
            frac = min(1.0, t / 1.8)
            y = -0.45 + 0.90 * frac
            vy = 0.50 if frac < 1.0 else 0.0
            smooth.append(Sample(t, 0.85, y, 0.0, 0.0, vy, 0.0, 0.85, 0.45, 0.0))

        # 2) Stalled motion: command active, robot barely moves (chopper stuck).
        stalled = [
            Sample(k * 0.03, 0.85, -0.45 + 0.0003 * k, 0.0, 0.0, 0.25, 0.0, 0.85, 0.45, 0.0)
            for k in range(100)
        ]

        # 3) Hunting motion: reaches target then oscillates back and forth around it.
        hunting = []
        for k in range(100):
            t = k * 0.03
            if t < 1.2:
                y = -0.45 + 0.90 * (t / 1.2)
                vy = 0.75
            else:
                sign = 1.0 if (k % 2 == 0) else -1.0
                y = 0.45 + 0.07 * sign
                vy = 0.45 * sign
            hunting.append(Sample(t, 0.85, y, 0.0, 0.0, vy, 0.0, 0.85, 0.45, 0.0))

        m_smooth = compute_trial_metrics(smooth, mode='linear')
        m_stalled = compute_trial_metrics(stalled, mode='linear')
        m_hunting = compute_trial_metrics(hunting, mode='linear')

        self.assertIsNotNone(m_smooth.settling_time_s)
        self.assertGreater(m_stalled.stall_ratio_lin, 0.8)
        self.assertGreater(m_hunting.hunting_lin_flips, 10)
        self.assertLess(m_smooth.score, m_stalled.score)
        self.assertLess(m_smooth.score, m_hunting.score)

    def test_smooth_angular_trial_beats_stalled_turn(self) -> None:
        target_yaw = math.radians(90.0)
        smooth = []
        for k in range(80):
            t = k * 0.03
            frac = min(1.0, t / 0.9)
            yaw = target_yaw * frac
            w = 1.8 if frac < 1.0 else 0.0
            smooth.append(Sample(t, 0.85, 0.0, yaw, 0.0, 0.0, w, 0.85, 0.0, target_yaw))

        stalled = [
            Sample(k * 0.03, 0.85, 0.0, 0.01, 0.0, 0.0, 0.6, 0.85, 0.0, target_yaw)
            for k in range(80)
        ]

        m_smooth = compute_trial_metrics(smooth, mode='angular')
        m_stalled = compute_trial_metrics(stalled, mode='angular')
        self.assertIsNotNone(m_smooth.settling_time_s)
        self.assertGreater(m_stalled.stall_ratio_ang, 0.8)
        self.assertLess(m_smooth.score, m_stalled.score)

    def test_aborted_trial_is_heavily_penalized(self) -> None:
        samples = [
            Sample(k * 0.03, 0.85, 0.0, 0.0, 0.0, 0.3, 0.0, 0.85, 0.45, 0.0)
            for k in range(10)
        ]
        m = compute_trial_metrics(samples, mode='linear', aborted=True, abort_reason='out_of_safe_box')
        self.assertTrue(m.aborted)
        self.assertGreaterEqual(m.score, 1e5)

    def test_linear_endpoints_start_from_current_pose_inside_safe_box(self) -> None:
        box = compute_safe_half_box(half_side='negative')
        p0, p1 = compute_linear_endpoints(box, -0.60, -0.50)
        self.assertAlmostEqual(p0[0], -0.60, places=3)
        self.assertAlmostEqual(p0[1], -0.50, places=3)
        self.assertTrue(box.contains(*p0))
        self.assertTrue(box.contains(*p1))
        self.assertGreater(p1[1], p0[1])  # more room in +Y
        self.assertAlmostEqual(abs(p1[1] - p0[1]), box.line_span_m, places=2)

        # Near top edge -> goes in -Y
        p0_top, p1_top = compute_linear_endpoints(box, -0.50, 0.80)
        self.assertTrue(box.contains(*p0_top))
        self.assertTrue(box.contains(*p1_top))
        self.assertLess(p1_top[1], p0_top[1])

    def test_max_abs_x_clamps_div_b_geometry_to_half_field_camera(self) -> None:
        box = compute_safe_half_box(
            half_side='negative',
            field_length_m=9.0,
            field_width_m=6.0,
            penalty_depth_m=1.0,
            max_abs_x=1.45,
            max_abs_y=1.15,
        )
        self.assertGreaterEqual(box.x_min, -1.45)
        self.assertLessEqual(box.x_max, -0.25)
        self.assertAlmostEqual(box.center_x, -0.85, places=3)
        self.assertLessEqual(box.y_max, 1.15)

    def test_match_config_updater_preserves_comments_and_other_sections(self) -> None:
        sample_yaml = (
            '/**:\n'
            '  ros__parameters:\n'
            '    is_yellow_team: false\n'
            '    # Comentario importante\n'
            '    min_linear_speed: 1.2\n'
            '    min_angular_speed: 6.28\n'
            '\n'
            'nrf24_hardware_bridge:\n'
            '  ros__parameters:\n'
            '    radio_rate: 3\n'
        )
        with tempfile.TemporaryDirectory() as tmp:
            cfg = os.path.join(tmp, 'match_config.yaml')
            with open(cfg, 'w', encoding='utf-8') as f:
                f.write(sample_yaml)

            before = read_motion_params_from_match_config(cfg)
            self.assertAlmostEqual(before['min_linear_speed'], 1.2)
            self.assertAlmostEqual(before['min_angular_speed'], 6.28)
            self.assertAlmostEqual(before['p_gain_linear'], 2.0)

            ok = update_motion_params_in_match_config(
                cfg,
                {
                    'min_linear_speed': 0.35,
                    'min_angular_speed': 1.40,
                    'p_gain_linear': 2.50,
                    'p_gain_angular': 2.20,
                    'd_gain_angular': 0.45,
                    'lookahead_distance': 140.0,
                },
            )
            self.assertTrue(ok)
            after = read_motion_params_from_match_config(cfg)
            self.assertAlmostEqual(after['min_linear_speed'], 0.35)
            self.assertAlmostEqual(after['min_angular_speed'], 1.40)
            self.assertAlmostEqual(after['p_gain_linear'], 2.50)
            self.assertAlmostEqual(after['p_gain_angular'], 2.20)
            self.assertAlmostEqual(after['d_gain_angular'], 0.45)
            self.assertAlmostEqual(after['lookahead_distance'], 140.0)

            with open(cfg, 'r', encoding='utf-8') as f:
                text = f.read()
            self.assertIn('# Comentario importante', text)
            self.assertIn('radio_rate: 3', text)

    def test_estimate_latency_recovers_known_delay(self) -> None:
        true_lag = 0.060  # 60 ms end-to-end delay
        dt = 1.0 / 30.0
        samples: list[Sample] = []
        omega = 2.5
        for k in range(90):
            t = k * dt
            # Smoothly varying commanded velocity u(t)
            cmd_vy = 0.8 * math.sin(omega * t)
            # Exact continuous position integral of v(t) = 0.8 * sin(omega * (t - true_lag))
            if t <= true_lag:
                y_pos = 0.0
            else:
                y_pos = (0.8 / omega) * (1.0 - math.cos(omega * (t - true_lag)))
            samples.append(Sample(t, -0.85, y_pos, 0.0, 0.0, cmd_vy, 0.0, -0.85, 0.5, 0.0))

        est_lag, corr = estimate_latency_s([samples])
        self.assertGreater(corr, 0.90)
        self.assertAlmostEqual(est_lag, true_lag, delta=0.012)


if __name__ == '__main__':
    unittest.main()
