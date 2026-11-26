#!/usr/bin/env python3
"""Automated half-field motion-limit auto-tuner for OxeBots SSL robots.

Runs structured trials directly on the physical robot (or simulator) using
SSL-Vision (/game_data), /robot_commands and dynamic ROS 2 parameter updates
on movement_calculation_node — no USB tether or Game Controller required.
"""

from __future__ import annotations

import csv
from dataclasses import asdict
import datetime
import json
import math
import os
import threading
import time
from typing import Any

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from oxebots_interfaces.msg import (
    GameData,
    RobotCmd,
    RobotCmdData,
    RobotGoal,
    RobotMotionOverride,
    RobotTelemetry,
    SSLGeometryData,
)
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from std_msgs.msg import UInt8

from oxebots_trajectory_analysis.autotune_metrics import (
    SafeHalfBox,
    Sample,
    TrialMetrics,
    compute_linear_endpoints,
    compute_safe_half_box,
    compute_trial_metrics,
    estimate_latency_s,
    is_full_field_mode,
    normalize_angle,
)
from oxebots_trajectory_analysis.match_config_updater import (
    read_motion_params_from_match_config,
    resolve_match_config_source_path,
    save_validation_plot,
    update_motion_params_in_match_config,
)


def _parse_float_list(raw: str) -> list[float]:
    values: list[float] = []
    for token in raw.replace(';', ',').split(','):
        token = token.strip()
        if not token:
            continue
        values.append(float(token))
    return values


def _default_results_dir() -> str:
    curr = os.path.abspath(__file__)
    for sub in ['/build/oxebots_trajectory_analysis', '/install/oxebots_trajectory_analysis']:
        if sub in curr:
            ws_root = curr.split(sub)[0]
            candidate = os.path.join(ws_root, 'src', 'oxebots_trajectory_analysis', 'resultados')
            if os.path.exists(os.path.dirname(candidate)):
                return candidate
    pkg_dir = os.path.dirname(os.path.dirname(curr))
    if os.path.basename(pkg_dir) == 'oxebots_trajectory_analysis':
        return os.path.join(pkg_dir, 'resultados')
    return os.path.join(os.getcwd(), 'autotune_resultados')


class MotionAutotuneNode(Node):
    """Orchestrates linear, angular and compound trials on a half-field."""

    def __init__(self) -> None:
        super().__init__('motion_autotune_node')

        self.declare_parameter('robot_id', 0)
        self.declare_parameter('radio_robot_id', -1)
        self.declare_parameter('follower_node_name', '')
        self.declare_parameter('half_side', 'full')
        self.declare_parameter('center_x', float('nan'))
        self.declare_parameter('center_y', float('nan'))
        self.declare_parameter('stage', 'calibrate')
        self.declare_parameter('linear_candidates', '0.0,0.18,0.25,0.32,0.38,0.45')
        self.declare_parameter('angular_candidates', '0.0,0.8,1.4,2.0,2.4,2.8')
        self.declare_parameter('fixed_min_linear', -1.0)
        self.declare_parameter('fixed_min_angular', -1.0)
        self.declare_parameter('linear_timeout_s', 6.0)
        self.declare_parameter('angular_timeout_s', 3.5)
        self.declare_parameter('compound_duration_s', 9.0)
        self.declare_parameter('min_battery_level', 0)
        self.declare_parameter('results_dir', '')
        self.declare_parameter('max_abs_x', 0.0)
        self.declare_parameter('max_abs_y', 0.0)
        self.declare_parameter('run_fw_calibrate', False)
        self.declare_parameter('fw_calib_min_wait_s', 25.0)
        self.declare_parameter('fw_calib_timeout_s', 240.0)
        self.declare_parameter('save_if_better', False)
        self.declare_parameter('force_save', False)
        self.declare_parameter('run_validation', False)
        self.declare_parameter('match_config_path', '')

        self.robot_id = int(self.get_parameter('robot_id').value)
        raw_radio_id = int(self.get_parameter('radio_robot_id').value)
        self.radio_robot_id = self.robot_id if raw_radio_id < 0 else raw_radio_id
        self._id_bridge_enabled = (self.radio_robot_id != self.robot_id)
        follower_name = str(self.get_parameter('follower_node_name').value).strip()
        self.follower_node_name = follower_name or f'/path_follower_node_{self.robot_id}'
        self.half_side = str(self.get_parameter('half_side').value).strip()
        cx_param = float(self.get_parameter('center_x').value)
        cy_param = float(self.get_parameter('center_y').value)
        self.center_x_override = cx_param if math.isfinite(cx_param) else None
        self.center_y_override = cy_param if math.isfinite(cy_param) else None
        max_x_param = float(self.get_parameter('max_abs_x').value)
        max_y_param = float(self.get_parameter('max_abs_y').value)
        self.max_abs_x = max_x_param if max_x_param > 0.0 else None
        self.max_abs_y = max_y_param if max_y_param > 0.0 else None
        self.stage = str(self.get_parameter('stage').value).strip().lower()
        self.linear_candidates = _parse_float_list(str(self.get_parameter('linear_candidates').value))
        self.angular_candidates = _parse_float_list(str(self.get_parameter('angular_candidates').value))
        self.fixed_min_linear = float(self.get_parameter('fixed_min_linear').value)
        self.fixed_min_angular = float(self.get_parameter('fixed_min_angular').value)
        self.linear_timeout_s = float(self.get_parameter('linear_timeout_s').value)
        self.angular_timeout_s = float(self.get_parameter('angular_timeout_s').value)
        self.compound_duration_s = float(self.get_parameter('compound_duration_s').value)
        self.min_battery_level = int(self.get_parameter('min_battery_level').value)
        res_dir = str(self.get_parameter('results_dir').value).strip()
        self.results_dir = res_dir if res_dir else _default_results_dir()
        self.images_dir = os.path.join(os.path.dirname(self.results_dir), 'imagens')
        self.run_fw_calibrate = bool(self.get_parameter('run_fw_calibrate').value)
        self.fw_calib_min_wait_s = float(self.get_parameter('fw_calib_min_wait_s').value)
        self.fw_calib_timeout_s = float(self.get_parameter('fw_calib_timeout_s').value)
        self.save_if_better = bool(self.get_parameter('save_if_better').value)
        self.force_save = bool(self.get_parameter('force_save').value)
        self.run_validation = bool(self.get_parameter('run_validation').value)
        cfg_hint = str(self.get_parameter('match_config_path').value).strip()
        self.match_config_path = resolve_match_config_source_path(cfg_hint or None)

        self._lock = threading.Lock()
        self._pose: tuple[float, float, float] | None = None  # (x_m, y_m, yaw_rad)
        self._pose_time: float = 0.0
        self._seen_in_enemies: bool = False
        self._last_allies_summary: list[tuple[int, float, float, float]] = []
        self._last_enemies_summary: list[tuple[int, float, float, float]] = []
        self._last_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._last_battery_pct: int | None = None
        self._last_error_flags: int = 0
        self._resolved_half_side: str = (
            'full'
            if is_full_field_mode(self.half_side)
            else ('positive' if self.half_side in ('', 'auto') else self.half_side)
        )
        self._field_dims: tuple[float, float, float] = (4.5, 3.0, 0.8)
        self._safe_box: SafeHalfBox = compute_safe_half_box(
            half_side=self._resolved_half_side,
            center_x_override=self.center_x_override,
            center_y_override=self.center_y_override,
            max_abs_x=self.max_abs_x,
            max_abs_y=self.max_abs_y,
        )

        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.goal_pub = self.create_publisher(RobotGoal, '/robot_goal', latched)
        self.path_pub = self.create_publisher(Path, f'/robot_{self.robot_id}/path', 10)
        self.override_pub = self.create_publisher(RobotMotionOverride, '/robot_motion_override', 10)
        self.fw_calib_pub = self.create_publisher(UInt8, '/nrf24/calibrate_robot', 10)

        self.radio_cmd_pub = None
        self.radio_gd_pub = None
        cmd_sub_topic = '/robot_commands'
        if self._id_bridge_enabled or self.stage == 'check':
            self.radio_cmd_pub = self.create_publisher(
                RobotCmd, '/robot_commands', qos_profile_sensor_data
            )
        if self._id_bridge_enabled:
            cmd_sub_topic = '/autotune/robot_commands_vision'
            self.radio_gd_pub = self.create_publisher(
                GameData, '/autotune/game_data_radio', qos_profile_sensor_data
            )

        self.create_subscription(GameData, '/game_data', self._on_game_data, 10)
        self.create_subscription(
            RobotCmd, cmd_sub_topic, self._on_robot_cmd, qos_profile_sensor_data
        )
        self.create_subscription(SSLGeometryData, '/field_geometry', self._on_geometry, latched)
        self.create_subscription(RobotTelemetry, '/robot_telemetry', self._on_telemetry, 10)

        self.param_client = self.create_client(
            SetParameters, f'{self.follower_node_name}/set_parameters'
        )

        self.get_logger().info(
            f'MotionAutotune pronto: vision_id={self.robot_id}, radio_id={self.radio_robot_id}, '
            f'follower={self.follower_node_name}, half_side={self.half_side}, stage={self.stage}'
        )

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _on_game_data(self, msg: GameData) -> None:
        now = time.monotonic()
        allies_summary = [
            (int(a.id), float(a.x) / 1000.0, float(a.y) / 1000.0, math.degrees(float(a.orientation)))
            for a in msg.robots.allies
        ]
        enemies_summary = [
            (int(e.id), float(e.x) / 1000.0, float(e.y) / 1000.0, math.degrees(float(e.orientation)))
            for e in msg.robots.enemies
        ]
        with self._lock:
            self._last_allies_summary = allies_summary
            self._last_enemies_summary = enemies_summary
        for ally in msg.robots.allies:
            if int(ally.id) == self.robot_id:
                with self._lock:
                    self._pose = (float(ally.x) / 1000.0, float(ally.y) / 1000.0, float(ally.orientation))
                    self._pose_time = now
                    self._seen_in_enemies = False
                if self._id_bridge_enabled and self.radio_gd_pub is not None:
                    # Repassa orientação da visão (robot_id) sob o ID do rádio (radio_robot_id).
                    forwarded = GameData()
                    forwarded.header = msg.header
                    forwarded.ball = msg.ball
                    ally_copy = type(ally)()
                    ally_copy.id = self.radio_robot_id
                    ally_copy.x = ally.x
                    ally_copy.y = ally.y
                    ally_copy.orientation = ally.orientation
                    forwarded.robots.allies.append(ally_copy)
                    self.radio_gd_pub.publish(forwarded)
                return
        for enemy in msg.robots.enemies:
            if int(enemy.id) == self.robot_id:
                with self._lock:
                    self._seen_in_enemies = True
                return

    def _on_robot_cmd(self, msg: RobotCmd) -> None:
        for cmd in msg.robots:
            if int(cmd.id) == self.robot_id:
                with self._lock:
                    self._last_cmd = (
                        float(cmd.x_velocity),
                        float(cmd.y_velocity),
                        float(cmd.angular_velocity),
                    )
                if self._id_bridge_enabled and self.radio_cmd_pub is not None:
                    out = RobotCmd()
                    cmd_copy = type(cmd)()
                    cmd_copy.id = self.radio_robot_id
                    cmd_copy.x_velocity = cmd.x_velocity
                    cmd_copy.y_velocity = cmd.y_velocity
                    cmd_copy.angular_velocity = cmd.angular_velocity
                    cmd_copy.kick_speed = cmd.kick_speed
                    out.robots.append(cmd_copy)
                    self.radio_cmd_pub.publish(out)
                return

    def _rebuild_safe_box_locked(self) -> None:
        length_m, width_m, p_depth_m = self._field_dims
        self._safe_box = compute_safe_half_box(
            half_side=self._resolved_half_side,
            field_length_m=length_m,
            field_width_m=width_m,
            penalty_depth_m=p_depth_m,
            center_x_override=self.center_x_override,
            center_y_override=self.center_y_override,
            max_abs_x=self.max_abs_x,
            max_abs_y=self.max_abs_y,
        )

    def _on_geometry(self, msg: SSLGeometryData) -> None:
        length_m = float(msg.field.field_length) / 1000.0
        width_m = float(msg.field.field_width) / 1000.0
        p_depth_m = float(msg.field.penalty_area_depth) / 1000.0
        if length_m > 1.0 and width_m > 1.0:
            with self._lock:
                self._field_dims = (length_m, width_m, p_depth_m if p_depth_m > 0.1 else 0.8)
                self._rebuild_safe_box_locked()

    def _on_telemetry(self, msg: RobotTelemetry) -> None:
        if int(msg.robot_id) == self.radio_robot_id:
            with self._lock:
                self._last_battery_pct = int(msg.battery_percentage)
                self._last_error_flags = int(msg.error_flags)

    # ------------------------------------------------------------------
    # Helpers de controle e parâmetros
    # ------------------------------------------------------------------
    def get_pose(self) -> tuple[tuple[float, float, float] | None, float]:
        with self._lock:
            age = (time.monotonic() - self._pose_time) if self._pose is not None else 999.0
            return self._pose, age

    def get_pose_with_stamp(self) -> tuple[tuple[float, float, float] | None, float, float]:
        with self._lock:
            age = (time.monotonic() - self._pose_time) if self._pose is not None else 999.0
            return self._pose, self._pose_time, age

    def get_safe_box(self) -> SafeHalfBox:
        with self._lock:
            return self._safe_box

    def get_cmd(self) -> tuple[float, float, float]:
        with self._lock:
            return self._last_cmd

    def get_battery(self) -> int | None:
        with self._lock:
            return self._last_battery_pct

    def send_halt(self) -> None:
        msg = RobotMotionOverride()
        msg.robot_id = self.robot_id
        msg.mode = RobotMotionOverride.MODE_HALT
        self.override_pub.publish(msg)

    def publish_goal_and_path(
        self,
        waypoints: list[tuple[float, float, float]],
        goal_xyw: tuple[float, float, float],
        disable_arrival_latch: bool = False,
        max_speed: float = 0.0,
    ) -> None:
        stamp = self.get_clock().now().to_msg()

        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = stamp
        for wx, wy, ww in waypoints:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.orientation.z = math.sin(ww * 0.5)
            ps.pose.orientation.w = math.cos(ww * 0.5)
            path.poses.append(ps)
        self.path_pub.publish(path)

        gx, gy, gw = goal_xyw
        goal = RobotGoal()
        goal.robot_id = self.robot_id
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = stamp
        goal.pose.pose.position.x = float(gx)
        goal.pose.pose.position.y = float(gy)
        goal.pose.pose.orientation.z = math.sin(gw * 0.5)
        goal.pose.pose.orientation.w = math.cos(gw * 0.5)
        goal.planner_type = RobotGoal.PLANNER_STRAIGHT_LINE
        goal.disable_arrival_latch = disable_arrival_latch
        goal.max_speed = float(max_speed)
        self.goal_pub.publish(goal)

    def set_follower_params(self, params: dict[str, float]) -> bool:
        if not self.param_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(
                f'Serviço {self.follower_node_name}/set_parameters indisponível!'
            )
            return False

        req = SetParameters.Request()
        for name, val in params.items():
            p = Parameter()
            p.name = name
            p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(val))
            req.parameters.append(p)

        future = self.param_client.call_async(req)
        deadline = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done() or future.result() is None:
            self.get_logger().error('Timeout ao configurar parâmetros do movement_calculation_node.')
            return False
        ok = all(r.successful for r in future.result().results)
        if not ok:
            reasons = [r.reason for r in future.result().results if not r.successful]
            self.get_logger().error(f'Falha ao aplicar parâmetros: {reasons}')
        return ok

    def set_follower_limits(self, min_linear: float, min_angular: float) -> bool:
        return self.set_follower_params(
            {
                'min_linear_speed': float(min_linear),
                'min_angular_speed': float(min_angular),
            }
        )

    def pause_halted(self, duration_s: float = 0.6) -> None:
        end_t = time.monotonic() + duration_s
        while time.monotonic() < end_t and rclpy.ok():
            self.send_halt()
            time.sleep(0.05)

    def wait_for_robot_and_follower(self) -> bool:
        self.get_logger().info('Aguardando /game_data da visão e serviço do movement_calculation_node...')
        warned_enemies = False
        while rclpy.ok():
            pose, age = self.get_pose()
            if pose is not None and age < 0.5:
                break
            with self._lock:
                in_enemies = self._seen_in_enemies
            if in_enemies and not warned_enemies:
                self.get_logger().warn(
                    f'Robô {self.robot_id} está aparecendo em enemies! '
                    'Verifique o parâmetro is_yellow_team (false para azul, true para amarelo).'
                )
                warned_enemies = True
            time.sleep(0.1)

        if not rclpy.ok():
            return False

        if self.stage != 'check':
            while rclpy.ok() and not self.param_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f'Aguardando serviço {self.follower_node_name}/set_parameters...')

        # Aguarda 1.0 s para geometria/rádio nRF24 concluírem inicialização AT antes do 1o comando.
        time.sleep(1.0)
        pose, age = self.get_pose()
        if pose is None or age > 0.5:
            self.get_logger().error('Visão perdida durante inicialização.')
            return False

        if is_full_field_mode(self.half_side):
            with self._lock:
                self._resolved_half_side = 'full'
                self._rebuild_safe_box_locked()
        elif self.half_side in ('', 'auto'):
            detected_side = 'negative' if pose[0] < 0.0 else 'positive'
            with self._lock:
                self._resolved_half_side = detected_side
                self._rebuild_safe_box_locked()
            self.get_logger().info(
                f'half_side=auto detectou robô em ({pose[0]:.2f}, {pose[1]:.2f}) m -> '
                f'usando meia quadra "{detected_side}"'
            )
        else:
            expect_neg = self._resolved_half_side.lower() in ('negative', 'neg', 'left', 'blue', '-x', '-')
            if (expect_neg and pose[0] > 0.15) or ((not expect_neg) and pose[0] < -0.15):
                self.send_halt()
                self.get_logger().error(
                    f'ABORTADO POR SEGURANÇA: robô está em x={pose[0]:.2f} m, y={pose[1]:.2f} m, '
                    f'mas half_side="{self._resolved_half_side}" aponta para a OUTRA meia quadra! '
                    f'Use half_side:={"negative" if pose[0] < 0.0 else "positive"} (ou half_side:=full/auto).'
                )
                return False

        box = self.get_safe_box()
        with self._lock:
            allies_snap = list(self._last_allies_summary)
            enemies_snap = list(self._last_enemies_summary)
        self.get_logger().info(
            f'Visão atual -> allies={[(i, round(x,2), round(y,2), round(w,0)) for i,x,y,w in allies_snap]} | '
            f'enemies={[(i, round(x,2), round(y,2), round(w,0)) for i,x,y,w in enemies_snap]}'
        )
        self.get_logger().info(
            f'Pose inicial do robô {self.robot_id}: x={pose[0]:.2f} m, y={pose[1]:.2f} m, '
            f'yaw={math.degrees(pose[2]):.1f} deg'
        )
        area_label = (
            'quadra toda'
            if is_full_field_mode(self._resolved_half_side)
            else f'meia quadra ({self._resolved_half_side})'
        )
        self.get_logger().info(
            f'Caixa segura na {area_label}: '
            f'X=[{box.x_min:.2f}, {box.x_max:.2f}] m, Y=[{box.y_min:.2f}, {box.y_max:.2f}] m, '
            f'centro=({box.center_x:.2f}, {box.center_y:.2f}) m, '
            f'reta={box.line_span_m:.2f} m, raio_circulo={box.circle_radius_m:.2f} m'
        )
        return rclpy.ok()

    # ------------------------------------------------------------------
    # Execução de ensaios individuais
    # ------------------------------------------------------------------
    def _build_line_path(
        self, start: tuple[float, float], goal: tuple[float, float, float], steps: int = 1
    ) -> list[tuple[float, float, float]]:
        x0, y0 = start
        gx, gy, gw = goal
        if steps <= 1:
            return [(x0, y0, gw), (gx, gy, gw)]
        pts: list[tuple[float, float, float]] = []
        for i in range(steps + 1):
            alpha = i / steps
            pts.append((x0 + alpha * (gx - x0), y0 + alpha * (gy - y0), gw))
        return pts

    def move_to_pose_setup(
        self,
        target: tuple[float, float, float],
        timeout_s: float = 8.0,
        check_yaw: bool = False,
    ) -> bool:
        """Move robot gently to a staging pose inside the same half-field before a trial."""
        self.set_follower_limits(0.25, 0.0)
        t_start = time.monotonic()
        last_log_t = 0.0
        settled_since: float | None = None
        full_field = is_full_field_mode(self._resolved_half_side)
        expect_neg = self._resolved_half_side.lower() in ('negative', 'neg', 'left', 'blue', '-x', '-')
        pose0, _ = self.get_pose()
        hold_yaw = target[2] if math.isfinite(target[2]) else (pose0[2] if pose0 is not None else 0.0)
        while rclpy.ok() and (time.monotonic() - t_start) < timeout_s:
            now = time.monotonic()
            pose, age = self.get_pose()
            if pose is None or age > 0.45:
                self.send_halt()
                time.sleep(0.05)
                continue
            if full_field:
                with self._lock:
                    half_len = max(1.0, self._field_dims[0] / 2.0)
                    half_wid = max(0.8, self._field_dims[1] / 2.0)
                if abs(pose[0]) > (half_len - 0.15) or abs(pose[1]) > (half_wid - 0.15):
                    self.send_halt()
                    self.get_logger().error(
                        f'Setup abortado: robô perto demais da borda da quadra ({pose[0]:.2f}, {pose[1]:.2f}).'
                    )
                    return False
            else:
                # Proteção de meia quadra: nunca deixa o robô cruzar para o lado sem piso.
                if (expect_neg and pose[0] > 0.10) or ((not expect_neg) and pose[0] < -0.10):
                    self.send_halt()
                    self.get_logger().error(
                        f'Setup abortado: robô cruzou para fora da meia quadra ({pose[0]:.2f}, {pose[1]:.2f}).'
                    )
                    return False
            effective_target = (target[0], target[1], hold_yaw)
            pts = self._build_line_path((pose[0], pose[1]), effective_target)
            self.publish_goal_and_path(pts, effective_target, disable_arrival_latch=False)
            pos_err = math.hypot(pose[0] - target[0], pose[1] - target[1])
            yaw_err = abs(normalize_angle(hold_yaw - pose[2]))
            if (now - last_log_t) >= 1.5:
                vx, vy, vw = self.get_cmd()
                self.get_logger().info(
                    f'[Setup] pose=({pose[0]:.2f},{pose[1]:.2f},{math.degrees(pose[2]):.0f}deg) '
                    f'-> alvo=({target[0]:.2f},{target[1]:.2f}) err={pos_err * 1000:.0f}mm | '
                    f'cmd=({vx:.2f},{vy:.2f},{vw:.2f})'
                )
                last_log_t = now
            reached = (pos_err < 0.10) and ((not check_yaw) or (yaw_err < 0.25))
            if reached:
                if settled_since is None:
                    settled_since = now
                elif (now - settled_since) >= 0.25:
                    self.pause_halted(0.35)
                    return True
            else:
                settled_since = None
            time.sleep(0.05)
        pose, _ = self.get_pose()
        vx, vy, vw = self.get_cmd()
        self.get_logger().warn(
            f'Setup não convergiu em {timeout_s:.1f}s (alvo=({target[0]:.2f},{target[1]:.2f}), '
            f'pose_atual={pose}, ultimo_cmd=({vx:.2f},{vy:.2f},{vw:.2f})).'
        )
        self.pause_halted(0.4)
        return False

    def _wait_for_vision(self, timeout_s: float = 5.0) -> bool:
        """Wait briefly for SSL-Vision to recover before starting a trial."""
        deadline = time.monotonic() + timeout_s
        warned = False
        while rclpy.ok() and time.monotonic() < deadline:
            pose, age = self.get_pose()
            if pose is not None and age < 0.45:
                return True
            if not warned:
                self.get_logger().warn('Aguardando visão recuperar antes do próximo teste...')
                self.send_halt()
                warned = True
            time.sleep(0.05)
        return False

    def _run_point_trial_raw(
        self,
        target: tuple[float, float, float],
        mode: str,
        timeout_s: float,
    ) -> tuple[TrialMetrics, list[Sample]]:
        """Execute one point-to-point (linear) or in-place turn (angular) trial and return samples."""
        self._wait_for_vision(timeout_s=5.0)
        samples: list[Sample] = []
        aborted = False
        abort_reason = ''
        t_start = time.monotonic()
        settled_since: float | None = None
        last_sample_stamp = -1.0

        while rclpy.ok() and (time.monotonic() - t_start) < timeout_s:
            now = time.monotonic()
            pose, pose_stamp, age = self.get_pose_with_stamp()
            if pose is None or age > 0.65:
                aborted = True
                abort_reason = 'vision_lost'
                self.send_halt()
                break

            box = self.get_safe_box()
            # Pequena margem extra de 12 cm para não abortar por ruído na borda da caixa.
            if not (
                (box.x_min - 0.12) <= pose[0] <= (box.x_max + 0.12)
                and (box.y_min - 0.12) <= pose[1] <= (box.y_max + 0.12)
            ):
                aborted = True
                abort_reason = f'out_of_safe_box({pose[0]:.2f},{pose[1]:.2f})'
                self.send_halt()
                break

            pts = self._build_line_path((pose[0], pose[1]), target, steps=1)
            self.publish_goal_and_path(pts, target, disable_arrival_latch=False)

            if pose_stamp != last_sample_stamp:
                last_sample_stamp = pose_stamp
                vx, vy, vw = self.get_cmd()
                samples.append(
                    Sample(
                        t=pose_stamp,
                        x_m=pose[0],
                        y_m=pose[1],
                        yaw=pose[2],
                        cmd_vx=vx,
                        cmd_vy=vy,
                        cmd_w=vw,
                        target_x_m=target[0],
                        target_y_m=target[1],
                        target_yaw=target[2],
                    )
                )

            pos_err_mm = math.hypot(pose[0] - target[0], pose[1] - target[1]) * 1000.0
            yaw_err_deg = abs(math.degrees(normalize_angle(target[2] - pose[2])))
            reached = (pos_err_mm <= 75.0) if mode == 'linear' else (yaw_err_deg <= 9.0)
            if reached:
                if settled_since is None:
                    settled_since = now
                elif (now - settled_since) >= 0.7:
                    break
            else:
                settled_since = None

            time.sleep(0.025)

        self.pause_halted(0.5)
        metrics = compute_trial_metrics(
            samples, mode=mode, aborted=aborted, abort_reason=abort_reason
        )
        return metrics, samples

    def run_point_trial(
        self,
        target: tuple[float, float, float],
        mode: str,
        timeout_s: float,
    ) -> TrialMetrics:
        """Execute one point-to-point (linear) or in-place turn (angular) trial."""
        metrics, _ = self._run_point_trial_raw(target, mode=mode, timeout_s=timeout_s)
        return metrics

    def _run_circle_trial_raw(
        self, duration_s: float
    ) -> tuple[TrialMetrics, list[Sample], list[tuple[float, float]]]:
        """Execute one compound circle trial with face_center=True and return samples + contour."""
        self._wait_for_vision(timeout_s=5.0)
        box = self.get_safe_box()
        cx, cy, radius = box.center_x, box.center_y, box.circle_radius_m
        total_pts = 96
        window_size = 12
        circle_pts: list[tuple[float, float, float]] = []
        for i in range(total_pts):
            th = (2.0 * math.pi * i) / total_pts
            px = cx + radius * math.cos(th)
            py = cy + radius * math.sin(th)
            yaw = math.atan2(cy - py, cx - px)
            circle_pts.append((px, py, yaw))

        samples: list[Sample] = []
        aborted = False
        abort_reason = ''
        current_idx = 0
        initialized = False
        t_start = time.monotonic()
        last_sample_stamp = -1.0

        while rclpy.ok() and (time.monotonic() - t_start) < duration_s:
            pose, pose_stamp, age = self.get_pose_with_stamp()
            if pose is None or age > 0.65:
                aborted = True
                abort_reason = 'vision_lost'
                self.send_halt()
                break

            if not (
                (box.x_min - 0.12) <= pose[0] <= (box.x_max + 0.12)
                and (box.y_min - 0.12) <= pose[1] <= (box.y_max + 0.12)
            ):
                aborted = True
                abort_reason = f'out_of_safe_box({pose[0]:.2f},{pose[1]:.2f})'
                self.send_halt()
                break

            if not initialized:
                current_idx = min(
                    range(total_pts),
                    key=lambda idx: math.hypot(
                        circle_pts[idx][0] - pose[0], circle_pts[idx][1] - pose[1]
                    ),
                )
                initialized = True
            else:
                best_offset = 0
                best_dist = float('inf')
                for offset in range(10):
                    idx = (current_idx + offset) % total_pts
                    d = math.hypot(circle_pts[idx][0] - pose[0], circle_pts[idx][1] - pose[1])
                    if d < best_dist:
                        best_dist = d
                        best_offset = offset
                current_idx = (current_idx + best_offset) % total_pts

            window = [circle_pts[(current_idx + k) % total_pts] for k in range(window_size)]
            ref_pt = circle_pts[current_idx]
            goal_pt = window[min(4, len(window) - 1)]
            self.publish_goal_and_path(window, goal_pt, disable_arrival_latch=True)

            if pose_stamp != last_sample_stamp:
                last_sample_stamp = pose_stamp
                vx, vy, vw = self.get_cmd()
                samples.append(
                    Sample(
                        t=pose_stamp,
                        x_m=pose[0],
                        y_m=pose[1],
                        yaw=pose[2],
                        cmd_vx=vx,
                        cmd_vy=vy,
                        cmd_w=vw,
                        target_x_m=ref_pt[0],
                        target_y_m=ref_pt[1],
                        target_yaw=ref_pt[2],
                    )
                )
            time.sleep(0.025)

        self.pause_halted(0.6)
        metrics = compute_trial_metrics(
            samples, mode='compound', aborted=aborted, abort_reason=abort_reason
        )
        ref_xy = [(p[0], p[1]) for p in circle_pts] + [(circle_pts[0][0], circle_pts[0][1])]
        return metrics, samples, ref_xy

    def run_circle_trial(self, duration_s: float) -> TrialMetrics:
        """Execute one compound circle trial with face_center=True inside the safe half-box."""
        metrics, _, _ = self._run_circle_trial_raw(duration_s=duration_s)
        return metrics

    # ------------------------------------------------------------------
    # Orquestração das 3 etapas
    # ------------------------------------------------------------------
    def _check_battery(self) -> None:
        batt = self.get_battery()
        if self.min_battery_level > 0 and batt is not None and batt < self.min_battery_level:
            self.get_logger().warn(
                f'Bateria abaixo do limiar configurado ({batt} < {self.min_battery_level}).'
            )

    def _publish_direct_vel(self, vx_world: float, vy_world: float, w: float) -> None:
        if self.radio_cmd_pub is None:
            return
        msg = RobotCmd()
        cmd = RobotCmdData()
        cmd.id = self.radio_robot_id
        cmd.x_velocity = float(vx_world)
        cmd.y_velocity = float(vy_world)
        cmd.angular_velocity = float(w)
        cmd.kick_speed = 0.0
        msg.robots.append(cmd)
        self.radio_cmd_pub.publish(msg)

    def _run_open_loop_pulse(
        self, label: str, body_vx: float, body_vy: float, w: float, duration_s: float
    ) -> None:
        pose0, age0 = self.get_pose()
        if pose0 is None or age0 > 0.45:
            self.get_logger().error(f'[CHECK {label}] Sem pose da visão.')
            return
        full_field = is_full_field_mode(self._resolved_half_side)
        expect_neg = self._resolved_half_side.lower() in ('negative', 'neg', 'left', 'blue', '-x', '-')
        box = self.get_safe_box()
        t_end = time.monotonic() + duration_s
        while rclpy.ok() and time.monotonic() < t_end:
            pose, age = self.get_pose()
            if pose is None or age > 0.45:
                break
            if full_field:
                if not box.contains(pose[0], pose[1]):
                    self.get_logger().warn(f'[CHECK {label}] Parado por margem da caixa segura da quadra.')
                    break
            elif (expect_neg and pose[0] > -0.10) or ((not expect_neg) and pose[0] < 0.10):
                self.get_logger().warn(f'[CHECK {label}] Parado por margem do meio de campo.')
                break
            th = pose[2]
            vx_w = body_vx * math.cos(th) - body_vy * math.sin(th)
            vy_w = body_vx * math.sin(th) + body_vy * math.cos(th)
            self._publish_direct_vel(vx_w, vy_w, w)
            time.sleep(0.025)

        t_stop = time.monotonic() + 0.6
        while rclpy.ok() and time.monotonic() < t_stop:
            self._publish_direct_vel(0.0, 0.0, 0.0)
            time.sleep(0.03)

        pose1, _ = self.get_pose()
        if pose1 is None:
            self.get_logger().error(f'[CHECK {label}] Visão perdida após o pulso.')
            return
        dx_w = pose1[0] - pose0[0]
        dy_w = pose1[1] - pose0[1]
        th0 = pose0[2]
        d_fwd = dx_w * math.cos(th0) + dy_w * math.sin(th0)
        d_left = -dx_w * math.sin(th0) + dy_w * math.cos(th0)
        dyaw_deg = math.degrees(normalize_angle(pose1[2] - pose0[2]))
        self.get_logger().info(
            f'[CHECK {label}] pose0=({pose0[0]:.2f},{pose0[1]:.2f},{math.degrees(th0):.0f}deg) -> '
            f'pose1=({pose1[0]:.2f},{pose1[1]:.2f},{math.degrees(pose1[2]):.0f}deg) | '
            f'd_fwd={d_fwd:+.3f}m, d_left={d_left:+.3f}m, dyaw={dyaw_deg:+.1f}deg'
        )

    def run_axis_check(self) -> dict[str, Any]:
        """Short open-loop pulses on +vx_body, +vy_body, +w and -w to verify axis signs."""
        self.get_logger().info(
            '=== MODO CHECK (MALHA ABERTA): testando +vx_body, +vy_body, +w e -w (0.45s cada) ==='
        )
        self._run_open_loop_pulse('+VX_BODY (+0.55m/s)', 0.55, 0.0, 0.0, 0.45)
        self._run_open_loop_pulse('+VY_BODY (+0.55m/s)', 0.0, 0.55, 0.0, 0.45)
        self._run_open_loop_pulse('+W (+2.80rad/s)', 0.0, 0.0, 2.80, 0.40)
        self._run_open_loop_pulse('-W (-2.80rad/s)', 0.0, 0.0, -2.80, 0.40)
        self.get_logger().info('=== FIM DO MODO CHECK ===')
        return {}

    def run_firmware_calibration(self, box: SafeHalfBox) -> bool:
        """Move robot to the center of the half-field and trigger firmware wheel calibration."""
        self.get_logger().info(
            f'=== PASSO 0 (FIRMWARE): indo para o centro da meia quadra '
            f'({box.center_x:.2f}, {box.center_y:.2f}) antes de calibrate {self.radio_robot_id} ==='
        )
        pose_now, _ = self.get_pose()
        if pose_now is None or math.hypot(pose_now[0] - box.center_x, pose_now[1] - box.center_y) > 0.14:
            if not self.move_to_pose_setup(
                (box.center_x, box.center_y, float('nan')), timeout_s=10.0, check_yaw=False
            ):
                self.get_logger().warn(
                    'Robô não chegou exatamente ao centro da meia quadra; prosseguindo se estiver na caixa segura.'
                )
                pose_now, _ = self.get_pose()
                if pose_now is None or not box.contains(pose_now[0], pose_now[1]):
                    self.get_logger().error('Abortando calibração de firmware: robô fora da caixa segura.')
                    return False

        self.pause_halted(0.6)
        self.get_logger().info(
            f'[FW CALIB] Enviando CONFIG_FLAG_RUN_CALIBRATION para o robô {self.radio_robot_id} via /nrf24/calibrate_robot...'
        )
        msg = UInt8()
        msg.data = int(self.radio_robot_id) & 0xFF
        for _ in range(3):
            self.fw_calib_pub.publish(msg)
            time.sleep(0.15)

        t_start = time.monotonic()
        still_since: float | None = None
        win_pose, win_t, _ = self.get_pose_with_stamp()
        last_log_t = t_start
        saw_motion = False
        moving = False

        while rclpy.ok():
            now = time.monotonic()
            elapsed = now - t_start
            if elapsed >= self.fw_calib_timeout_s:
                self.get_logger().warn(
                    f'[FW CALIB] Tempo limite ({self.fw_calib_timeout_s:.0f}s) atingido; prosseguindo.'
                )
                break

            # Avalia movimento em janela de 1.0 s (imune a jitter de 2 mm da câmera a 30 Hz)
            pose, stamp, age = self.get_pose_with_stamp()
            if pose is not None and age < 0.65:
                if win_pose is None:
                    win_pose, win_t = pose, stamp
                elif (stamp - win_t) >= 1.0:
                    disp_m = math.hypot(pose[0] - win_pose[0], pose[1] - win_pose[1])
                    dyaw = abs(normalize_angle(pose[2] - win_pose[2]))
                    moving = (disp_m > 0.035) or (dyaw > 0.14)
                    if moving:
                        saw_motion = True
                    win_pose, win_t = pose, stamp

            if elapsed >= self.fw_calib_min_wait_s:
                if moving:
                    still_since = None
                else:
                    if still_since is None:
                        still_since = now
                    elif (now - still_since) >= 6.0:
                        self.get_logger().info(
                            f'[FW CALIB] Calibração de firmware concluída em {elapsed:.1f}s '
                            f'(movimento detectado={saw_motion}).'
                        )
                        break

            if (now - last_log_t) >= 5.0:
                self.get_logger().info(
                    f'[FW CALIB] Aguardando firmware calibrar... ({elapsed:.0f}s / '
                    f'min={self.fw_calib_min_wait_s:.0f}s, max={self.fw_calib_timeout_s:.0f}s)'
                )
                last_log_t = now
            time.sleep(0.1)

        time.sleep(1.0)
        return rclpy.ok()

    def _ensure_inside_box(self, box: SafeHalfBox, target_xy: tuple[float, float] | None = None) -> bool:
        """Bring robot back inside the safe half-box if a prior trial drifted outside."""
        self._wait_for_vision(timeout_s=5.0)
        pose, _ = self.get_pose()
        if pose is not None and box.contains(pose[0], pose[1]):
            return True
        tx, ty = target_xy if target_xy is not None else (box.center_x, box.center_y)
        self.get_logger().info(
            f'Robô fora da caixa segura; retornando suavemente para ({tx:.2f}, {ty:.2f})...'
        )
        return self.move_to_pose_setup((tx, ty, float('nan')), timeout_s=8.0, check_yaw=False)

    def run_validation_suite(
        self,
        label: str,
        params: dict[str, float],
        box: SafeHalfBox,
        save_plots: bool = False,
    ) -> dict[str, Any]:
        """Run a standardized line + circle benchmark and optionally save headless PNG plots."""
        self.get_logger().info(
            f'=== VALIDAÇÃO ({label}): linha + círculo com '
            f'min_v={params["min_linear_speed"]:.2f}, min_w={params["min_angular_speed"]:.2f}, '
            f'kp_lin={params["p_gain_linear"]:.2f}, kd_lin={params.get("d_gain_linear", 0.0):.2f}, '
            f'kp_ang={params["p_gain_angular"]:.2f}, kd_ang={params["d_gain_angular"]:.2f}, '
            f'la={params["lookahead_distance"]:.0f}mm, dt_lat={params.get("latency_comp_s", 0.045) * 1000:.0f}ms ==='
        )
        self.set_follower_params(params)

        # 1) Validação em linha (ida e volta na meia quadra)
        pose_now, _ = self.get_pose()
        start_x = pose_now[0] if pose_now is not None else box.center_x
        start_y = pose_now[1] if pose_now is not None else box.center_y
        p0_xy, p1_xy = compute_linear_endpoints(box, start_x, start_y)
        if pose_now is None or not box.contains(pose_now[0], pose_now[1]):
            self.move_to_pose_setup((p0_xy[0], p0_xy[1], float('nan')), check_yaw=False)

        leg_pose, _ = self.get_pose()
        leg_yaw = leg_pose[2] if leg_pose is not None else 0.0
        line_metrics, line_samples = self._run_point_trial_raw(
            (p1_xy[0], p1_xy[1], leg_yaw), mode='linear', timeout_s=self.linear_timeout_s
        )
        line_ref = [
            (
                p0_xy[0] + (i / 30.0) * (p1_xy[0] - p0_xy[0]),
                p0_xy[1] + (i / 30.0) * (p1_xy[1] - p0_xy[1]),
            )
            for i in range(31)
        ]

        # 2) Validação em círculo (face_center=True)
        pose_now, _ = self.get_pose()
        dist_to_circle = (
            abs(math.hypot(pose_now[0] - box.center_x, pose_now[1] - box.center_y) - box.circle_radius_m)
            if pose_now is not None
            else 999.0
        )
        if pose_now is None or (not box.contains(pose_now[0], pose_now[1])) or dist_to_circle > 0.35:
            ang = (
                math.atan2(pose_now[1] - box.center_y, pose_now[0] - box.center_x)
                if pose_now is not None
                else 0.0
            )
            start_circle = (
                box.center_x + box.circle_radius_m * math.cos(ang),
                box.center_y + box.circle_radius_m * math.sin(ang),
                float('nan'),
            )
            self.move_to_pose_setup(start_circle, check_yaw=False)

        circle_metrics, circle_samples, circle_ref = self._run_circle_trial_raw(
            duration_s=max(10.0, self.compound_duration_s)
        )

        combined_score = float(line_metrics.score + circle_metrics.score)
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        plots: dict[str, str] = {}
        if save_plots:
            line_png = os.path.join(self.images_dir, f'calib_line_robo_{self.robot_id}_{stamp}.png')
            circle_png = os.path.join(self.images_dir, f'calib_circle_robo_{self.robot_id}_{stamp}.png')
            if save_validation_plot(
                line_png,
                f'Validação Linha ({label}) - Robô {self.robot_id}',
                line_ref,
                line_samples,
                [
                    f'Final: {line_metrics.final_pos_err_mm:.1f} mm',
                    f'RMSE:  {line_metrics.rmse_pos_mm:.1f} mm',
                    f'Stall: {line_metrics.stall_ratio_lin * 100:.1f}%',
                    f'Score: {line_metrics.score:.1f}',
                ],
            ):
                plots['line'] = line_png
            if save_validation_plot(
                circle_png,
                f'Validação Círculo ({label}) - Robô {self.robot_id}',
                circle_ref,
                circle_samples,
                [
                    f'MAE:   {circle_metrics.mae_pos_mm:.1f} mm',
                    f'RMSE:  {circle_metrics.rmse_pos_mm:.1f} mm',
                    f'Yaw:   {circle_metrics.rmse_yaw_deg:.1f} deg',
                    f'Stall: ({circle_metrics.stall_ratio_lin * 100:.0f}%, {circle_metrics.stall_ratio_ang * 100:.0f}%)',
                ],
            ):
                plots['circle'] = circle_png

        self.get_logger().info(
            f'  [{label}] combinado={combined_score:.1f} | '
            f'Linha(final={line_metrics.final_pos_err_mm:.0f}mm, rmse={line_metrics.rmse_pos_mm:.0f}mm, score={line_metrics.score:.1f}) | '
            f'Círculo(mae={circle_metrics.mae_pos_mm:.0f}mm, rmse={circle_metrics.rmse_pos_mm:.0f}mm, yaw={circle_metrics.rmse_yaw_deg:.1f}deg, score={circle_metrics.score:.1f})'
        )
        return {
            'label': label,
            'params': dict(params),
            'combined_score': combined_score,
            'line': asdict(line_metrics),
            'circle': asdict(circle_metrics),
            'plots': plots,
        }

    def run_suite(self) -> dict[str, Any]:
        if not self.wait_for_robot_and_follower():
            return {}

        if self.stage == 'check':
            return self.run_axis_check()

        box = self.get_safe_box()
        results: dict[str, Any] = {
            'timestamp': datetime.datetime.now().isoformat(),
            'robot_id': self.robot_id,
            'half_side': self._resolved_half_side,
            'safe_box': asdict(box),
            'match_config_path': self.match_config_path,
            'trials': [],
        }

        if self.run_fw_calibrate and rclpy.ok():
            if not self.run_firmware_calibration(box):
                self.pause_halted(0.5)
                return results

        prev_params = (
            read_motion_params_from_match_config(self.match_config_path)
            if self.match_config_path
            else read_motion_params_from_match_config('')
        )
        results['previous_params'] = prev_params

        baseline_val: dict[str, Any] | None = None
        if self.save_if_better and not self.force_save and rclpy.ok():
            baseline_val = self.run_validation_suite(
                'baseline_anterior', prev_params, box, save_plots=False
            )
            results['baseline_validation'] = baseline_val

        best_linear = self.fixed_min_linear if self.fixed_min_linear >= 0.0 else 0.0
        best_angular = self.fixed_min_angular if self.fixed_min_angular >= 0.0 else 0.0
        latency_sample_groups: list[list[Sample]] = []

        # Zera compensação de latência durante A/B/C para medir a latência real pura do sistema.
        if self.stage in ('all', 'full', 'calibrate'):
            self.set_follower_params({'latency_comp_s': 0.0, 'd_gain_linear': 0.0})

        # ---- ETAPA A: LINEAR (ida e volta em Y partindo da pose atual dentro da meia quadra) ----
        if self.stage in ('all', 'full', 'calibrate', 'linear'):
            pose_now, _ = self.get_pose()
            if pose_now is None:
                self.get_logger().error('Etapa A cancelada: pose indisponível.')
                return results

            p0_xy, p1_xy = compute_linear_endpoints(box, pose_now[0], pose_now[1])
            self.get_logger().info(
                f'=== ETAPA A (LINEAR): ida e volta entre ({p0_xy[0]:.2f},{p0_xy[1]:.2f}) e '
                f'({p1_xy[0]:.2f},{p1_xy[1]:.2f}) mantendo yaw atual ==='
            )
            if not box.contains(pose_now[0], pose_now[1]):
                self.get_logger().info(
                    'Robô fora da caixa segura; aproximando do ponto inicial sem girar...'
                )
                if not self.move_to_pose_setup(
                    (p0_xy[0], p0_xy[1], float('nan')), check_yaw=False
                ):
                    self.get_logger().error(
                        'Etapa A cancelada: robô não entrou na caixa segura da meia quadra.'
                    )
                    self.pause_halted(0.5)
                    return results

            linear_rows: list[tuple[float, TrialMetrics]] = []
            going_to_p1 = True
            for cand in self.linear_candidates:
                if not rclpy.ok():
                    break
                self._check_battery()
                leg_pose, _ = self.get_pose()
                leg_yaw = leg_pose[2] if leg_pose is not None else pose_now[2]
                target_xy = p1_xy if going_to_p1 else p0_xy
                target = (target_xy[0], target_xy[1], leg_yaw)
                going_to_p1 = not going_to_p1
                self.get_logger().info(
                    f'[Linear] Testando min_linear_speed={cand:.2f} m/s -> '
                    f'alvo ({target[0]:.2f}, {target[1]:.2f}), yaw={math.degrees(leg_yaw):.0f}deg'
                )
                if not self.set_follower_limits(cand, 0.0):
                    continue
                self._ensure_inside_box(box)
                metrics, samples = self._run_point_trial_raw(
                    target, mode='linear', timeout_s=self.linear_timeout_s
                )
                if not metrics.aborted:
                    latency_sample_groups.append(samples)
                linear_rows.append((cand, metrics))
                results['trials'].append(
                    {
                        'stage': 'linear',
                        'min_linear_speed': cand,
                        'min_angular_speed': 0.0,
                        'battery_pct': self.get_battery(),
                        **asdict(metrics),
                    }
                )
                abort_tag = f' | ABORT={metrics.abort_reason}' if metrics.aborted else ''
                self.get_logger().info(
                    f'  -> score={metrics.score:.1f} | final={metrics.final_pos_err_mm:.0f}mm | '
                    f'rmse={metrics.rmse_pos_mm:.1f}mm | stall={metrics.stall_ratio_lin * 100:.1f}% | '
                    f'jerk={metrics.jerk_lin_rms:.2f} | hunting={metrics.hunting_lin_flips} | '
                    f'settle={metrics.settling_time_s}{abort_tag}'
                )

            if linear_rows:
                linear_rows.sort(key=lambda item: item[1].score)
                best_linear = linear_rows[0][0]
                self.get_logger().info(
                    f'>>> Melhor Etapa A (linear): min_linear_speed = {best_linear:.2f} m/s '
                    f'(score={linear_rows[0][1].score:.1f})'
                )

        # ---- ETAPA B: ANGULAR (giros no lugar a partir da pose atual) ----
        if self.stage in ('all', 'full', 'calibrate', 'angular') and rclpy.ok():
            pose_now, _ = self.get_pose()
            if pose_now is None:
                self.get_logger().error('Etapa B cancelada: pose indisponível.')
                return results
            if not box.contains(pose_now[0], pose_now[1]):
                self.get_logger().info('Robô fora da caixa segura; trazendo para o centro...')
                if not self.move_to_pose_setup(
                    (box.center_x, box.center_y, float('nan')), check_yaw=False
                ):
                    self.get_logger().error(
                        'Etapa B cancelada: robô não entrou na caixa segura da meia quadra.'
                    )
                    self.pause_halted(0.5)
                    return results
                pose_now, _ = self.get_pose()

            anchor_x = pose_now[0] if pose_now is not None else box.center_x
            anchor_y = pose_now[1] if pose_now is not None else box.center_y
            self.get_logger().info(
                f'=== ETAPA B (ANGULAR): giros no lugar em ({anchor_x:.2f}, {anchor_y:.2f}) ==='
            )

            angular_rows: list[tuple[float, TrialMetrics]] = []
            angle_deltas = [math.radians(90.0), math.radians(-90.0)]
            for idx, cand in enumerate(self.angular_candidates):
                if not rclpy.ok():
                    break
                self._check_battery()
                cur_pose, _ = self.get_pose()
                base_yaw = cur_pose[2] if cur_pose is not None else 0.0
                delta = angle_deltas[idx % len(angle_deltas)]
                target_yaw = normalize_angle(base_yaw + delta)
                target = (anchor_x, anchor_y, target_yaw)
                self.get_logger().info(
                    f'[Angular] Testando min_angular_speed={cand:.2f} rad/s -> '
                    f'delta={math.degrees(delta):+.0f}deg (alvo yaw={math.degrees(target_yaw):.0f}deg)'
                )
                if not self.set_follower_limits(best_linear, cand):
                    continue
                self._ensure_inside_box(box)
                metrics, samples = self._run_point_trial_raw(
                    target, mode='angular', timeout_s=self.angular_timeout_s
                )
                if not metrics.aborted:
                    latency_sample_groups.append(samples)
                angular_rows.append((cand, metrics))
                results['trials'].append(
                    {
                        'stage': 'angular',
                        'min_linear_speed': best_linear,
                        'min_angular_speed': cand,
                        'battery_pct': self.get_battery(),
                        **asdict(metrics),
                    }
                )
                abort_tag = f' | ABORT={metrics.abort_reason}' if metrics.aborted else ''
                self.get_logger().info(
                    f'  -> score={metrics.score:.1f} | final={metrics.final_yaw_err_deg:.1f}deg | '
                    f'rmse_yaw={metrics.rmse_yaw_deg:.1f}deg | stall={metrics.stall_ratio_ang * 100:.1f}% | '
                    f'jerk={metrics.jerk_ang_rms:.2f} | hunting={metrics.hunting_ang_flips} | '
                    f'settle={metrics.settling_time_s}{abort_tag}'
                )

            if angular_rows:
                angular_rows.sort(key=lambda item: item[1].score)
                best_angular = angular_rows[0][0]
                self.get_logger().info(
                    f'>>> Melhor Etapa B (angular): min_angular_speed = {best_angular:.2f} rad/s '
                    f'(score={angular_rows[0][1].score:.1f})'
                )

        # ---- ETAPA C: COMPOSTO (círculo com face_center na meia quadra) ----
        final_linear, final_angular = best_linear, best_angular
        if self.stage in ('all', 'full', 'calibrate', 'compound') and rclpy.ok():
            raw_pairs = [
                (best_linear, best_angular),
                (best_linear, 0.0),
                (best_linear, round(max(0.0, best_angular - 0.5), 2)),
                (round(max(0.0, best_linear - 0.05), 2), best_angular),
                (round(best_linear + 0.05, 2), best_angular),
            ]
            compound_pairs: list[tuple[float, float]] = []
            for pair in raw_pairs:
                if pair not in compound_pairs:
                    compound_pairs.append(pair)

            pose_now, _ = self.get_pose()
            self.get_logger().info(
                f'=== ETAPA C (COMPOSTO): círculo R={box.circle_radius_m:.2f}m em '
                f'({box.center_x:.2f},{box.center_y:.2f}) com {len(compound_pairs)} pares ==='
            )
            dist_to_circle = (
                abs(math.hypot(pose_now[0] - box.center_x, pose_now[1] - box.center_y) - box.circle_radius_m)
                if pose_now is not None
                else 999.0
            )
            if pose_now is None or (not box.contains(pose_now[0], pose_now[1])) or dist_to_circle > 0.35:
                ang = (
                    math.atan2(pose_now[1] - box.center_y, pose_now[0] - box.center_x)
                    if pose_now is not None
                    else 0.0
                )
                start_circle = (
                    box.center_x + box.circle_radius_m * math.cos(ang),
                    box.center_y + box.circle_radius_m * math.sin(ang),
                    float('nan'),
                )
                if not self.move_to_pose_setup(start_circle, check_yaw=False):
                    self.get_logger().error(
                        'Etapa C cancelada: robô não chegou próximo à borda do círculo.'
                    )
                    self.pause_halted(0.5)
                    return results

            compound_rows: list[tuple[tuple[float, float], TrialMetrics]] = []
            for v_min, w_min in compound_pairs:
                if not rclpy.ok():
                    break
                self._check_battery()
                self.get_logger().info(
                    f'[Composto] Testando min_linear={v_min:.2f} m/s, min_angular={w_min:.2f} rad/s'
                )
                if not self.set_follower_limits(v_min, w_min):
                    continue
                self._ensure_inside_box(box)
                metrics, samples, _ = self._run_circle_trial_raw(duration_s=self.compound_duration_s)
                if not metrics.aborted:
                    latency_sample_groups.append(samples)
                compound_rows.append(((v_min, w_min), metrics))
                results['trials'].append(
                    {
                        'stage': 'compound',
                        'min_linear_speed': v_min,
                        'min_angular_speed': w_min,
                        'battery_pct': self.get_battery(),
                        **asdict(metrics),
                    }
                )
                abort_tag = f' | ABORT={metrics.abort_reason}' if metrics.aborted else ''
                self.get_logger().info(
                    f'  -> score={metrics.score:.1f} | rmse_pos={metrics.rmse_pos_mm:.1f}mm | '
                    f'rmse_yaw={metrics.rmse_yaw_deg:.1f}deg | '
                    f'stall=({metrics.stall_ratio_lin * 100:.0f}%,{metrics.stall_ratio_ang * 100:.0f}%) | '
                    f'hunting=({metrics.hunting_lin_flips},{metrics.hunting_ang_flips}){abort_tag}'
                )

            if compound_rows:
                compound_rows.sort(key=lambda item: item[1].score)
                final_linear, final_angular = compound_rows[0][0]

        # ---- ETAPA D: LATÊNCIA + GANHOS PD LINEARES/ANGULARES + LOOKAHEAD ----
        best_p_lin = 2.0
        best_d_lin = 0.0
        best_p_ang = 2.2
        best_d_ang = 0.25
        best_lookahead = 140.0
        best_latency_comp = 0.045
        ran_gains = False
        if self.stage in ('gains', 'full', 'calibrate') and rclpy.ok():
            ran_gains = True
            self.set_follower_params(
                {
                    'min_linear_speed': final_linear,
                    'min_angular_speed': final_angular,
                    'p_gain_linear': best_p_lin,
                    'd_gain_linear': best_d_lin,
                    'p_gain_angular': best_p_ang,
                    'd_gain_angular': best_d_ang,
                    'lookahead_distance': best_lookahead,
                    'latency_comp_s': 0.0,
                }
            )

            # D1a: p_gain_linear na reta (também coleta amostras se A/B/C não rodaram)
            pose_now, _ = self.get_pose()
            if pose_now is not None:
                p0_xy, p1_xy = compute_linear_endpoints(box, pose_now[0], pose_now[1])
                self._ensure_inside_box(box, p0_xy)
                self.get_logger().info(
                    f'=== ETAPA D1a (p_gain_linear): reta ({p0_xy[0]:.2f},{p0_xy[1]:.2f}) <-> '
                    f'({p1_xy[0]:.2f},{p1_xy[1]:.2f}) | min_v={final_linear:.2f}, min_w={final_angular:.2f} ==='
                )
                p_lin_rows: list[tuple[float, TrialMetrics]] = []
                going_to_p1 = True
                for kp_lin in (1.6, 2.0, 2.5, 3.0):
                    if not rclpy.ok():
                        break
                    self._ensure_inside_box(box, p0_xy if going_to_p1 else p1_xy)
                    leg_pose, _ = self.get_pose()
                    leg_yaw = leg_pose[2] if leg_pose is not None else pose_now[2]
                    target_xy = p1_xy if going_to_p1 else p0_xy
                    going_to_p1 = not going_to_p1
                    target = (target_xy[0], target_xy[1], leg_yaw)
                    self.get_logger().info(
                        f'[Gains D1a] Testando p_gain_linear={kp_lin:.2f} -> alvo ({target[0]:.2f},{target[1]:.2f})'
                    )
                    if not self.set_follower_params({'p_gain_linear': kp_lin}):
                        continue
                    metrics, samples = self._run_point_trial_raw(
                        target, mode='linear', timeout_s=self.linear_timeout_s
                    )
                    if not metrics.aborted:
                        latency_sample_groups.append(samples)
                    p_lin_rows.append((kp_lin, metrics))
                    results['trials'].append(
                        {
                            'stage': 'gains_p_linear',
                            'min_linear_speed': final_linear,
                            'min_angular_speed': final_angular,
                            'p_gain_linear': kp_lin,
                            'd_gain_linear': best_d_lin,
                            'p_gain_angular': best_p_ang,
                            'd_gain_angular': best_d_ang,
                            'lookahead_distance': best_lookahead,
                            'latency_comp_s': 0.0,
                            'battery_pct': self.get_battery(),
                            **asdict(metrics),
                        }
                    )
                    abort_tag = f' | ABORT={metrics.abort_reason}' if metrics.aborted else ''
                    self.get_logger().info(
                        f'  -> score={metrics.score:.1f} | final={metrics.final_pos_err_mm:.0f}mm | '
                        f'rmse={metrics.rmse_pos_mm:.1f}mm | jerk={metrics.jerk_lin_rms:.2f} | '
                        f'hunting={metrics.hunting_lin_flips} | settle={metrics.settling_time_s}{abort_tag}'
                    )
                if p_lin_rows:
                    p_lin_rows.sort(key=lambda item: item[1].score)
                    best_p_lin = p_lin_rows[0][0]
                    self.set_follower_params({'p_gain_linear': best_p_lin})
                    self.get_logger().info(
                        f'>>> Melhor D1a: p_gain_linear = {best_p_lin:.2f} (score={p_lin_rows[0][1].score:.1f})'
                    )

                # D0: Estimação automática de dt_lat por correlação cruzada + validação fina
                est_lat_s, lat_corr = estimate_latency_s(latency_sample_groups)
                results['estimated_latency_s'] = est_lat_s
                results['estimated_latency_corr'] = lat_corr
                self.get_logger().info(
                    f'=== ETAPA D0 (LATÊNCIA): dt_lat estimado = {est_lat_s * 1000:.0f} ms '
                    f'(correlação={lat_corr:.2f}, {len(latency_sample_groups)} ensaios) ==='
                )
                lat_cands_raw = [
                    0.0,
                    round(max(0.015, est_lat_s * 0.65), 3),
                    round(est_lat_s, 3),
                    round(min(0.12, est_lat_s * 1.25), 3),
                ]
                lat_cands: list[float] = []
                for c in lat_cands_raw:
                    if all(abs(c - prev) >= 0.008 for prev in lat_cands):
                        lat_cands.append(c)

                lat_rows: list[tuple[float, TrialMetrics]] = []
                for dt_lat in lat_cands:
                    if not rclpy.ok():
                        break
                    self._ensure_inside_box(box)
                    self.get_logger().info(f'[Gains D0] Testando latency_comp_s={dt_lat * 1000:.0f} ms')
                    if not self.set_follower_params({'latency_comp_s': dt_lat}):
                        continue
                    metrics = self.run_circle_trial(duration_s=self.compound_duration_s)
                    lat_rows.append((dt_lat, metrics))
                    results['trials'].append(
                        {
                            'stage': 'gains_latency',
                            'min_linear_speed': final_linear,
                            'min_angular_speed': final_angular,
                            'p_gain_linear': best_p_lin,
                            'd_gain_linear': best_d_lin,
                            'p_gain_angular': best_p_ang,
                            'd_gain_angular': best_d_ang,
                            'lookahead_distance': best_lookahead,
                            'latency_comp_s': dt_lat,
                            'battery_pct': self.get_battery(),
                            **asdict(metrics),
                        }
                    )
                    abort_tag = f' | ABORT={metrics.abort_reason}' if metrics.aborted else ''
                    self.get_logger().info(
                        f'  -> score={metrics.score:.1f} | rmse_pos={metrics.rmse_pos_mm:.1f}mm | '
                        f'rmse_yaw={metrics.rmse_yaw_deg:.1f}deg | '
                        f'stall=({metrics.stall_ratio_lin * 100:.0f}%,{metrics.stall_ratio_ang * 100:.0f}%){abort_tag}'
                    )
                if lat_rows:
                    lat_rows.sort(key=lambda item: item[1].score)
                    best_latency_comp = lat_rows[0][0]
                    self.set_follower_params({'latency_comp_s': best_latency_comp})
                    self.get_logger().info(
                        f'>>> Melhor D0: latency_comp_s = {best_latency_comp * 1000:.0f} ms '
                        f'(score={lat_rows[0][1].score:.1f})'
                    )

                # D1b: d_gain_linear (amortecimento derivativo linear com Kalman + dt_lat ativos)
                self.get_logger().info(
                    f'=== ETAPA D1b (d_gain_linear): kp_lin={best_p_lin:.2f}, '
                    f'dt_lat={best_latency_comp * 1000:.0f}ms ==='
                )
                d_lin_rows: list[tuple[float, TrialMetrics]] = []
                for kd_lin in (0.0, 0.08, 0.16, 0.25, 0.35):
                    if not rclpy.ok():
                        break
                    self._ensure_inside_box(box, p0_xy if going_to_p1 else p1_xy)
                    leg_pose, _ = self.get_pose()
                    leg_yaw = leg_pose[2] if leg_pose is not None else pose_now[2]
                    target_xy = p1_xy if going_to_p1 else p0_xy
                    going_to_p1 = not going_to_p1
                    target = (target_xy[0], target_xy[1], leg_yaw)
                    self.get_logger().info(
                        f'[Gains D1b] Testando d_gain_linear={kd_lin:.2f} -> alvo ({target[0]:.2f},{target[1]:.2f})'
                    )
                    if not self.set_follower_params({'d_gain_linear': kd_lin}):
                        continue
                    metrics = self.run_point_trial(target, mode='linear', timeout_s=self.linear_timeout_s)
                    d_lin_rows.append((kd_lin, metrics))
                    results['trials'].append(
                        {
                            'stage': 'gains_d_linear',
                            'min_linear_speed': final_linear,
                            'min_angular_speed': final_angular,
                            'p_gain_linear': best_p_lin,
                            'd_gain_linear': kd_lin,
                            'p_gain_angular': best_p_ang,
                            'd_gain_angular': best_d_ang,
                            'lookahead_distance': best_lookahead,
                            'latency_comp_s': best_latency_comp,
                            'battery_pct': self.get_battery(),
                            **asdict(metrics),
                        }
                    )
                    abort_tag = f' | ABORT={metrics.abort_reason}' if metrics.aborted else ''
                    self.get_logger().info(
                        f'  -> score={metrics.score:.1f} | final={metrics.final_pos_err_mm:.0f}mm | '
                        f'rmse={metrics.rmse_pos_mm:.1f}mm | jerk={metrics.jerk_lin_rms:.2f} | '
                        f'hunting={metrics.hunting_lin_flips} | settle={metrics.settling_time_s}{abort_tag}'
                    )
                if d_lin_rows:
                    d_lin_rows.sort(key=lambda item: item[1].score)
                    best_d_lin = d_lin_rows[0][0]
                    self.set_follower_params({'d_gain_linear': best_d_lin})
                    self.get_logger().info(
                        f'>>> Melhor D1b: d_gain_linear = {best_d_lin:.2f} (score={d_lin_rows[0][1].score:.1f})'
                    )

            # D2: (p_gain_angular, d_gain_angular) em giros de +-90 deg no lugar
            pose_now, _ = self.get_pose()
            if pose_now is not None and rclpy.ok():
                self._ensure_inside_box(box)
                pose_now, _ = self.get_pose()
                ax = pose_now[0] if pose_now is not None else box.center_x
                ay = pose_now[1] if pose_now is not None else box.center_y
                self.get_logger().info(
                    f'=== ETAPA D2 (p_gain_angular, d_gain_angular): giros em ({ax:.2f},{ay:.2f}) ==='
                )
                pd_ang_rows: list[tuple[tuple[float, float], TrialMetrics]] = []
                ang_pairs = [(1.4, 0.35), (1.8, 0.40), (2.2, 0.25), (2.2, 0.45), (2.6, 0.55)]
                angle_deltas = [math.radians(90.0), math.radians(-90.0)]
                for idx, (kp_ang, kd_ang) in enumerate(ang_pairs):
                    if not rclpy.ok():
                        break
                    self._ensure_inside_box(box)
                    cur_pose, _ = self.get_pose()
                    base_yaw = cur_pose[2] if cur_pose is not None else 0.0
                    delta = angle_deltas[idx % len(angle_deltas)]
                    target_yaw = normalize_angle(base_yaw + delta)
                    target = (ax, ay, target_yaw)
                    self.get_logger().info(
                        f'[Gains D2] Testando p_gain_angular={kp_ang:.2f}, d_gain_angular={kd_ang:.2f} '
                        f'-> delta={math.degrees(delta):+.0f}deg'
                    )
                    if not self.set_follower_params({'p_gain_angular': kp_ang, 'd_gain_angular': kd_ang}):
                        continue
                    metrics = self.run_point_trial(target, mode='angular', timeout_s=self.angular_timeout_s)
                    pd_ang_rows.append(((kp_ang, kd_ang), metrics))
                    results['trials'].append(
                        {
                            'stage': 'gains_pd_angular',
                            'min_linear_speed': final_linear,
                            'min_angular_speed': final_angular,
                            'p_gain_linear': best_p_lin,
                            'd_gain_linear': best_d_lin,
                            'p_gain_angular': kp_ang,
                            'd_gain_angular': kd_ang,
                            'lookahead_distance': best_lookahead,
                            'latency_comp_s': best_latency_comp,
                            'battery_pct': self.get_battery(),
                            **asdict(metrics),
                        }
                    )
                    abort_tag = f' | ABORT={metrics.abort_reason}' if metrics.aborted else ''
                    self.get_logger().info(
                        f'  -> score={metrics.score:.1f} | final={metrics.final_yaw_err_deg:.1f}deg | '
                        f'rmse_yaw={metrics.rmse_yaw_deg:.1f}deg | hunting={metrics.hunting_ang_flips} | '
                        f'settle={metrics.settling_time_s}{abort_tag}'
                    )
                if pd_ang_rows:
                    pd_ang_rows.sort(key=lambda item: item[1].score)
                    best_p_ang, best_d_ang = pd_ang_rows[0][0]
                    self.set_follower_params({'p_gain_angular': best_p_ang, 'd_gain_angular': best_d_ang})
                    self.get_logger().info(
                        f'>>> Melhor D2: p_gain_angular={best_p_ang:.2f}, d_gain_angular={best_d_ang:.2f} '
                        f'(score={pd_ang_rows[0][1].score:.1f})'
                    )

            # D3: lookahead_distance no círculo composto
            pose_now, _ = self.get_pose()
            if pose_now is not None and rclpy.ok():
                self.get_logger().info(
                    f'=== ETAPA D3 (lookahead_distance): círculo R={box.circle_radius_m:.2f}m ==='
                )
                la_rows: list[tuple[float, TrialMetrics]] = []
                for la_mm in (70.0, 100.0, 140.0, 180.0):
                    if not rclpy.ok():
                        break
                    self._ensure_inside_box(box)
                    self.get_logger().info(f'[Gains D3] Testando lookahead_distance={la_mm:.0f} mm')
                    if not self.set_follower_params({'lookahead_distance': la_mm}):
                        continue
                    metrics = self.run_circle_trial(duration_s=self.compound_duration_s)
                    la_rows.append((la_mm, metrics))
                    results['trials'].append(
                        {
                            'stage': 'gains_lookahead',
                            'min_linear_speed': final_linear,
                            'min_angular_speed': final_angular,
                            'p_gain_linear': best_p_lin,
                            'd_gain_linear': best_d_lin,
                            'p_gain_angular': best_p_ang,
                            'd_gain_angular': best_d_ang,
                            'lookahead_distance': la_mm,
                            'latency_comp_s': best_latency_comp,
                            'battery_pct': self.get_battery(),
                            **asdict(metrics),
                        }
                    )
                    abort_tag = f' | ABORT={metrics.abort_reason}' if metrics.aborted else ''
                    self.get_logger().info(
                        f'  -> score={metrics.score:.1f} | rmse_pos={metrics.rmse_pos_mm:.1f}mm | '
                        f'rmse_yaw={metrics.rmse_yaw_deg:.1f}deg | '
                        f'stall=({metrics.stall_ratio_lin * 100:.0f}%,{metrics.stall_ratio_ang * 100:.0f}%){abort_tag}'
                    )
                if la_rows:
                    la_rows.sort(key=lambda item: item[1].score)
                    best_lookahead = la_rows[0][0]
                    self.get_logger().info(
                        f'>>> Melhor D3: lookahead_distance={best_lookahead:.0f} mm '
                        f'(score={la_rows[0][1].score:.1f})'
                    )

        recommended: dict[str, float] = {
            'min_linear_speed': final_linear,
            'min_angular_speed': final_angular,
        }
        if ran_gains:
            recommended['p_gain_linear'] = best_p_lin
            recommended['d_gain_linear'] = best_d_lin
            recommended['p_gain_angular'] = best_p_ang
            recommended['d_gain_angular'] = best_d_ang
            recommended['lookahead_distance'] = best_lookahead
            recommended['latency_comp_s'] = best_latency_comp
        results['recommended'] = recommended

        candidate_full_params = dict(prev_params)
        candidate_full_params.update(recommended)

        final_val: dict[str, Any] | None = None
        if (self.run_validation or self.save_if_better) and rclpy.ok():
            final_val = self.run_validation_suite(
                'nova_calibracao', candidate_full_params, box, save_plots=True
            )
            results['final_validation'] = final_val

        saved_to_match_config = False
        save_reason = 'auto-save desativado'
        if (self.save_if_better or self.force_save) and self.match_config_path:
            if self.force_save:
                saved_to_match_config = update_motion_params_in_match_config(
                    self.match_config_path, recommended
                )
                save_reason = 'gravado (force_save=true)' if saved_to_match_config else 'erro ao gravar arquivo'
            elif baseline_val is not None and final_val is not None:
                if final_val['combined_score'] < baseline_val['combined_score']:
                    saved_to_match_config = update_motion_params_in_match_config(
                        self.match_config_path, recommended
                    )
                    save_reason = (
                        f"melhorou score ({baseline_val['combined_score']:.1f} -> "
                        f"{final_val['combined_score']:.1f})"
                    )
                else:
                    save_reason = (
                        f"NÃO gravado: nova calibração ({final_val['combined_score']:.1f}) não superou "
                        f"o baseline anterior ({baseline_val['combined_score']:.1f})"
                    )
            else:
                saved_to_match_config = update_motion_params_in_match_config(
                    self.match_config_path, recommended
                )
                save_reason = 'gravado sem baseline'
        elif self.save_if_better and not self.match_config_path:
            save_reason = 'match_config.yaml não encontrado'

        results['saved_to_match_config'] = saved_to_match_config
        results['save_reason'] = save_reason
        self._save_and_print_summary(results)
        self.pause_halted(0.5)
        return results

    def _save_and_print_summary(self, results: dict[str, Any]) -> None:
        os.makedirs(self.results_dir, exist_ok=True)
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        json_path = os.path.join(self.results_dir, f'autotune_robo_{self.robot_id}_{stamp}.json')
        csv_path = os.path.join(self.results_dir, f'autotune_robo_{self.robot_id}_{stamp}.csv')

        with open(json_path, 'w', encoding='utf-8') as f:
            json.dump(results, f, indent=2)

        trials = results.get('trials', [])
        if trials:
            fieldnames: list[str] = []
            for row in trials:
                for key in row.keys():
                    if key not in fieldnames:
                        fieldnames.append(key)
            with open(csv_path, 'w', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames)
                writer.writeheader()
                writer.writerows(trials)

        rec = results.get('recommended', {})
        print('\n' + '=' * 72)
        area_summary = (
            'quadra toda'
            if is_full_field_mode(self._resolved_half_side)
            else f'meia quadra: {self._resolved_half_side}'
        )
        print(f'  RESULTADO AUTO-TUNE (robô {self.robot_id} | {area_summary})')
        print('=' * 72)
        print(f"  min_linear_speed:   {rec.get('min_linear_speed', 0.0):.3f}   # m/s")
        print(f"  min_angular_speed:  {rec.get('min_angular_speed', 0.0):.3f}   # rad/s")
        if 'p_gain_linear' in rec:
            print(f"  p_gain_linear:      {rec['p_gain_linear']:.2f}")
            print(f"  d_gain_linear:      {rec.get('d_gain_linear', 0.0):.2f}")
            print(f"  p_gain_angular:     {rec['p_gain_angular']:.2f}")
            print(f"  d_gain_angular:     {rec['d_gain_angular']:.2f}")
            print(f"  lookahead_distance: {rec['lookahead_distance']:.1f}   # mm")
            print(f"  latency_comp_s:     {rec.get('latency_comp_s', 0.045):.3f}   # s")
        print('-' * 72)
        print('  Cole na seção /** -> ros__parameters de match_config.yaml:')
        print(f"    min_linear_speed: {rec.get('min_linear_speed', 0.0):.3f}")
        print(f"    min_angular_speed: {rec.get('min_angular_speed', 0.0):.3f}")
        if 'p_gain_linear' in rec:
            print(f"    p_gain_linear: {rec['p_gain_linear']:.2f}")
            print(f"    d_gain_linear: {rec.get('d_gain_linear', 0.0):.2f}")
            print(f"    p_gain_angular: {rec['p_gain_angular']:.2f}")
            print(f"    d_gain_angular: {rec['d_gain_angular']:.2f}")
            print(f"    lookahead_distance: {rec['lookahead_distance']:.1f}")
            print(f"    latency_comp_s: {rec.get('latency_comp_s', 0.045):.3f}")
        print('-' * 72)
        base_val = results.get('baseline_validation')
        fin_val = results.get('final_validation')
        if base_val is not None:
            print(f"  Baseline anterior (linha+círculo): score={base_val['combined_score']:.1f}")
        if fin_val is not None:
            print(f"  Nova calibração   (linha+círculo): score={fin_val['combined_score']:.1f}")
            for kind, png in fin_val.get('plots', {}).items():
                print(f'  Gráfico ({kind}): {png}')
        print(
            f"  match_config.yaml: {'ATUALIZADO' if results.get('saved_to_match_config') else 'mantido'} "
            f"({results.get('save_reason', '')})"
        )
        if results.get('match_config_path'):
            print(f"  Arquivo config:    {results['match_config_path']}")
        print('-' * 72)
        print(f'  JSON salvo em: {json_path}')
        if trials:
            print(f'  CSV salvo em:  {csv_path}')
        print('=' * 72 + '\n')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MotionAutotuneNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        node.run_suite()
    except KeyboardInterrupt:
        node.get_logger().info('Interrompido pelo usuário — parando robô (HALT).')
        node.pause_halted(0.4)
    finally:
        try:
            node.send_halt()
        except Exception:
            pass
        executor.shutdown()
        spin_thread.join(timeout=1.5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
