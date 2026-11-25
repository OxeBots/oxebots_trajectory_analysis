"""Launch description for automated half-field motion-limit auto-tuning."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _to_bool(val: str) -> bool:
    return val.strip().lower() in ('true', '1', 'yes')


def _launch_setup(context, *args, **kwargs) -> list[Node]:
    bringup_pkg_share = get_package_share_directory('oxebots_bringup')
    default_config_file = os.path.join(bringup_pkg_share, 'config', 'match_config.yaml')

    robot_id = int(LaunchConfiguration('robot_id').perform(context))
    radio_id_raw = LaunchConfiguration('radio_robot_id').perform(context).strip()
    radio_robot_id = int(radio_id_raw) if radio_id_raw else robot_id
    id_bridge = (radio_robot_id != robot_id)
    is_yellow_team = _to_bool(LaunchConfiguration('is_yellow_team').perform(context))
    invert_sides = _to_bool(LaunchConfiguration('invert_sides').perform(context))
    half_side = LaunchConfiguration('half_side').perform(context).strip()
    target = LaunchConfiguration('target').perform(context).strip().lower()
    standalone = _to_bool(LaunchConfiguration('standalone').perform(context))
    launch_follower = _to_bool(LaunchConfiguration('launch_follower').perform(context))
    stage = LaunchConfiguration('stage').perform(context).strip()
    max_linear_speed = float(LaunchConfiguration('max_linear_speed').perform(context))
    max_angular_speed = float(LaunchConfiguration('max_angular_speed').perform(context))
    linear_candidates = LaunchConfiguration('linear_candidates').perform(context).strip()
    angular_candidates = LaunchConfiguration('angular_candidates').perform(context).strip()
    fixed_min_linear = float(LaunchConfiguration('fixed_min_linear').perform(context))
    fixed_min_angular = float(LaunchConfiguration('fixed_min_angular').perform(context))
    center_x_raw = LaunchConfiguration('center_x').perform(context).strip()
    center_y_raw = LaunchConfiguration('center_y').perform(context).strip()
    max_abs_x = float(LaunchConfiguration('max_abs_x').perform(context))
    max_abs_y = float(LaunchConfiguration('max_abs_y').perform(context))
    run_fw_calibrate_raw = LaunchConfiguration('run_fw_calibrate').perform(context).strip().lower()
    run_fw_calibrate = (
        (stage == 'calibrate') if run_fw_calibrate_raw in ('', 'auto') else _to_bool(run_fw_calibrate_raw)
    )
    fw_calib_min_wait_s = float(LaunchConfiguration('fw_calib_min_wait_s').perform(context))
    fw_calib_timeout_s = float(LaunchConfiguration('fw_calib_timeout_s').perform(context))
    save_if_better_raw = LaunchConfiguration('save_if_better').perform(context).strip().lower()
    save_if_better = (
        (stage == 'calibrate') if save_if_better_raw in ('', 'auto') else _to_bool(save_if_better_raw)
    )
    force_save = _to_bool(LaunchConfiguration('force_save').perform(context))
    run_validation_raw = LaunchConfiguration('run_validation').perform(context).strip().lower()
    run_validation = (
        (stage == 'calibrate') if run_validation_raw in ('', 'auto') else _to_bool(run_validation_raw)
    )
    match_config_path = LaunchConfiguration('match_config_path').perform(context).strip()

    nodes: list[Node] = []

    if standalone:
        nodes.append(
            Node(
                package='ssl_ros_bridge',
                executable='vision_bridge_node',
                name='ssl_vision_bridge',
                parameters=[default_config_file],
                output='screen',
            )
        )
        nodes.append(
            Node(
                package='oxebots_observers',
                executable='game_observer_node',
                name='game_observer_node',
                parameters=[
                    default_config_file,
                    {'is_yellow_team': is_yellow_team, 'invert_sides': invert_sides},
                ],
                output='screen',
            )
        )
        nodes.append(
            Node(
                package='oxebots_prediction',
                executable='kalman_filter_node',
                name='kalman_filter_node',
                parameters=[default_config_file],
                output='screen',
            )
        )
        if target in ('sim', 'simulation', 'grsim'):
            nodes.append(
                Node(
                    package='oxebots_comms',
                    executable='grSim_controller_node',
                    name='grSim_controller_node',
                    parameters=[default_config_file, {'is_yellow_team': is_yellow_team}],
                    output='screen',
                )
            )
        else:
            nrf_remaps = [('game_data', '/autotune/game_data_radio')] if id_bridge else []
            nodes.append(
                Node(
                    package='oxebots_comms',
                    executable='nrf24_bridge_node',
                    name='nrf24_hardware_bridge',
                    parameters=[
                        default_config_file,
                        {'is_yellow_team': is_yellow_team, 'command_mode': 'velocity'},
                    ],
                    remappings=nrf_remaps,
                    output='screen',
                )
            )

    if launch_follower and stage != 'check':
        follower_remaps = [('/robot_commands', '/autotune/robot_commands_vision')] if id_bridge else []
        nodes.append(
            Node(
                package='oxebots_strategy',
                executable='movement_calculation_node',
                name=f'path_follower_node_{robot_id}',
                parameters=[
                    default_config_file,
                    {
                        'robot_id': robot_id,
                        'is_yellow_team': is_yellow_team,
                        'invert_sides': invert_sides,
                        'max_linear_speed': max_linear_speed,
                        'max_angular_speed': max_angular_speed,
                        'min_linear_speed': 0.0,
                        'min_angular_speed': 0.0,
                        'path_renews_watchdog': False,
                    },
                ],
                remappings=follower_remaps,
                output='screen',
            )
        )

    autotune_params: dict[str, object] = {
        'robot_id': robot_id,
        'radio_robot_id': radio_robot_id,
        'half_side': half_side,
        'stage': stage,
        'linear_candidates': linear_candidates,
        'angular_candidates': angular_candidates,
        'fixed_min_linear': fixed_min_linear,
        'fixed_min_angular': fixed_min_angular,
        'max_abs_x': max_abs_x,
        'max_abs_y': max_abs_y,
        'run_fw_calibrate': run_fw_calibrate,
        'fw_calib_min_wait_s': fw_calib_min_wait_s,
        'fw_calib_timeout_s': fw_calib_timeout_s,
        'save_if_better': save_if_better,
        'force_save': force_save,
        'run_validation': run_validation,
        'match_config_path': match_config_path,
    }
    if center_x_raw:
        autotune_params['center_x'] = float(center_x_raw)
    if center_y_raw:
        autotune_params['center_y'] = float(center_y_raw)

    nodes.append(
        Node(
            package='oxebots_trajectory_analysis',
            executable='motion_autotune_node',
            name='motion_autotune_node',
            parameters=[autotune_params],
            output='screen',
        )
    )

    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='0', description='ID do robô na VISÃO.'),
        DeclareLaunchArgument(
            'radio_robot_id',
            default_value='',
            description='Opcional: ID do robô no RÁDIO nRF24 se diferir do ID na visão (vazio = igual a robot_id).',
        ),
        DeclareLaunchArgument(
            'is_yellow_team',
            default_value='false',
            description='Cor do robô na visão (false=azul, true=amarelo).',
        ),
        DeclareLaunchArgument(
            'invert_sides',
            default_value='false',
            description='Inverte lados do campo no game_observer/follower.',
        ),
        DeclareLaunchArgument(
            'half_side',
            default_value='auto',
            description="Meia quadra disponível: 'auto' (detecta pela visão), 'positive' (+X) ou 'negative' (-X).",
        ),
        DeclareLaunchArgument(
            'target',
            default_value='real',
            description="Destino: 'real' (rádio nRF24) ou 'sim' (grSim).",
        ),
        DeclareLaunchArgument(
            'standalone',
            default_value='true',
            description='Se true, sobe visão + game_observer + rádio/grSim automaticamente (sem GC).',
        ),
        DeclareLaunchArgument(
            'launch_follower',
            default_value='true',
            description='Se true, sobe movement_calculation_node para robot_id.',
        ),
        DeclareLaunchArgument(
            'stage',
            default_value='calibrate',
            description="Etapa: 'calibrate' (rotina completa: centro -> fw calibrate -> software -> compara/salva -> valida linha+circulo), 'all', 'full', 'linear', 'angular', 'compound', 'gains' ou 'check'.",
        ),
        DeclareLaunchArgument(
            'max_linear_speed',
            default_value='1.0',
            description='Velocidade linear máxima durante o auto-tune (m/s).',
        ),
        DeclareLaunchArgument(
            'max_angular_speed',
            default_value='3.0',
            description='Velocidade angular máxima durante o auto-tune (rad/s).',
        ),
        DeclareLaunchArgument(
            'linear_candidates',
            default_value='0.0,0.18,0.25,0.32,0.38,0.45',
            description='Lista CSV de min_linear_speed (m/s) para a Etapa A.',
        ),
        DeclareLaunchArgument(
            'angular_candidates',
            default_value='0.0,0.8,1.4,2.0,2.4,2.8',
            description='Lista CSV de min_angular_speed (rad/s) para a Etapa B.',
        ),
        DeclareLaunchArgument(
            'fixed_min_linear',
            default_value='-1.0',
            description='Se >= 0, fixa min_linear_speed ao rodar stage:=angular ou compound.',
        ),
        DeclareLaunchArgument(
            'fixed_min_angular',
            default_value='-1.0',
            description='Se >= 0, fixa min_angular_speed ao rodar stage:=compound.',
        ),
        DeclareLaunchArgument(
            'center_x',
            default_value='',
            description='Opcional: centro X (m) explícito da área de teste.',
        ),
        DeclareLaunchArgument(
            'center_y',
            default_value='',
            description='Opcional: centro Y (m) explícito da área de teste.',
        ),
        DeclareLaunchArgument(
            'max_abs_x',
            default_value='1.45',
            description='Limite externo de |X| (m) visível pela câmera na meia quadra (0 = usa geometria completa).',
        ),
        DeclareLaunchArgument(
            'max_abs_y',
            default_value='1.15',
            description='Limite externo de |Y| (m) visível pela câmera na meia quadra (0 = usa geometria completa).',
        ),
        DeclareLaunchArgument(
            'run_fw_calibrate',
            default_value='auto',
            description="Se true (ou 'auto' em stage:=calibrate), move ao centro da meia quadra e envia calibrate <id> ao firmware.",
        ),
        DeclareLaunchArgument(
            'fw_calib_min_wait_s',
            default_value='25.0',
            description='Tempo mínimo (s) de espera após disparar calibração de firmware antes de detectar parada.',
        ),
        DeclareLaunchArgument(
            'fw_calib_timeout_s',
            default_value='240.0',
            description='Tempo máximo (s) aguardando o fim da calibração de firmware.',
        ),
        DeclareLaunchArgument(
            'save_if_better',
            default_value='auto',
            description="Se true (ou 'auto' em stage:=calibrate), grava no match_config.yaml apenas se melhorar o baseline.",
        ),
        DeclareLaunchArgument(
            'force_save',
            default_value='false',
            description='Se true, grava os novos parâmetros no match_config.yaml mesmo sem bater o baseline.',
        ),
        DeclareLaunchArgument(
            'run_validation',
            default_value='auto',
            description="Se true (ou 'auto' em stage:=calibrate), executa validação final em linha + círculo e salva gráficos PNG.",
        ),
        DeclareLaunchArgument(
            'match_config_path',
            default_value='',
            description='Caminho explícito para match_config.yaml (vazio = auto-detecta src/oxebots_bringup/config/match_config.yaml).',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
