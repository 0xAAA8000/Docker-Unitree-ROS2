"""Nav2 を起動する. パラメータは robot_config (common.yaml の nodes.nav2 + robots/<robot>.yaml) から作る.

  ros2 launch robot_navigation navigation.launch.py               # 実機 (ロボットは $ROBOT_NAME か rc_car)
  ros2 launch robot_navigation navigation.launch.py robot:=sim    # Gazebo
  ros2 launch robot_navigation navigation.launch.py calibration_file:=$HOME/drive_calib/<日時>/summary.yaml

  * Nav2 のパラメータは起動のたびに一時ファイル (/tmp/nav2_params_<robot>_*.yaml) に書き出して渡す.
    中身は `ros2 run robot_config show nav2 --robot <robot>` でも見られる
  * use_sim_time, /cmd_vel の行き先 (cmd_vel_topic), aft_mapped -> base_link の静的 TF を出すか
    (navigation.publish_base_tf) もロボットの設定から決まる
  * navigation.collision_monitor が true なら Nav2 の衝突監視を足す. velocity_smoother の出力を /cmd_vel_raw に
    付け替え, collision_monitor がそれを受けて (障害物が近ければ速度を落として) /cmd_vel に出す
  * navigation.backtrack が true なら, 通ってきた道を戻る後退 (backtrack. BT の回復動作から呼ぶ) を起動する
  * calibration_file (calibrate_drive の summary.yaml) を渡すと, その舵角の上限とホイールベースから
    経路計画の最小旋回半径を決める (cmd_vel_converter が舵角を止めるところと同じ). 空ならロボットの設定の舵角の上限
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

from robot_config.launch_helpers import config_of, robot_argument


def _setup(context):
    cfg = config_of(context)
    nav = cfg.node('navigation')
    use_sim_time = 'true' if nav.get('use_sim_time') else 'false'
    cmd_vel_topic = nav.get('cmd_vel_topic', '/cmd_vel')

    bt_xml = os.path.join(get_package_share_directory('robot_navigation'),
                          'behavior_trees', 'navigate_keep_path.xml')
    calibration_file = LaunchConfiguration('calibration_file').perform(context)
    if calibration_file and not os.path.isfile(os.path.expanduser(calibration_file)):
        print(f'[navigation] キャリブレーションの結果 {calibration_file} が無いので, ロボットの設定の舵角の上限を使う')
        calibration_file = ''
    turning = cfg.turning(calibration_file or None)
    if turning:
        print(f"[navigation] 最小旋回半径 {turning['planner_radius']:.3f} m "
              f"(舵角の上限 {turning['max_steer_deg']:.1f} deg, ホイールベース {turning['wheelbase']:.3f} m, "
              f"x {turning['margin']:g}. {turning['source']})")
    params_file = cfg.write_nav2_params(bt_xml, calibration_file or None)

    actions = []
    if nav.get('publish_base_tf'):
        # aft_mapped (LiDAR) -> base_link. 実機では lidar_bridge の real.launch.py が出すので出さない
        t, rpy = cfg.inverse_mount_tf()
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='aft_mapping_to_base_link_publisher',
            arguments=['--x', f'{t[0]:.6f}', '--y', f'{t[1]:.6f}', '--z', f'{t[2]:.6f}',
                       '--roll', f'{rpy[0]:.6f}', '--pitch', f'{rpy[1]:.6f}', '--yaw', f'{rpy[2]:.6f}',
                       '--frame-id', 'aft_mapped', '--child-frame-id', 'base_link'],
            parameters=[{'use_sim_time': nav.get('use_sim_time', False)}],
        ))

    if nav.get('backtrack', True):
        backtrack = cfg.node('backtrack')
        if turning:
            backtrack['max_curvature'] = round(1.0 / turning['radius'], 4)   # キャリブレーションの舵角の上限
        min_bwd = cfg.node('cmd_vel_converter').get('min_backward_throttle', 0.0)
        print(f"[navigation] 通ってきた道を戻る後退: {backtrack['speed']:g} m/s "
              + (f'(後退の最低スロットル {min_bwd:g} で動く)' if min_bwd else
                 '(後退の最低スロットルが 0 なので fallback_speed)'))
        actions.append(Node(
            package='robot_navigation',
            executable='backtrack',
            name='backtrack',
            output='screen',
            parameters=[backtrack],
        ))

    monitor = bool(nav.get('collision_monitor'))
    if monitor:
        try:
            get_package_share_directory('nav2_collision_monitor')
        except PackageNotFoundError:
            print('[navigation] nav2_collision_monitor が入っていないので衝突監視なしで起動する '
                  '(sudo apt install ros-humble-nav2-collision-monitor)')
            monitor = False
    if monitor:
        cm = cfg.node('collision_monitor')
        actions.append(Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=[cm],
        ))
        actions.append(Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_collision_monitor',
            output='screen',
            parameters=[{'use_sim_time': nav.get('use_sim_time', False),
                         'autostart': True,
                         'node_names': ['collision_monitor']}],
        ))

    group = []
    if monitor:
        # velocity_smoother の出力 (cmd_vel_smoothed -> cmd_vel) を collision_monitor の入力に付け替える.
        # SetRemap は Nav2 の launch の付け替えより先に効く
        group.append(SetRemap(src='/cmd_vel_smoothed', dst=cm['cmd_vel_in_topic']))
    # /cmd_vel の付け替え. 実機 (cmd_vel_topic == /cmd_vel) では付け替えない。/cmd_vel -> /cmd_vel の付け替えは
    # Nav2 自身の付け替え (cmd_vel -> cmd_vel_nav) より優先されるため, velocity_smoother が
    # /cmd_vel を読んで /cmd_vel に書くループになり, 動き出さない・止まらない原因になる
    if cmd_vel_topic != '/cmd_vel':
        group.append(SetRemap(src='/cmd_vel', dst=cmd_vel_topic))
    group.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': 'true' if nav.get('autostart', True) else 'false',
        }.items(),
    ))
    actions.append(GroupAction(actions=group))
    return actions


def generate_launch_description():
    return LaunchDescription([
        robot_argument(),
        DeclareLaunchArgument('calibration_file', default_value='',
                              description='calibrate_drive の summary.yaml (舵角の上限から最小旋回半径を決める. 空ならロボットの設定)'),
        OpaqueFunction(function=_setup),
    ])
