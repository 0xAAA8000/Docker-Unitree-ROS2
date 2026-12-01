"""設定の一元管理: config/common.yaml と config/robots/<ロボット>.yaml を読み, 各ノードのパラメータを作る.

ファイル
  common.yaml          ロボットに依らない設定. nodes: <ノード>: {パラメータ}
  robots/<名前>.yaml   ロボットごとの設定
                         robot: ロボットの事実 (寸法, LiDAR の取付, 地面の高さ, ポートなど)
                         nodes: このロボットだけの上書き (書き方は common.yaml と同じ)
  キャリブレーションの結果 (calibrate_drive の summary.yaml) はここに含めない. 起動時に別に渡す.
  (渡されたら, 舵角の上限とホイールベースから Nav2 の最小旋回半径を計算し直す. turning())

各ノードに渡す値 (後のものほど優先)
  1. common.yaml の nodes.<ノード>
  2. robot: の事実から計算した値 (derive(). 例: 自車体の箱, Nav2 の footprint, 後輪軸から LiDAR まで)
  3. robots/<名前>.yaml の nodes.<ノード>

ロボットの選び方: launch 引数 robot:=<名前> > 環境変数 ROBOT_NAME > rc_car
実際に渡る値は `ros2 run robot_config show [ノード...] [--robot <名前>]` で見られる.
"""
import copy
import math
import os
import tempfile

import yaml

DEFAULT_ROBOT = 'rc_car'


def default_robot():
    return os.environ.get('ROBOT_NAME') or DEFAULT_ROBOT


def config_dir():
    """インストール先 (share/robot_config/config). 見つからなければソースの config."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('robot_config'), 'config')
        if os.path.isdir(path):
            return path
    except Exception:   # noqa: BLE001 (ament が無いときやパッケージ外から使うとき)
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'config')


def robots():
    """選べるロボットの名前."""
    d = os.path.join(config_dir(), 'robots')
    return sorted(f[:-5] for f in os.listdir(d) if f.endswith('.yaml'))


def merge(base, over):
    """辞書を深く重ねる (over が優先). リストや値は置き換え."""
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def _read(path):
    with open(path) as f:
        return yaml.safe_load(f) or {}


def footprint_string(points):
    """[[x, y], ...] -> Nav2 の footprint の文字列."""
    return '[' + ', '.join(f'[{float(x):g}, {float(y):g}]' for x, y in points) + ']'


def rotation_rpy(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll) (ROS / static_transform_publisher と同じ順)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


class Config:
    """1 台のロボットの設定."""

    def __init__(self, robot=None):
        self.name = robot or default_robot()
        d = config_dir()
        path = os.path.join(d, 'robots', f'{self.name}.yaml')
        if not os.path.isfile(path):
            raise FileNotFoundError(
                f'ロボット {self.name!r} の設定 {path} が無い (選べるもの: {", ".join(robots())})')
        self.common = _read(os.path.join(d, 'common.yaml'))
        self.robot_file = _read(path)
        self.robot = self.robot_file.get('robot') or {}

    # ---------- ロボットの事実 ----------
    @property
    def sim(self):
        return bool(self.robot.get('sim', False))

    @property
    def lidar(self):
        return self.robot['lidar']

    @property
    def mount(self):
        """base_link から見た LiDAR の取付 {x, y, z, roll_deg, pitch_deg, yaw_deg}."""
        m = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'roll_deg': 0.0, 'pitch_deg': 0.0, 'yaw_deg': 0.0}
        m.update(self.lidar.get('mount') or {})
        return m

    def mount_tf(self):
        """base_link -> LiDAR の (平行移動 [x, y, z], 姿勢 [roll, pitch, yaw] [rad])."""
        m = self.mount
        return ([m['x'], m['y'], m['z']],
                [math.radians(m[f'{k}_deg']) for k in ('roll', 'pitch', 'yaw')])

    def inverse_mount_tf(self):
        """LiDAR -> base_link (aft_mapped -> base_link の静的 TF)."""
        t, rpy = self.mount_tf()
        r = rotation_rpy(*rpy)
        rt = [[r[j][i] for j in range(3)] for i in range(3)]                  # 転置 = 逆回転
        t_inv = [-sum(rt[i][j] * t[j] for j in range(3)) for i in range(3)]
        pitch = math.asin(max(-1.0, min(1.0, -rt[2][0])))
        roll = math.atan2(rt[2][1], rt[2][2])
        yaw = math.atan2(rt[1][0], rt[0][0])
        clean = [0.0 if abs(v) < 1e-12 else v for v in t_inv]   # -0.0 を 0.0 に
        return clean, [0.0 if abs(v) < 1e-12 else v for v in (roll, pitch, yaw)]

    @property
    def body(self):
        return self.robot['body']

    # ---------- 旋回 ----------
    def turning(self, calibration_file=None):
        """最小旋回半径 (後輪軸の中心) と, その元にした値.

        舵角の上限: キャリブレーションの結果 (左右の大きい方まで切ったときの舵角の小さい方. cmd_vel_converter と同じ)
                    > nodes.cmd_vel_converter.max_steer_deg > robot.body.max_steer_deg
        ホイールベース: キャリブレーションの結果 > robot.body.wheelbase
        経路計画には navigation.turning_radius_margin 倍して渡す (舵を切り終えるまでの遅れや滑りの分).
        """
        body = self.body
        wheelbase = float(body['wheelbase'])
        steer = self._raw('cmd_vel_converter').get('max_steer_deg', body.get('max_steer_deg'))
        source = 'ロボットの設定'
        if calibration_file:
            calib = load_calibration_steering(calibration_file)
            if calib.get('max_steer_deg'):
                steer, source = calib['max_steer_deg'], f'キャリブレーション ({calibration_file})'
            wheelbase = calib.get('wheelbase', wheelbase)
        if not steer or steer <= 0 or steer >= 90:
            return None
        radius = wheelbase / math.tan(math.radians(float(steer)))
        margin = float(self._raw('navigation').get('turning_radius_margin', 1.0))
        return {'max_steer_deg': float(steer), 'wheelbase': wheelbase, 'radius': radius,
                'margin': margin, 'planner_radius': round(radius * margin, 3), 'source': source}

    # ---------- 事実から計算する値 ----------
    def derived(self, calibration_file=None):
        """ノードごとの, robot: の事実 (と, あればキャリブレーションの結果) から計算した値."""
        m, body = self.mount, self.body
        sim_time = {'use_sim_time': self.sim}
        mount = {f'lidar_{k}': float(v) for k, v in m.items()}
        self_box = {'self_box_min': [float(v) for v in body['self_box_min']],
                    'self_box_max': [float(v) for v in body['self_box_max']]}
        ground = {'ground_z': float(body['ground_z'])}
        arduino = self.robot.get('arduino_port', '/dev/ttyACM0')
        cmd_vel = self.robot.get('cmd_vel_topic', '/cmd_vel')
        wheelbase = float(body['wheelbase'])
        rear_axle_x = float(body.get('rear_axle_x', -wheelbase / 2.0))
        footprint = footprint_string(body['footprint'])

        bridge = self._raw('lidar_bridge')
        launcher = self._raw('launcher')
        detector = merge(self._raw('obstacle_detector'), ground)
        d = {
            'lidar_bridge': dict(sim_time, **mount, **self_box),
            'obstacle_detector': dict(sim_time, **mount, **self_box, **ground),
            'stationary_detector': dict(sim_time, imu_topic=bridge.get('imu_out', '/imu'),
                                        cmd_vel_topic=cmd_vel),
            'point_lio': {
                'use_sim_time': self.sim,
                'common': {'lid_topic': bridge.get('cloud_out', '/lidar'),
                           'imu_topic': bridge.get('imu_out', '/imu')},
            },
            'unitree_lidar_l1': {'port': self.lidar.get('port', '/dev/ttyUSB0')},
            'unitree_lidar_l2': {
                'connection': self.lidar.get('l2_connection', 'ethernet'),
                'serial_port': self.lidar.get('port', '/dev/ttyACM0'),
                'lidar_ip': self.lidar.get('l2_lidar_ip', '192.168.1.62'),
                'local_ip': self.lidar.get('l2_local_ip', '192.168.1.2'),
            },
            'robot_map': dict(sim_time, **ground,
                              obstacle_min_height=detector.get('obstacle_min_height'),
                              obstacle_max_height=detector.get('obstacle_max_height'),
                              # ボクセルは Point-LIO の地図の粗さに合わせる. 保存先は launcher と同じ
                              voxel_size=float(self._raw('point_lio').get('filter_size_map', 0.1)),
                              save_dir=launcher.get('map_dir', '~/robot_maps'),
                              labeled_topic=detector.get('labeled_out', '/lidar_labeled')),
            'cmd_vel_converter': dict(sim_time, port=arduino, cmd_vel_topic=cmd_vel,
                                      wheelbase=wheelbase),
            # 3D 表示のボクセルは robot_map と同じ大きさ・トピック
            'robot_goal_web': dict(sim_time, **ground,
                                   voxel_size=float(self._raw('point_lio').get('filter_size_map', 0.1)),
                                   voxel_topic=self._raw('robot_map').get('voxel_topic', '/voxel_map')),
            'launcher': {},
            'calib_web': {
                'port': launcher.get('mode_port', 8081),
                'calib_dir': launcher.get('calib_dir', '~/drive_calib'),
                'arduino_port': arduino,
                'wheelbase': wheelbase,
                'lidar_x': round(m['x'] - rear_axle_x, 6),   # 後輪軸から LiDAR まで
            },
            'navigation': {
                'use_sim_time': self.sim,
                'cmd_vel_topic': cmd_vel,
            },
            'filter_invalid_points': dict(sim_time, **self._lidar_frame_box()),
            'collision_monitor': {'use_sim_time': self.sim},
            'backtrack': self._backtrack_derived(),
            'nav2': self._nav2_derived(footprint, self.turning(calibration_file)),
        }
        return d

    def _backtrack_derived(self):
        """後退の速度と曲がり具合の上限. 速度は後退の最低スロットルで動かすので小さく,
        最低スロットルが 0 なら (小さい速度では動かないので) fallback_speed."""
        raw = self._raw('backtrack')
        out = {'use_sim_time': self.sim}
        if not float(self._raw('cmd_vel_converter').get('min_backward_throttle', 0.0) or 0.0):
            out['speed'] = float(raw.get('fallback_speed', 0.3))
        turning = self.turning()
        if turning:
            out['max_curvature'] = round(1.0 / turning['radius'], 4)
        cmd_vel = self.robot.get('cmd_vel_topic', '/cmd_vel')
        if cmd_vel != '/cmd_vel':
            # sim: Nav2 の /cmd_vel を Gazebo の制御器に付け替えていて velocity_smoother を通らないので, 直接出す
            out['cmd_vel_topic'] = cmd_vel
        return out

    def _lidar_frame_box(self):
        """自車体の箱を LiDAR 座標に直したもの (LiDAR が傾いていないときだけ正しい. sim 用)."""
        t, rpy = self.mount_tf()
        if any(abs(a) > 1e-9 for a in rpy):
            return {}
        lo = [float(v) - t[i] for i, v in enumerate(self.body['self_box_min'])]
        hi = [float(v) - t[i] for i, v in enumerate(self.body['self_box_max'])]
        return {'self_box_min': [round(v, 6) for v in lo], 'self_box_max': [round(v, 6) for v in hi]}

    def _nav2_derived(self, footprint, turning):
        out = {}
        for costmap in ('local_costmap', 'global_costmap'):
            out[costmap] = {costmap: {'ros__parameters': {'footprint': footprint,
                                                           'use_sim_time': self.sim}}}
        for server in ('controller_server', 'planner_server', 'bt_navigator', 'behavior_server',
                       'velocity_smoother'):
            out[server] = {'ros__parameters': {'use_sim_time': self.sim}}
        if turning:
            r = turning['planner_radius']
            # 経路計画 (Smac Hybrid-A*) はこの半径より急に曲がる経路を作らない
            out['planner_server']['ros__parameters']['GridBased'] = {'minimum_turning_radius': r}
            # RPP はこの半径より急なカーブで減速する. 曲がりきれる半径より少し大きくして, 急カーブの手前で遅くする
            out['controller_server']['ros__parameters']['FollowPath'] = {
                'regulated_linear_scaling_min_radius': round(r * 1.2, 3)}
        return out

    # ---------- ノードに渡す値 ----------
    def _raw(self, node):
        """common と robot の nodes だけを重ねたもの (計算した値を含まない)."""
        return merge((self.common.get('nodes') or {}).get(node) or {},
                     (self.robot_file.get('nodes') or {}).get(node) or {})

    def node(self, node, calibration_file=None):
        """ノード (または launch の設定のまとまり) に渡すパラメータ."""
        common = (self.common.get('nodes') or {}).get(node) or {}
        robot = (self.robot_file.get('nodes') or {}).get(node) or {}
        return merge(merge(common, self.derived(calibration_file).get(node) or {}), robot)

    def node_names(self):
        names = set((self.common.get('nodes') or {}).keys())
        names |= set((self.robot_file.get('nodes') or {}).keys())
        names |= set(self.derived().keys())
        return sorted(names)

    def nav2_params(self, bt_xml=None, calibration_file=None):
        """Nav2 のパラメータの木 (nav2_bringup にそのまま渡せる形).
        calibration_file (summary.yaml) を渡すと, 最小旋回半径をその舵角の上限から計算する."""
        tree = self.node('nav2', calibration_file)
        if bt_xml:
            tree = merge(tree, {'bt_navigator': {'ros__parameters': {
                'default_nav_to_pose_bt_xml': bt_xml}}})
        return tree

    def write_nav2_params(self, bt_xml=None, calibration_file=None):
        """Nav2 のパラメータを一時ファイルに書き出してパスを返す (nav2_bringup は params_file を読むため)."""
        fd, path = tempfile.mkstemp(prefix=f'nav2_params_{self.name}_', suffix='.yaml')
        with os.fdopen(fd, 'w') as f:
            f.write(f'# robot_config ({self.name}) から作った Nav2 のパラメータ. 編集しても次の起動で作り直される\n')
            yaml.safe_dump(self.nav2_params(bt_xml, calibration_file), f, allow_unicode=True, sort_keys=False)
        return path


def load_calibration_steering(path):
    """calibrate_drive の summary.yaml の舵角の上限 [deg] とホイールベース. 無いものは入れない.
    舵角の上限は左右の小さい方 (cmd_vel_converter が舵角をここで止めるのと同じ)."""
    with open(os.path.expanduser(path)) as f:
        data = yaml.safe_load(f) or {}
    out = {}
    if data.get('wheelbase'):
        out['wheelbase'] = float(data['wheelbase'])
    steer = data.get('steering') or {}
    if steer.get('left_max_deg') is not None and steer.get('right_max_deg') is not None:
        out['max_steer_deg'] = min(abs(float(steer['left_max_deg'])), abs(float(steer['right_max_deg'])))
    return out


def load(robot=None):
    return Config(robot)
