"""実機を自動で走らせて、スロットル(PWM)と速度、サーボ角と舵角の対応、止まるときの減速度を計測する.

前提
  * Arduino に firmware/operator/operator.ino が書き込まれている
    (シリアル "<サーボ角> <スロットル>\\n", サーボ 40-130 / スロットル -100..100.
     ブレーキの計測は "<サーボ角> B<強さ>" が使えるファームウェアだけ)
  * Point-LIO (mapping_unilidar_l2.launch.py) が起動していて、
    /aft_mapped_to_init (nav_msgs/Odometry) が出ている
  * 周囲に半径 3 m ほどの空きがある

使い方
  ros2 run robot_operation calibrate_drive --wheelbase 0.26 --lidar-x 0.20
  ros2 run robot_operation calibrate_drive --analyze ~/drive_calib/20261007_120000 \\
      --wheelbase 0.26 --lidar-x 0.20          # 記録済みデータを解析し直すだけ

Ctrl-C で止めると、すぐにスロットル 0・サーボ中央を送る.
"""
import argparse
import csv
import math
import os
import sys
import threading
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from robot_operation.arduino import Arduino, SERVO_MAX, SERVO_MIN, THROTTLE_LIMIT
from robot_operation.calibration_analysis import (
    analyze_run, RAW_FIELDS, SEGMENT_FIELDS, yaw_of_body_x)


class OdomRecorder(Node):
    """オドメトリをすべて記録し, 最新の位置と向きを提供する."""

    def __init__(self, topic):
        super().__init__('drive_calibrator')
        self.samples = []
        self.lock = threading.Lock()
        self.create_subscription(Odometry, topic, self._cb, 10)

    def _cb(self, msg):
        # 区間の開始/終了と揃えるため, 受信時刻 (wall time) で記録する
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        with self.lock:
            self.samples.append((time.time(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def latest(self):
        with self.lock:
            return self.samples[-1] if self.samples else None


class Calibrator:

    def __init__(self, args, node, arduino, out_dir):
        self.a = args
        self.node = node
        self.ard = arduino
        self.out_dir = out_dir
        self.segments = []
        self.last_stop_dist = 0.0
        self.home = None            # 計測の基準の位置と向き (x, y, yaw). 区間ごとにここへ戻る
        self.last_start = None      # 直前の区間の開始時のオドメトリ
        self.last_turned = 0.0      # 直前の区間で回った角度 [rad]

    # ---------------- 基本動作 ----------------
    def wait_odom(self, timeout=10.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            s = self.node.latest()
            if s and time.time() - s[0] < 0.5:
                return s
            time.sleep(0.05)
        raise RuntimeError('オドメトリが来ていません (Point-LIO は起動していますか?)')

    def hold(self, servo, throttle, seconds, brake=0):
        """一定時間, 同じ指令を送り続ける (オドメトリ途絶で停止)."""
        end = time.time() + seconds
        while time.time() < end:
            self.ard.send(servo, throttle, brake=brake)
            self._check_odom_alive()
            time.sleep(1.0 / self.a.rate)

    def _check_odom_alive(self):
        s = self.node.latest()
        if s is None or time.time() - s[0] > self.a.odom_timeout:
            self.ard.stop()
            raise RuntimeError('オドメトリが途絶えたので停止しました')

    # ---------------- 元の位置に戻る ----------------
    def set_home(self):
        s = self.wait_odom()
        self.home = (s[1], s[2], yaw_of_body_x(*s[4:8]))

    def along(self, s=None):
        """基準の向きに沿った, 基準の位置からの距離 [m] (前が正)."""
        s = s or self.node.latest()
        hx, hy, hyaw = self.home
        return (s[1] - hx) * math.cos(hyaw) + (s[2] - hy) * math.sin(hyaw)

    def home_dist(self, s=None):
        s = s or self.node.latest()
        return math.hypot(s[1] - self.home[0], s[2] - self.home[1])

    def halt(self, servo):
        """止まる. ブレーキが使えればかけてから, 惰性で rest [s] 待つ."""
        if self.ard.can_brake:
            self.hold(servo, 0, 0.4, brake=self.a.brake_strength)
        self.hold(servo, 0, self.a.rest)

    def return_arc(self, servo):
        """旋回した区間のあと, 同じサーボ角のまま後退して同じ円弧を戻る (後退でも同じ円を通る)."""
        start, turned = self.last_start, self.last_turned
        if start is None or self.home is None:
            return
        s = self.node.latest()
        if math.hypot(s[1] - start[1], s[2] - start[2]) < self.a.home_tolerance:
            return
        thr = -abs(self.a.steer_throttle)
        prev = yaw_of_body_x(*s[4:8])
        back = 0.0
        t0 = time.time()
        reason = 'yaw'
        while True:
            self.ard.send(servo, thr)
            self._check_odom_alive()
            s = self.node.latest()
            yaw = yaw_of_body_x(*s[4:8])
            back += math.atan2(math.sin(yaw - prev), math.cos(yaw - prev))
            prev = yaw
            if (turned + back) * turned <= 0.0:          # 回った分を戻りきった
                break
            if math.hypot(s[1] - start[1], s[2] - start[2]) < self.a.home_tolerance:
                reason = 'position'
                break
            if time.time() - t0 >= self.a.steer_timeout:
                reason = 'timeout'
                break
            time.sleep(1.0 / self.a.rate)
        self.halt(servo)
        s = self.node.latest()
        print(f'    円弧を戻った: 残り {math.degrees(turned + back):5.1f}deg '
              f'{math.hypot(s[1] - start[1], s[2] - start[2]):4.2f}m ({reason})')

    def go_home(self):
        """ステアリング中央のまま前後に動いて, 基準の位置 (の向きに沿った距離) に戻る."""
        if self.home is None:
            return
        c = self.a.center
        self.ard.send(c, 0)
        time.sleep(self.a.steer_wait)
        for _ in range(4):
            a = self.along()
            if abs(a) < self.a.home_tolerance:
                break
            if abs(a) > self.a.max_distance * 2:
                print(f'    [WARN] 基準から {a:.2f} m 離れすぎているので戻らない')
                return
            thr = -math.copysign(self.a.return_throttle, a)
            t0 = time.time()
            while True:
                self.ard.send(c, thr)
                self._check_odom_alive()
                b = self.along()
                if b * a <= 0.0 or abs(b) < self.a.home_tolerance:
                    break
                if time.time() - t0 >= self.a.return_timeout:
                    print('    [WARN] 時間内に基準の位置に戻れなかった '
                          '(--return-throttle が小さくて動かない?)')
                    break
                time.sleep(1.0 / self.a.rate)
            self.halt(c)
        print(f'    基準の位置へ戻った: 前後 {self.along():+.2f}m '
              f'(位置のずれ {self.home_dist():.2f}m, 向きのずれ '
              f'{math.degrees(self._yaw_error()):+.0f}deg)')

    def _yaw_error(self):
        yaw = yaw_of_body_x(*self.node.latest()[4:8])
        return math.atan2(math.sin(yaw - self.home[2]), math.cos(yaw - self.home[2]))

    # ---------------- 計測の区間 ----------------
    def run_segment(self, kind, servo, throttle, max_time, max_yaw_deg=None,
                    until_home=False):
        """1区間走る. 時間 / 移動距離 / 旋回角のどれかに達したら止める.
        until_home なら, 基準の位置を (向きに沿って) 通り越したところでも止める."""
        if self.a.pause:
            input(f'  [Enter] で開始: {kind} servo={servo} throttle={throttle} ')
        self.ard.send(self.a.center if kind == 'throttle' else servo, 0)
        time.sleep(self.a.steer_wait)           # サーボが切れ終わるのを待つ
        start = self.wait_odom()
        yaw0 = yaw_of_body_x(*start[4:8])
        prev_yaw, turned = yaw0, 0.0
        t0 = time.time()
        reason = 'time'
        while True:
            self.ard.send(servo, throttle)
            self._check_odom_alive()
            s = self.node.latest()
            yaw = yaw_of_body_x(*s[4:8])
            turned += math.atan2(math.sin(yaw - prev_yaw), math.cos(yaw - prev_yaw))
            prev_yaw = yaw
            dist = math.hypot(s[1] - start[1], s[2] - start[2])
            if time.time() - t0 >= max_time:
                break
            if dist >= self.a.max_distance:
                reason = 'distance'
                break
            if max_yaw_deg is not None and abs(math.degrees(turned)) >= max_yaw_deg:
                reason = 'yaw'
                break
            if until_home and self.along(s) * throttle >= 0.0:
                reason = 'home'
                break
            time.sleep(1.0 / self.a.rate)
        t1 = time.time()
        self.ard.stop()
        self.last_start, self.last_turned = start, turned
        seg = {'id': len(self.segments), 'kind': kind, 'servo': servo,
               'throttle': throttle, 't_start': f'{t0:.4f}', 't_end': f'{t1:.4f}',
               'end_reason': reason, 't_decel': '', 'brake': 0}
        self.segments.append(seg)
        print(f'  #{seg["id"]:02d} {kind:8s} servo={servo:3d} throttle={throttle:4d} '
              f'{t1 - t0:5.1f}s dist={dist:4.2f}m yaw={math.degrees(turned):6.1f}deg '
              f'({reason})')
        self.halt(servo)   # 完全に止まるまで待つ
        return seg

    def recent_motion(self, window):
        """最近 window [s] の移動距離 [m] (止まったかの判定)."""
        with self.node.lock:
            s = self.node.samples
            last = s[-1]
            i = len(s) - 1
            while i > 0 and last[0] - s[i - 1][0] <= window:
                i -= 1
            first = s[i]
        if last[0] - first[0] < window * 0.5:
            return None                     # まだ点が足りない
        return math.hypot(last[1] - first[1], last[2] - first[2])

    def run_decel(self, kind, throttle, stop_before_home=None):
        """まっすぐ加速してから, 惰性 (kind=coast) かブレーキ (brake) で止まるまでを 1 区間にする.
        stop_before_home [m] を渡すと, 基準の位置の手前この距離で止め始める (戻りの区間)."""
        brake = self.a.brake_strength if kind == 'brake' else 0
        if self.a.pause:
            input(f'  [Enter] で開始: {kind} throttle={throttle} ')
        c = self.a.center
        self.ard.send(c, 0)
        time.sleep(self.a.steer_wait)
        start = self.wait_odom()
        t0 = time.time()
        # 加速: 止まる距離を残して打ち切る
        reason = 'time'
        while time.time() - t0 < self.a.decel_run_time:
            self.ard.send(c, throttle)
            self._check_odom_alive()
            s = self.node.latest()
            if math.hypot(s[1] - start[1], s[2] - start[2]) >= self.a.max_distance * 0.6:
                reason = 'distance'
                break
            if stop_before_home is not None and -self.along(s) * math.copysign(1, throttle) \
                    <= stop_before_home:
                reason = 'home'
                break
            time.sleep(1.0 / self.a.rate)
        t_decel = time.time()
        moved = math.hypot(s[1] - start[1], s[2] - start[2])
        # 減速: 止まるまで同じ指令 (惰性ならスロットル 0, ブレーキなら B<強さ>) を出し続ける
        while True:
            self.ard.send(c, 0, brake=brake)
            self._check_odom_alive()
            now = time.time()
            if now - t_decel >= self.a.decel_timeout:
                reason += '/timeout'
                break
            m = self.recent_motion(0.4)
            if now - t_decel >= 0.4 and m is not None and m < 0.015:
                break
            time.sleep(1.0 / self.a.rate)
        # 止まってからも少し記録を続ける (止まった位置を確かめるため)
        end = time.time() + 0.3
        while time.time() < end:
            self.ard.send(c, 0, brake=brake)
            time.sleep(1.0 / self.a.rate)
        t1 = time.time()
        self.ard.stop()
        s = self.node.latest()
        stop_dist = math.hypot(s[1] - start[1], s[2] - start[2]) - moved
        seg = {'id': len(self.segments), 'kind': kind, 'servo': c, 'throttle': throttle,
               't_start': f'{t0:.4f}', 't_end': f'{t1:.4f}', 'end_reason': reason,
               't_decel': f'{t_decel:.4f}', 'brake': brake}
        self.segments.append(seg)
        print(f'  #{seg["id"]:02d} {kind:8s} throttle={throttle:4d} 加速 {t_decel - t0:4.1f}s '
              f'{moved:4.2f}m -> 止まるまで {t1 - 0.3 - t_decel:4.2f}s 約{stop_dist:4.2f}m ({reason})')
        self.hold(c, 0, self.a.rest)
        self.last_stop_dist = max(stop_dist, 0.0)
        return seg

    # ---------------- 計測手順 ----------------
    def throttle_sweep(self):
        print(f'\n[{self.stage("throttle")}/{self.stages}] スロットル -> 速度 (ステアリング中央で直進)')
        for thr in self.a.throttles:
            self.run_segment('throttle', self.a.center, thr, self.a.run_time)
            if self.a.reverse:
                # 後退で元の位置まで戻る (後退側の計測も兼ねる)
                self.run_segment('throttle', self.a.center, -thr, self.a.run_time * 2,
                                 until_home=True)
            self.go_home()

    def steering_sweep(self):
        print(f'\n[{self.stage("steering")}/{self.stages}] サーボ角 -> 舵角 (一定スロットルで旋回)')
        for servo in self.a.servos:
            self.run_segment('steering', servo, self.a.steer_throttle,
                             self.a.steer_timeout, max_yaw_deg=self.a.turn_angle)
            self.return_arc(servo)
            self.go_home()

    def decel_sweep(self):
        print(f'\n[{self.stage("decel")}/{self.stages}] 減速 (加速してから惰性 / ブレーキで止まる)')
        kinds = ['coast']
        if self.ard.can_brake:
            kinds.append('brake')
        else:
            print('  [WARN] Arduino のファームウェアがブレーキに対応していないので, 惰性だけ計測する '
                  '(firmware/operator を書き込み直す)')
        for thr in self.a.decel_throttles:
            for kind in kinds:
                self.run_decel(kind, thr)
                if self.a.reverse:
                    # 後退で戻る (後退の減速も計測する). 前進で止まるのにかかった距離だけ手前で止め始める
                    self.run_decel(kind, -thr, stop_before_home=self.last_stop_dist)
                self.go_home()

    @property
    def stages(self):
        return len(self._stage_names())

    def stage(self, name):
        return self._stage_names().index(name) + 1

    def _stage_names(self):
        return [n for n, skip in (('throttle', self.a.skip_throttle),
                                  ('steering', self.a.skip_steering),
                                  ('decel', self.a.skip_decel)) if not skip]

    def save(self):
        with open(os.path.join(self.out_dir, 'segments.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=SEGMENT_FIELDS)
            w.writeheader()
            w.writerows(self.segments)
        with self.node.lock:
            samples = list(self.node.samples)
        with open(os.path.join(self.out_dir, 'raw.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(RAW_FIELDS)
            w.writerows(samples)
        print(f'\n記録: {self.out_dir} (raw {len(samples)} 点, 区間 {len(self.segments)})')


def int_list(text):
    return [int(v) for v in text.split(',') if v.strip()]


def parse_args(argv):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--analyze', metavar='DIR',
                   help='走行せず, 記録済みディレクトリを解析し直す')
    g = p.add_argument_group('車体')
    g.add_argument('--wheelbase', type=float, default=0.0,
                   help='ホイールベース [m] (舵角の計算に必須. 0 なら旋回半径だけ出す)')
    g.add_argument('--lidar-x', type=float, default=0.0,
                   help='後輪軸から LiDAR までの前方向の水平距離 [m]')
    g = p.add_argument_group('接続')
    g.add_argument('--port', default='/dev/arduino',
                   help='Arduino のシリアル (setup-raspi.sh が付ける固定名)')
    g.add_argument('--baud', type=int, default=115200)
    g.add_argument('--odom-topic', default='/aft_mapped_to_init')
    g.add_argument('--out-dir', default=os.path.expanduser('~/drive_calib'))
    g = p.add_argument_group('スロットル計測')
    g.add_argument('--throttles', type=int_list, default=int_list('15,20,25,30,40,50'),
                   help='計測するスロットル値 (0-100, カンマ区切り)')
    g.add_argument('--run-time', type=float, default=2.5, help='1区間の走行時間 [s]')
    g.add_argument('--no-reverse', dest='reverse', action='store_false',
                   help='前進のあと後退で戻る動作をしない')
    g.add_argument('--skip-throttle', action='store_true')
    g = p.add_argument_group('ステアリング計測')
    g.add_argument('--servos', type=int_list, default=int_list('40,55,70,85,100,115,130'),
                   help='計測するサーボ角 (40-130, カンマ区切り)')
    g.add_argument('--steer-throttle', type=int, default=25, help='旋回中のスロットル')
    g.add_argument('--turn-angle', type=float, default=360.0,
                   help='この角度だけ旋回したら区間終了 [deg]')
    g.add_argument('--steer-timeout', type=float, default=15.0, help='旋回区間の最大時間 [s]')
    g.add_argument('--skip-steering', action='store_true')
    g = p.add_argument_group('減速計測')
    g.add_argument('--decel-throttles', type=int_list, default=int_list('25,40'),
                   help='加速するスロットル値 (それぞれ惰性とブレーキで止める)')
    g.add_argument('--decel-run-time', type=float, default=2.0,
                   help='止める前に加速する時間 [s] (--max-distance の 6 割で打ち切る)')
    g.add_argument('--decel-timeout', type=float, default=4.0,
                   help='止める指令からこの時間で止まらなければ打ち切る [s]')
    g.add_argument('--brake-strength', type=int, default=100,
                   help='ブレーキの強さ (1-100. ファームウェアの B<強さ>)')
    g.add_argument('--skip-decel', action='store_true')
    g = p.add_argument_group('共通')
    g.add_argument('--center', type=int, default=85, help='サーボの中央 [deg]')
    g.add_argument('--settle', type=float, default=1.0,
                   help='区間の最初のこの時間は加速中として解析から除く [s]')
    g.add_argument('--max-distance', type=float, default=3.0,
                   help='1区間でスタート地点からこれ以上離れたら止める [m]')
    g.add_argument('--rest', type=float, default=1.5, help='区間の間の停止時間 [s]')
    g.add_argument('--steer-wait', type=float, default=0.5,
                   help='走り出す前にサーボを切って待つ時間 [s]')
    g.add_argument('--rate', type=float, default=20.0, help='指令の送信周期 [Hz]')
    g.add_argument('--odom-timeout', type=float, default=0.5,
                   help='オドメトリがこの時間来なければ非常停止 [s]')
    g.add_argument('--pause', action='store_true', help='区間ごとに Enter を待つ')
    g = p.add_argument_group('元の位置に戻る (区間ごと)')
    g.add_argument('--return-throttle', type=int, default=20,
                   help='まっすぐ戻るときのスロットル (動き出す値より大きく)')
    g.add_argument('--home-tolerance', type=float, default=0.1,
                   help='基準の位置からこの距離以内なら戻ったとみなす [m]')
    g.add_argument('--return-timeout', type=float, default=10.0,
                   help='まっすぐ戻る 1 回の最大時間 [s]')
    args = p.parse_args(argv)

    for v in args.servos:
        if not SERVO_MIN <= v <= SERVO_MAX:
            p.error(f'--servos は {SERVO_MIN}-{SERVO_MAX} の範囲: {v}')
    if not 1 <= args.brake_strength <= 100:
        p.error(f'--brake-strength は 1-100: {args.brake_strength}')
    for v in args.throttles + args.decel_throttles + [args.steer_throttle, args.return_throttle]:
        if not 0 < v <= THROTTLE_LIMIT:
            p.error(f'スロットルは 1-{THROTTLE_LIMIT}: {v}')
    return args


def main(argv=None):
    argv = remove_ros_args(sys.argv if argv is None else argv)[1:]
    args = parse_args(argv)
    if args.wheelbase <= 0:
        print('[WARN] --wheelbase が未指定なので, 舵角は計算せず旋回半径だけ出します')

    if args.analyze:
        analyze_run(os.path.expanduser(args.analyze), args.wheelbase, args.lidar_x,
                    settle=args.settle)
        return

    out_dir = os.path.join(args.out_dir, time.strftime('%Y%m%d_%H%M%S'))
    os.makedirs(out_dir, exist_ok=True)

    rclpy.init()
    node = OdomRecorder(args.odom_topic)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()

    arduino = Arduino(args.port, args.baud, args.center)
    cal = Calibrator(args, node, arduino, out_dir)
    completed = False
    try:
        arduino.stop()
        print('オドメトリ待ち...')
        cal.wait_odom()
        print('Point-LIO の初期化のため, 2 秒静止します')
        cal.hold(args.center, 0, 2.0)
        cal.set_home()
        if not args.skip_throttle:
            cal.throttle_sweep()
        if not args.skip_steering:
            cal.steering_sweep()
        if not args.skip_decel:
            cal.decel_sweep()
        completed = True
    except KeyboardInterrupt:
        print('\n中断しました')
    except RuntimeError as e:
        print(f'\n[ERROR] {e}')
    finally:
        arduino.close()
        cal.save()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()

    if cal.segments:
        analyze_run(out_dir, args.wheelbase, args.lidar_x, settle=args.settle)
    if not completed:
        print('(途中までのデータで解析しました)')


if __name__ == '__main__':
    main()
