"""通ってきた道を逆にたどって後退する (Nav2 の回復動作).

LiDAR を前に傾けているので後ろはよく見えない. まっすぐ下がる標準の後退 (BackUp) は見えていない場所に
入りうるので, 代わりに「前進で通ってきた場所」だけを戻る. 来た道なので車体が通れることも,
曲がりきれることも分かっている.

* 走っている間, map での base_link の位置を trail_step [m] ごとに記録する (最近の trail_length [m] 分).
  後退で記録の上を戻ったときは, 戻った分を記録から消す (回復を繰り返すと, さらに前へ戻っていく)
* Nav2 の後退と同じ形のアクション (nav2_msgs/action/BackUp) を受ける. BT からは
    <BackUp server_name="backtrack" backup_dist="1.0" .../>
  で呼ぶ. target.x の距離だけ記録を逆にたどる (速度は BT の値ではなく, このノードの speed)
* 後退は pure pursuit (記録の上の lookahead [m] 後ろの点に向かう円弧) で /cmd_vel_nav に出す
  (Nav2 のコントローラと同じ出口. velocity_smoother と衝突監視を通って Arduino へ行く)
* speed は小さく (既定 0.05 m/s) して, cmd_vel_converter の後退の最低スロットル
  (min_backward_throttle) で動かす. 0 のロボットでは robot_config が fallback_speed にする
* 記録が min_dist [m] 未満なら何もせず失敗を返す (BT は次の回復へ進む)
"""
import math
import threading
import time

from geometry_msgs.msg import Twist
from nav2_msgs.action import BackUp
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
import tf2_ros

from robot_navigation.trail import Trail, pursuit_curvature


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Backtrack(Node):

    def __init__(self):
        super().__init__('backtrack')
        p = self.declare_parameter
        self.frame = p('frame', 'map').value
        self.base_frame = p('base_frame', 'base_link').value
        self.trail = Trail(p('trail_step', 0.1).value, p('trail_length', 20.0).value)
        self.lookahead = p('lookahead', 0.5).value          # [m]
        self.speed = abs(p('speed', 0.05).value)            # [m/s]
        self.max_curvature = p('max_curvature', 0.0).value  # 1 / 最小旋回半径. 0 で制限しない
        self.min_dist = p('min_dist', 0.3).value            # これ未満しか戻れないなら失敗
        self.goal_tolerance = p('goal_tolerance', 0.08).value
        rate = p('rate', 20.0).value
        self.period = 1.0 / rate
        cmd_topic = p('cmd_vel_topic', '/cmd_vel_nav').value

        self.lock = threading.Lock()
        self.active = False
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(Twist, cmd_topic, 1)
        self.create_timer(0.1, self.record)
        group = ReentrantCallbackGroup()
        self.server = ActionServer(
            self, BackUp, p('action_name', 'backtrack').value, self.execute,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda g: CancelResponse.ACCEPT,
            callback_group=group)
        self.get_logger().info(
            f'通った道を記録する (最近 {self.trail.max_length:g} m). 後退は {cmd_topic} に '
            f'{self.speed:g} m/s で出す')

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.frame, self.base_frame, Time())
        except tf2_ros.TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def record(self):
        with self.lock:
            if self.active:
                return
        pose = self.pose()
        if pose:
            with self.lock:
                self.trail.add(pose[0], pose[1])

    def stop(self):
        self.pub.publish(Twist())

    def execute(self, goal_handle):
        req = goal_handle.request
        dist = abs(req.target.x) or 1.0
        allowance = req.time_allowance.sec + req.time_allowance.nanosec * 1e-9
        allowance = allowance if allowance > 0 else 15.0
        result = BackUp.Result()
        with self.lock:
            path = self.trail.backward_path(dist)
        length = Trail.length(path)
        if length < self.min_dist:
            self.get_logger().warn(f'戻れる記録が {length:.2f} m しか無いので戻らない')
            goal_handle.abort()
            return result
        self.get_logger().info(f'通ってきた道を {length:.2f} m 戻る')
        with self.lock:
            self.active = True
        start = time.monotonic()
        traveled, last = 0.0, None
        ok = False
        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return result
                if time.monotonic() - start > allowance:
                    self.get_logger().warn(f'時間切れ ({allowance:.0f} s). {traveled:.2f} m 戻った')
                    ok = traveled >= self.min_dist
                    break
                pose = self.pose()
                if pose is None:
                    time.sleep(self.period)
                    continue
                if last is not None:
                    traveled += math.hypot(pose[0] - last[0], pose[1] - last[1])
                last = pose
                # 記録の終わり (戻り先) に着いたか
                end = path[-1]
                if math.hypot(pose[0] - end[0], pose[1] - end[1]) < self.goal_tolerance:
                    ok = True
                    break
                target, i = Trail.lookahead_point(path, pose, self.lookahead)
                path = path[i:]                       # 通り過ぎた点は捨てる
                k = pursuit_curvature(pose, target)
                if self.max_curvature > 0:
                    k = max(-self.max_curvature, min(self.max_curvature, k))
                cmd = Twist()
                cmd.linear.x = -self.speed
                cmd.angular.z = -self.speed * k        # 後退でも同じ円弧の上を動く (w = v k)
                self.pub.publish(cmd)
                fb = BackUp.Feedback()
                fb.distance_traveled = float(traveled)
                goal_handle.publish_feedback(fb)
                time.sleep(self.period)
        finally:
            self.stop()
            pose = self.pose()
            with self.lock:
                if pose:
                    self.trail.cut_back_to(pose[0], pose[1])   # 戻った分は記録から消す
                self.active = False
        result.total_elapsed_time = Duration(seconds=time.monotonic() - start).to_msg()
        if ok:
            self.get_logger().info(f'{traveled:.2f} m 戻った')
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result


def main():
    rclpy.init()
    node = Backtrack()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
