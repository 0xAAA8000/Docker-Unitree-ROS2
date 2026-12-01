"""到着時の向きを指定しないゴールに, 経路が作れる向きを選ぶ.

Nav2 (Smac Hybrid-A*) のゴールは向きまで含むので, 向きを決めずには送れない. 今の向きをそのまま
使うと, 真後ろのゴールなどで「その向きでは止まれない」経路計画の失敗になる (最小旋回半径が大きいほど起きやすい).
そこで, いくつかの向きで経路計画 (compute_path_to_pose) だけを試し, 作れたもののうち短いものを使う.

試す順 (向きが 20 度以内で重なるものは省く)
  1. 今の位置からゴールを見た向き (そのまま前に進んで着く向き)
  2. 今の向き
  -> 1, 2 で作れたら短い方. どちらもだめなら
  3. 1 から ±45, ±90, ±135, 180 度 の順に, 作れた最初のもの
"""
import math
import threading


def angle_diff(a, b):
    return abs((a - b + math.pi) % (2.0 * math.pi) - math.pi)


def candidate_yaws(pose, x, y, min_sep=math.radians(20.0)):
    """(最初に比べる向き, 次に 1 つずつ試す向き). pose = (x, y, yaw) か None."""
    first = []
    if pose is not None:
        px, py, pyaw = pose[:3]
        if math.hypot(x - px, y - py) > 0.05:
            first.append(math.atan2(y - py, x - px))
        first.append(pyaw)
    base = first[0] if first else 0.0
    rest = [base + math.radians(d) for d in (45, -45, 90, -90, 135, -135, 180)]

    def dedup(cands, taken):
        out = []
        for c in cands:
            c = math.atan2(math.sin(c), math.cos(c))
            if all(angle_diff(c, t) >= min_sep for t in taken + out):
                out.append(c)
        return out
    first = dedup(first, [])
    return first, dedup(rest, first)


def path_length(poses):
    pts = [(p.pose.position.x, p.pose.position.y) for p in poses]
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def choose(plan, first, rest, should_stop=lambda: False):
    """plan(yaw) -> 経路の長さ (作れなければ None). (選んだ向き, 長さ) か (None, None)."""
    best = None
    for yaw in first:
        if should_stop():
            return None, None
        length = plan(yaw)
        if length is not None and (best is None or length < best[1]):
            best = (yaw, length)
    if best:
        return best
    for yaw in rest:
        if should_stop():
            return None, None
        length = plan(yaw)
        if length is not None:
            return yaw, length
    return None, None


class HeadingChooser:
    """node の executor が別のスレッドで回っている前提で, ブロックして経路計画を呼ぶ."""

    def __init__(self, node, frame, planner_id='GridBased', timeout=20.0,
                 action='compute_path_to_pose'):
        self.node = node
        self.frame = frame
        self.planner_id = planner_id
        self.timeout = timeout            # 1 回の経路計画を待つ時間 [s] (Nav2 の max_planning_time より長く)
        from nav2_msgs.action import ComputePathToPose   # ROS の型はここで (上の関数は ROS なしで試せるように)
        from rclpy.action import ActionClient
        self.client = ActionClient(node, ComputePathToPose, action)

    def ready(self):
        return self.client.server_is_ready()

    def plan(self, x, y, yaw):
        """ゴール (x, y, yaw) までの経路の長さ. 作れなければ None."""
        from action_msgs.msg import GoalStatus
        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import ComputePathToPose
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = self.frame
        goal.goal.header.stamp = self.node.get_clock().now().to_msg()
        goal.goal.pose.position.x = x
        goal.goal.pose.position.y = y
        goal.goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.goal.pose.orientation.w = math.cos(yaw / 2.0)
        goal.planner_id = self.planner_id
        goal.use_start = False            # 今の位置から
        handle = self._wait(self.client.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            return None
        result = self._wait(handle.get_result_async(), self.timeout)
        if result is None:
            handle.cancel_goal_async()
            return None
        if result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.path.poses:
            return None
        return path_length(result.result.path.poses)

    def choose(self, x, y, pose, should_stop=lambda: False, log=None):
        """(向き, 経路の長さ). 作れる向きが無ければ (None, None)."""
        first, rest = candidate_yaws(pose, x, y)

        def plan(yaw):
            length = self.plan(x, y, yaw)
            if log:
                log(f'向き {math.degrees(yaw):.0f}deg: '
                    + ('作れない' if length is None else f'経路 {length:.1f} m'))
            return length
        return choose(plan, first, rest, should_stop)

    @staticmethod
    def _wait(future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda f: done.set())
        if not done.wait(timeout):
            return None
        return future.result()
