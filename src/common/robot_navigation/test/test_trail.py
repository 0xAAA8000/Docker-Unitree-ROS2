"""通った道の記録と, 後退でそれをたどれることを確かめる (ROS なし)."""
import math

from robot_navigation.trail import Trail, pursuit_curvature


def drive(trail, pose, v, k, t, dt=0.02):
    """自転車モデルで (v, 曲率 k) で t 秒進め, 記録する."""
    x, y, yaw = pose
    for _ in range(int(t / dt)):
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v * k * dt
        if trail is not None:
            trail.add(x, y)
    return x, y, yaw


def test_records_every_step_and_limits_length():
    tr = Trail(0.1, 2.0)
    drive(tr, (0, 0, 0), 0.5, 0.0, 10.0)            # 5 m 直進
    assert 1.9 <= Trail.length(tr.points) <= 2.0
    assert all(0.099 <= math.dist(a, b) <= 0.12 for a, b in zip(tr.points, tr.points[1:]))


def test_reversing_over_trail_removes_it():
    tr = Trail(0.1, 20.0)
    p = drive(tr, (0, 0, 0), 0.5, 0.0, 4.0)         # 2 m 前進
    drive(tr, p, -0.5, 0.0, 2.0)                    # 1 m 後退
    assert abs(tr.points[-1][0] - 1.0) < 0.12


def test_backtrack_follows_curved_trail():
    """半径 2 m で 90 度曲がってきた道を, 後退の pure pursuit で戻る."""
    tr = Trail(0.1, 20.0)
    p = drive(tr, (0, 0, 0), 0.5, 0.0, 2.0)         # 1 m 直進
    p = drive(tr, p, 0.5, 0.5, 2 * math.pi)         # 半径 2 m で 90 度左
    path = tr.backward_path(2.5)
    assert 2.3 < Trail.length(path) <= 2.5
    pose, worst, v, dt = p, 0.0, -0.05 * 10, 0.02   # 速さは試験を短くするため 10 倍
    for _ in range(3000):
        if math.dist(pose[:2], path[-1]) < 0.08:
            break
        target, i = Trail.lookahead_point(path, pose, 0.5)
        path = path[i:]
        k = max(-1 / 1.8, min(1 / 1.8, pursuit_curvature(pose, target)))
        pose = drive(None, pose, v, k, dt, dt)
        worst = max(worst, min(math.dist(pose[:2], q) for q in tr.points))
    assert math.dist(pose[:2], path[-1]) < 0.08     # 戻り先に着いた
    assert worst < 0.1                              # 来た道から 10 cm 以上外れない
    tr.cut_back_to(*pose[:2])
    assert math.dist(tr.points[-1], pose[:2]) < 0.1


def test_curvature_sign():
    assert pursuit_curvature((0, 0, 0), (1.0, 0.5)) > 0     # 左前
    assert pursuit_curvature((0, 0, 0), (-1.0, 0.5)) > 0    # 左後ろも同じ円 (後退で左へ)
    assert pursuit_curvature((0, 0, 0), (2.0, 0.0)) == 0
