"""到着時の向きを選ぶ順と選び方 (ROS なしで試す)."""
import math

from robot_goal.heading import angle_diff, candidate_yaws, choose


def deg(a):
    return round(math.degrees(a)) % 360


def test_candidates_start_with_bearing_then_current():
    first, rest = candidate_yaws((0.0, 0.0, 0.0), -3.0, 0.0)     # 真後ろのゴール
    assert [deg(a) for a in first] == [180, 0]
    # 残りは見た向きから ±45, ±90, ±135 (180 は今の向きと同じなので省く)
    assert [deg(a) for a in rest] == [225, 135, 270, 90, 315, 45]
    for a in rest:
        assert all(angle_diff(a, f) >= math.radians(20) for f in first)


def test_candidates_merge_when_goal_is_ahead():
    first, _ = candidate_yaws((1.0, 1.0, math.radians(90)), 1.0, 4.0)   # 真正面
    assert [deg(a) for a in first] == [90]


def test_candidates_without_pose():
    first, rest = candidate_yaws(None, 2.0, 0.0)
    assert first == [] and len(rest) == 7


def test_choose_shorter_of_first_two():
    lengths = {180: 5.0, 0: 3.0}
    yaw, length = choose(lambda a: lengths.get(deg(a)), [math.pi, 0.0], [math.radians(90)])
    assert deg(yaw) == 0 and length == 3.0


def test_choose_falls_back_to_first_success_in_rest():
    tried = []

    def plan(a):
        tried.append(deg(a))
        return 4.0 if deg(a) == 90 else None
    yaw, _ = choose(plan, [math.pi, 0.0], [math.radians(a) for a in (225, 135, 90, 45)])
    assert deg(yaw) == 90
    assert tried == [180, 0, 225, 135, 90]          # 作れたら残りは試さない


def test_choose_none_and_stop():
    assert choose(lambda a: None, [0.0], [1.0]) == (None, None)
    assert choose(lambda a: 1.0, [0.0], [], should_stop=lambda: True) == (None, None)
