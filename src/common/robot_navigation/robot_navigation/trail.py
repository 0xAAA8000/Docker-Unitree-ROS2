"""通ってきた道の記録と, それを逆にたどるための計算 (ROS に依存しない. backtrack.py が使う)."""
import math


def _d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class Trail:
    """位置の列 (古い順). step [m] ごとに 1 点, 全体で max_length [m] まで."""

    def __init__(self, step=0.1, max_length=20.0):
        self.step = step
        self.max_length = max_length
        self.points = []

    def add(self, x, y):
        p = (x, y)
        if not self.points:
            self.points.append(p)
            return
        # 記録の上を戻っている (後退の経路など) なら, 戻った分を消す
        while len(self.points) >= 2 and _d(p, self.points[-2]) < self.step * 0.7:
            self.points.pop()
        if _d(p, self.points[-1]) >= self.step:
            self.points.append(p)
            while len(self.points) > 2 and self.length(self.points) > self.max_length:
                self.points.pop(0)

    @staticmethod
    def length(points):
        return sum(_d(a, b) for a, b in zip(points, points[1:]))

    def backward_path(self, dist):
        """新しい順に dist [m] 分の点 (戻る道). 最初は今いる所に一番近い記録の点."""
        out = []
        total = 0.0
        for p in reversed(self.points):
            if out:
                total += _d(p, out[-1])
                if total > dist + 1e-9:
                    break
            out.append(p)
        return out

    def cut_back_to(self, x, y, window=30):
        """(x, y) に一番近い点より新しい点を消す (新しい方から window 点の中で探す)."""
        if len(self.points) < 2:
            return
        start = max(0, len(self.points) - window)
        i = min(range(start, len(self.points)), key=lambda j: _d((x, y), self.points[j]))
        del self.points[i + 1:]

    @staticmethod
    def lookahead_point(path, pose, lookahead):
        """path (戻る順) の上で, 今の位置に一番近い点から lookahead [m] 先の点と, 一番近い点の番号."""
        i = min(range(len(path)), key=lambda j: _d(pose, path[j]))
        total = 0.0
        for j in range(i, len(path) - 1):
            total += _d(path[j], path[j + 1])
            if total >= lookahead:
                return path[j + 1], i
        return path[-1], i


def pursuit_curvature(pose, target):
    """今の位置・向き (x, y, yaw) と target (x, y) を通り, 今の向きに接する円の曲率 (左が正).
    前進でも後退でも同じ円. 角速度 = 速度 x 曲率."""
    x, y, yaw = pose
    dx, dy = target[0] - x, target[1] - y
    lx = math.cos(yaw) * dx + math.sin(yaw) * dy
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    d2 = lx * lx + ly * ly
    return 0.0 if d2 < 1e-9 else 2.0 * ly / d2
