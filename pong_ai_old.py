import math
from typing import Optional

# assume player always on the right

MAXX = 1e20


def length(v: tuple[float, float]) -> float:
    return (v[0] ** 2 + v[1] ** 2) ** (1 / 2)


def normalize(v: tuple[float, float]) -> tuple[float, float]:
    l = length(v)
    if l == 0:
        return (0.0, 0.0)
    return (v[0] / l, v[1] / l)


class Tracker:

    def __init__(self):
        self.prev_pos: tuple[float, float] = (float("inf"), float("inf"))
        self.cur_pos: tuple[float, float] = (float("-inf"), float("-inf"))

    def update_pos(self, pos: tuple[float, float]):
        self.prev_pos = self.cur_pos
        self.cur_pos = pos

    def get_v(self) -> Optional[tuple[float, float]]:
        if self.prev_pos[0] == float("inf") or self.cur_pos[0] == float("-inf"):
            return None

        # 修复元组直接相减的错误
        delta = (
            self.cur_pos[0] - self.prev_pos[0],
            self.cur_pos[1] - self.prev_pos[1],
        )
        # 过滤重新发球/闪现等异常位移
        if length(delta) > 100 or length(delta) == 0:
            return None

        return delta


tracker = Tracker()


def landing_point(
    v: tuple[float, float],
    pos: tuple[float, float],
    x_max: float,
    y_max: float,
    x_min: float = 0.0,
    y_min: float = 0.0,
) -> tuple[bool, float, tuple[float, float]]:
    # bool represents if it's me,
    # float represent the y value when the ball hits me,
    # tuple represents the velocity at the instant the ball hits
    vx, vy = v
    x, y = pos

    # 1. 特殊情况：x 轴方向没有速度，球不会到达左右边界
    if vx == 0:
        return False, y, (vx, vy)

    is_me = vx > 0
    target_x = x_max if is_me else x_min
    delta_x = target_x - x

    # 2. 计算不考虑碰撞时的理论 y 坐标
    absolute_y = y + (delta_x / abs(vx)) * vy

    # 3. 墙壁折返计算 (周期为 2 * height 的镜像映射)
    height = y_max - y_min
    if height <= 0:
        raise ValueError("y_max 必须大于 y_min")

    rel_y = (absolute_y - y_min) % (2 * height)

    if rel_y > height:
        # 处于偶数次/下行反弹区间
        final_y = y_min + (2 * height - rel_y)
        final_vy = -vy
    else:
        # 处于奇数次/上行区间
        final_y = y_min + rel_y
        final_vy = vy

    return is_me, final_y, (vx, final_vy)


def goto(y_target: float, y_cur: float) -> Optional[str]:
    # Pygame 坐标系 Y 轴向下递增
    if abs(y_cur - y_target) < 1.0:
        return None
    if y_cur < y_target:
        return "down"
    return "up"


def angle_required(
    pos: tuple[float, float], target: tuple[float, float]
) -> tuple[float, float]:
    # returns speed vector
    v = ((target[0] - pos[0]), (target[1] - pos[1]))
    return v


def pos_required(
    angle_req: tuple[float, float],
    hit_pos: tuple[float, float],
    hit_angle: tuple[float, float],
    racket_length: float,
) -> float:
    # since assumed to be facing left (player on right, facing = 0)
    vx_in, vy_in = hit_angle
    alpha_in = math.atan2(vy_in, vx_in)

    dx_out, dy_out = angle_req
    alpha_out = math.atan2(dy_out, dx_out)

    # 反弹公式推导: alpha_out = pi - alpha_in - 2 * theta
    # => theta = (pi - alpha_in - alpha_out) / 2
    diff = math.pi - alpha_in - alpha_out
    theta = math.atan2(math.sin(diff), math.cos(diff)) / 2.0

    # 限制 theta 在 [-22.5 deg, 22.5 deg] 范围内
    max_theta = math.pi / 8.0
    theta = max(-max_theta, min(max_theta, theta))

    # d_rel = theta / max_angle (max_angle = 45 deg = pi/4)
    d_rel = theta / (math.pi / 4.0)
    d_rel = max(-0.5, min(0.5, d_rel))

    # d_rel = (y_ball_center - y_paddle_center) / racket_length
    ball_y_center = hit_pos[1]
    target_paddle_y_center = ball_y_center - d_rel * racket_length
    return target_paddle_y_center


def pong_ai(paddle_frect, other_paddle_frect, ball_frect, table_size):
    # Determine side: player on right if paddle_x > table_width / 2
    is_right = paddle_frect.pos[0] > table_size[0] / 2.0

    # Transform coordinates to "player on right" standard perspective if on left
    if is_right:
        my_paddle_x = paddle_frect.pos[0]
        ball_x = ball_frect.pos[0] + ball_frect.size[0] / 2.0
        ball_y = ball_frect.pos[1] + ball_frect.size[1] / 2.0
        opp_y = other_paddle_frect.pos[1] + other_paddle_frect.size[1] / 2.0
    else:
        # Mirror X across center line
        my_paddle_x = table_size[0] - (
            paddle_frect.pos[0] + paddle_frect.size[0]
        )
        ball_x = table_size[0] - (ball_frect.pos[0] + ball_frect.size[0] / 2.0)
        ball_y = ball_frect.pos[1] + ball_frect.size[1] / 2.0
        opp_y = other_paddle_frect.pos[1] + other_paddle_frect.size[1] / 2.0

    # Update position tracker
    tracker.update_pos((ball_x, ball_y))
    v = tracker.get_v()

    paddle_y_cur = paddle_frect.pos[1] + paddle_frect.size[1] / 2.0

    # Default strategy if velocity is unknown
    if v is None:
        return goto(table_size[1] / 2.0, paddle_y_cur)

    # Predict landing point
    is_me, final_y, (final_vx, final_vy) = landing_point(
        v,
        (ball_x, ball_y),
        x_max=my_paddle_x,
        y_max=table_size[1],
        x_min=0.0,
        y_min=0.0,
    )

    # Decision logic
    if not is_me:
        # Ball flying towards opponent: move to center
        target_paddle_y = table_size[1] / 2.0
    else:
        # 1. 确定首选角落（距离对方更远的角落）和备选角落
        if opp_y > table_size[1] / 2.0:
            primary_corner = (0.0, 0.0)  # 上角落
            alt_corner = (0.0, float(table_size[1]))  # 下角落
        else:
            primary_corner = (0.0, float(table_size[1]))  # 下角落
            alt_corner = (0.0, 0.0)  # 上角落

        # 2. 计算打向首选角落所需的目标球拍位置
        angle_req = angle_required((my_paddle_x, final_y), primary_corner)
        target_paddle_y = pos_required(
            angle_req,
            (my_paddle_x, final_y),
            (final_vx, final_vy),
            paddle_frect.size[1],
        )

        # 3. 检查算出的目标球拍位置是否超出棋盘上/下边界
        paddle_h = paddle_frect.size[1]
        half_h = paddle_h / 2.0
        is_out_of_bounds = (
            (target_paddle_y - half_h < 0.0)
            or (target_paddle_y + half_h > table_size[1])
        )

        # 4. 如果超出棋盘边界，改打另一个角落
        if is_out_of_bounds:
            angle_req = angle_required((my_paddle_x, final_y), alt_corner)
            target_paddle_y = pos_required(
                angle_req,
                (my_paddle_x, final_y),
                (final_vx, final_vy),
                paddle_frect.size[1],
            )

    return goto(target_paddle_y, paddle_y_cur)