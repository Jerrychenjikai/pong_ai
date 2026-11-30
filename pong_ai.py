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

        delta = (
            self.cur_pos[0] - self.prev_pos[0],
            self.cur_pos[1] - self.prev_pos[1],
        )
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
    vx, vy = v
    x, y = pos

    if vx == 0:
        return False, y, (vx, vy)

    is_me = vx > 0
    target_x = x_max if is_me else x_min
    delta_x = target_x - x

    absolute_y = y + (delta_x / abs(vx)) * vy

    height = y_max - y_min
    if height <= 0:
        raise ValueError("y_max 必须大于 y_min")

    rel_y = (absolute_y - y_min) % (2 * height)

    if rel_y > height:
        final_y = y_min + (2 * height - rel_y)
        final_vy = -vy
    else:
        final_y = y_min + rel_y
        final_vy = vy

    return is_me, final_y, (vx, final_vy)


def goto(y_target: float, y_cur: float) -> Optional[str]:
    if abs(y_cur - y_target) < 1.0:
        return None
    if y_cur < y_target:
        return "down"
    return "up"


def angle_required(
    pos: tuple[float, float], target: tuple[float, float]
) -> tuple[float, float]:
    v = ((target[0] - pos[0]), (target[1] - pos[1]))
    return v


def pos_required(
    angle_req: tuple[float, float],
    hit_pos: tuple[float, float],
    hit_angle: tuple[float, float],
    racket_length: float,
) -> float:
    vx_in, vy_in = hit_angle
    alpha_in = math.atan2(vy_in, vx_in)

    dx_out, dy_out = angle_req
    alpha_out = math.atan2(dy_out, dx_out)

    diff = math.pi - alpha_in - alpha_out
    theta = math.atan2(math.sin(diff), math.cos(diff)) / 2.0

    max_theta = math.pi / 8.0
    theta = max(-max_theta, min(max_theta, theta))

    d_rel = theta / (math.pi / 4.0)
    d_rel = max(-0.5, min(0.5, d_rel))

    ball_y_center = hit_pos[1]
    target_paddle_y_center = ball_y_center - d_rel * racket_length
    return target_paddle_y_center


# ---------- 新增：反弹路径的目标点（镜像法） ----------
# 假设标准视角：玩家在右，面向左，对方底线 x=0，桌面高 H
#
#   直接上角:       (0, 0)
#   直接下角:       (0, H)
#   经下墙反弹上角: (0, 2H)   -- 球先向下飞，撞 y=H 后反弹到 (0,0)
#   经上墙反弹下角: (0, -H)   -- 球先向上飞，撞 y=0 后反弹到 (0,H)
#
# 与 pos_required 配合时，这些镜像点直接作为 angle_required 的 target 即可，
# 因为展开图中直线方向就是反弹前的初始出射方向。

PADDLE_SPEED = 1.0   # 游戏里 Paddle.speed = 1
PADDLE_BOUNCE = 1.2  # 游戏里 paddle_bounce = 1.2


def pong_ai(paddle_frect, other_paddle_frect, ball_frect, table_size):
    # Determine side: player on right if paddle_x > table_width / 2
    is_right = paddle_frect.pos[0] > table_size[0] / 2.0

    if is_right:
        my_paddle_x = paddle_frect.pos[0]
        ball_x = ball_frect.pos[0] + ball_frect.size[0] / 2.0
        ball_y = ball_frect.pos[1] + ball_frect.size[1] / 2.0
        opp_y = other_paddle_frect.pos[1] + other_paddle_frect.size[1] / 2.0
    else:
        my_paddle_x = table_size[0] - (
            paddle_frect.pos[0] + paddle_frect.size[0]
        )
        ball_x = table_size[0] - (ball_frect.pos[0] + ball_frect.size[0] / 2.0)
        ball_y = ball_frect.pos[1] + ball_frect.size[1] / 2.0
        opp_y = other_paddle_frect.pos[1] + other_paddle_frect.size[1] / 2.0

    tracker.update_pos((ball_x, ball_y))
    v = tracker.get_v()

    paddle_y_cur = paddle_frect.pos[1] + paddle_frect.size[1] / 2.0
    H = table_size[1]

    if v is None:
        return goto(H / 2.0, paddle_y_cur)

    is_me, final_y, (final_vx, final_vy) = landing_point(
        v,
        (ball_x, ball_y),
        x_max=my_paddle_x,
        y_max=H,
        x_min=0.0,
        y_min=0.0,
    )

    if not is_me:
        target_paddle_y = H / 2.0
    else:
        hit_pos = (my_paddle_x, final_y)
        v_in = (final_vx, final_vy)
        paddle_h = paddle_frect.size[1]
        half_h = paddle_h / 2.0
        opp_half = other_paddle_frect.size[1] / 2.0
        speed_in = length(v_in)

        # 4 个候选：直接上/下、反弹上/下
        corner_defs = {
            "up_direct": (0.0, 0.0),
            "down_direct": (0.0, float(H)),
            "up_bank": (0.0, 2.0 * H),     # 经下墙反弹 -> 上角
            "down_bank": (0.0, -float(H)), # 经上墙反弹 -> 下角
        }

        # 分别求拍位，过滤掉出界的位置
        feasible = {}
        for name, corner in corner_defs.items():
            ang = angle_required(hit_pos, corner)
            ty = pos_required(ang, hit_pos, v_in, paddle_h)
            if (ty - half_h >= -1e-9) and (ty + half_h <= H + 1e-9):
                feasible[name] = ty

        def time_to(corner):
            """球从 hit_pos 沿（展开后的）直线到 corner 的飞行时间。"""
            if speed_in <= 0:
                return float("inf")
            dx = corner[0] - hit_pos[0]
            dy = corner[1] - hit_pos[1]
            dist = math.hypot(dx, dy)
            return dist / (PADDLE_BOUNCE * speed_in)

        def opp_time_to_y(corner_y):
            """对手拍心从 opp_y 到达最接近 corner_y 的可达位置所需时间。"""
            target = min(max(corner_y, opp_half), H - opp_half)
            return abs(opp_y - target) / PADDLE_SPEED

        # 1) 先看两个“直接打角”
        direct_late = []  # 对手来不及的直接角
        for name in ("up_direct", "down_direct"):
            if name not in feasible:
                continue
            corner = corner_defs[name]
            t_ball = time_to(corner)
            t_opp = opp_time_to_y(corner[1])
            if t_opp > t_ball:
                direct_late.append(name)

        target_paddle_y = None

        if direct_late:
            # 有直接角来不及 -> 直接打这个位置
            if len(direct_late) == 2:
                # 两个都来不及，选离对手更远的那个
                if opp_y > H / 2.0:
                    target_paddle_y = feasible["up_direct"]
                else:
                    target_paddle_y = feasible["down_direct"]
            else:
                target_paddle_y = feasible[direct_late[0]]
        else:
            # 2) 两个直接角都来得及（或不可行）-> 反弹一次打远角
            prefer_up = opp_y > H / 2.0  # 对手偏下 -> 上角更远
            primary_bank = "up_bank" if prefer_up else "down_bank"
            alt_bank = "down_bank" if prefer_up else "up_bank"

            if primary_bank in feasible:
                target_paddle_y = feasible[primary_bank]
            elif alt_bank in feasible:
                target_paddle_y = feasible[alt_bank]
            else:
                # 全部不可行 -> 回退到原逻辑（先打远角，出界换另一个直接角）
                if opp_y > H / 2.0:
                    primary_corner = (0.0, 0.0)
                    alt_corner = (0.0, float(H))
                else:
                    primary_corner = (0.0, float(H))
                    alt_corner = (0.0, 0.0)

                angle_req = angle_required(hit_pos, primary_corner)
                ty = pos_required(angle_req, hit_pos, v_in, paddle_h)
                if (ty - half_h < 0.0) or (ty + half_h > H):
                    angle_req = angle_required(hit_pos, alt_corner)
                    ty = pos_required(angle_req, hit_pos, v_in, paddle_h)
                target_paddle_y = ty

    return goto(target_paddle_y, paddle_y_cur)
