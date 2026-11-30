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
    ball_pos: tuple[float, float],
    ball_size: tuple[float, float],
    my_paddle_x: float,
    table_size: tuple[float, float],
) -> tuple[bool, float, tuple[float, float]]:
    """
    轻量级离散物理仿真器：完全复刻 PongAIvsAI 引擎的微步退回与离散碰撞逻辑，
    彻底解决高速球因为非连续步进量化导致的落点预测偏差问题。
    """
    vx, vy = v
    if vx == 0:
        return False, ball_pos[1] + ball_size[1] / 2.0, (vx, vy)

    px, py = ball_pos
    w, h = ball_size
    table_w, table_h = table_size

    is_me = vx > 0
    target_x = my_paddle_x if is_me else 0.0

    # 复用 length 计算速度模长与微步因子
    speed_mag = length(v)
    inv_move_factor = int(speed_mag)
    move_factor = 1.0 / inv_move_factor if inv_move_factor > 0 else 1.0

    step_vx = vx * move_factor
    step_vy = vy * move_factor

    max_steps = 20000

    for _ in range(max_steps):
        # 判定球是否到达己方/对方底线 x 坐标
        if is_me and (px + w >= target_x):
            break
        if not is_me and (px <= target_x):
            break

        # 1. 模拟与上下墙壁的离散碰撞与微步回溯 (100% 对齐 PongAIvsAI 引擎)
        hit_top = py < 0
        hit_bottom = (py + h) > table_h

        if hit_top or hit_bottom:
            c = 0
            dx_back = -0.1 * step_vx
            dy_back = -0.1 * step_vy
            while (py < 0) or ((py + h) > table_h):
                px += dx_back
                py += dy_back
                c += 1

            # 翻转 y 方向速度
            step_vy = -step_vy
            vy = -vy

            dx_fwd = 0.1 * step_vx
            dy_fwd = 0.1 * step_vy
            while c > 0 or (py < 0) or ((py + h) > table_h):
                px += dx_fwd
                py += dy_fwd
                c -= 1
        else:
            px += step_vx
            py += step_vy

    final_y = py + h / 2.0  # 返回球心 y 坐标
    return is_me, final_y, (vx, vy)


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


PADDLE_SPEED = 1.0   # 游戏里 Paddle.speed = 1
PADDLE_BOUNCE = 1.2  # 游戏里 paddle_bounce = 1.2


def pong_ai(paddle_frect, other_paddle_frect, ball_frect, table_size):
    # Determine side: player on right if paddle_x > table_width / 2
    is_right = paddle_frect.pos[0] > table_size[0] / 2.0

    if is_right:
        my_paddle_x = paddle_frect.pos[0]
        ball_center_x = ball_frect.pos[0] + ball_frect.size[0] / 2.0
        ball_center_y = ball_frect.pos[1] + ball_frect.size[1] / 2.0
        ball_topleft = (ball_frect.pos[0], ball_frect.pos[1])
        opp_y = other_paddle_frect.pos[1] + other_paddle_frect.size[1] / 2.0
    else:
        my_paddle_x = table_size[0] - (
            paddle_frect.pos[0] + paddle_frect.size[0]
        )
        ball_center_x = table_size[0] - (ball_frect.pos[0] + ball_frect.size[0] / 2.0)
        ball_center_y = ball_frect.pos[1] + ball_frect.size[1] / 2.0
        ball_topleft = (
            table_size[0] - (ball_frect.pos[0] + ball_frect.size[0]),
            ball_frect.pos[1],
        )
        opp_y = other_paddle_frect.pos[1] + other_paddle_frect.size[1] / 2.0

    tracker.update_pos((ball_center_x, ball_center_y))
    v = tracker.get_v()

    paddle_y_cur = paddle_frect.pos[1] + paddle_frect.size[1] / 2.0
    H = table_size[1]

    if v is None:
        return goto(H / 2.0, paddle_y_cur)

    # 调用离散物理仿真版 landing_point
    is_me, final_y, (final_vx, final_vy) = landing_point(
        v,
        ball_topleft,
        ball_frect.size,
        my_paddle_x,
        table_size,
    )

    if not is_me:
        target_paddle_y = H / 2.0
    else:
        hit_pos = (my_paddle_x, final_y)
        v_in = (final_vx, final_vy)
        paddle_h = paddle_frect.size[1]
        half_h = paddle_h / 2.0
        opp_half = other_paddle_frect.size[1] / 2.0
        speed_in = length(v_in)  # 复用 length 辅助函数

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
            dist = length((dx, dy))  # 复用 length 辅助函数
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
                # 全部不可行 -> 回退到原逻辑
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

