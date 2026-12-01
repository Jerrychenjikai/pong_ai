import math
from typing import Optional

# assume player always on the right

MAXX = 1e20
PADDLE_SPEED = 1.0   # 游戏里 Paddle.speed = 1
PADDLE_BOUNCE = 1.2  # 游戏里 paddle_bounce = 1.2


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
) -> tuple[bool, float, tuple[float, float], float]:
    """
    优化版物理仿真器：利用除法计算小球到达墙壁/目标x所需的步数，
    直接批量跨步移动到碰撞前的位置，再模拟碰撞与速度翻转逻辑。
    返回值：(is_me, 预测球心y, 最终速度(vx, vy), 飞行所需总游戏时间/步数)
    """
    vx, vy = v
    if vx == 0:
        return False, ball_pos[1] + ball_size[1] / 2.0, (vx, vy), 0.0

    px, py = ball_pos
    w, h = ball_size
    table_w, table_h = table_size

    is_me = vx > 0
    target_x = my_paddle_x if is_me else 0.0

    speed_mag = length(v)
    inv_move_factor = int(speed_mag)
    move_factor = 1.0 / inv_move_factor if inv_move_factor > 0 else 1.0

    step_vx = vx * move_factor
    step_vy = vy * move_factor

    max_steps = 20000
    steps_count = 0

    while steps_count < max_steps:
        # 1. 检查是否已到达目标 x 坐标
        if is_me and (px + w >= target_x):
            break
        if not is_me and (px <= target_x):
            break

        # 2. 计算到达目标 x 所需的总步数
        dist_x = target_x - (px + w) if is_me else target_x - px
        if (is_me and dist_x <= 0) or (not is_me and dist_x >= 0):
            break
        steps_to_target = math.ceil(dist_x / step_vx)

        # 3. 利用除法计算到达上下墙壁前可连续移动的安全步数
        if step_vy < 0:
            steps_to_wall = int(py / (-step_vy))
        elif step_vy > 0:
            steps_to_wall = int((table_h - (py + h)) / step_vy)
        else:
            steps_to_wall = max_steps

        steps_to_wall = max(0, steps_to_wall)

        # 4. 取最小值，直接批量跨步移动
        n_jump = min(steps_to_wall, steps_to_target)

        if n_jump > 0:
            px += step_vx * n_jump
            py += step_vy * n_jump
            steps_count += n_jump

            if is_me and (px + w >= target_x):
                break
            if not is_me and (px <= target_x):
                break

        # 5. 前进一步进入碰撞判定区
        px += step_vx
        py += step_vy
        steps_count += 1

        # 6. 模拟与上下墙壁的离散碰撞与微步回溯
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

    final_y = py + h / 2.0  # 返回球心 y 坐标
    flight_time = steps_count * move_factor
    return is_me, final_y, (vx, vy), flight_time


def get_bounce_v(
    v_in: tuple[float, float],
    ball_y: float,
    opp_paddle_y: float,
    paddle_h: float,
) -> tuple[float, float]:
    """
    复刻引擎中对手球拍（左侧 x=0，facing=1）击球后的出射速度向量
    """
    rel_dist = (ball_y - opp_paddle_y) / paddle_h
    rel_dist = max(-0.5, min(0.5, rel_dist))
    # 对手在左侧 facing=1, sign = 1 - 2*1 = -1
    theta = -rel_dist * (math.pi / 4.0)

    cos_t, sin_t = math.cos(theta), math.sin(theta)
    vx1 = cos_t * v_in[0] - sin_t * v_in[1]
    vy1 = sin_t * v_in[0] + cos_t * v_in[1]

    vx1 = -vx1

    cos_mt, sin_mt = math.cos(-theta), math.sin(-theta)
    vx_out = cos_mt * vx1 - sin_mt * vy1
    vy_out = sin_mt * vx1 + cos_mt * vy1

    # 引擎对 x 轴向速度的下限保护
    if vx_out < 1.0:
        speed_sq = vx_out**2 + vy_out**2
        sign_y = 1.0 if vy_out >= 0 else -1.0
        vy_out = sign_y * math.sqrt(max(0.0, speed_sq - 1.0))
        vx_out = 1.0

    return (vx_out * PADDLE_BOUNCE, vy_out * PADDLE_BOUNCE)


def get_my_bounce_v(
    v_in: tuple[float, float],
    ball_y: float,
    my_paddle_y: float,
    paddle_h: float,
) -> tuple[float, float]:
    """
    复刻引擎中我方球拍（右侧，facing=0）击球后的出射速度向量
    """
    rel_dist = (ball_y - my_paddle_y) / paddle_h
    rel_dist = max(-0.5, min(0.5, rel_dist))
    # 我方在右侧 facing=0, sign = 1 - 2*0 = 1
    theta = rel_dist * (math.pi / 4.0)

    cos_t, sin_t = math.cos(theta), math.sin(theta)
    vx1 = cos_t * v_in[0] - sin_t * v_in[1]
    vy1 = sin_t * v_in[0] + cos_t * v_in[1]

    vx1 = -vx1

    cos_mt, sin_mt = math.cos(-theta), math.sin(-theta)
    vx_out = cos_mt * vx1 - sin_mt * vy1
    vy_out = sin_mt * vx1 + cos_mt * vy1

    # 引擎对右侧球拍 x 轴向速度的下限保护：v[0]*(2*0-1) < 1  =>  vx_out > -1.0
    if vx_out > -1.0:
        speed_sq = vx_out**2 + vy_out**2
        sign_y = 1.0 if vy_out >= 0 else -1.0
        vy_out = sign_y * math.sqrt(max(0.0, speed_sq - 1.0))
        vx_out = -1.0

    return (vx_out * PADDLE_BOUNCE, vy_out * PADDLE_BOUNCE)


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
) -> tuple[float, bool]:
    """
    计算达到角度所需球拍中心位置，并检测所需偏转角是否在引擎允许的最大 22.5 度范围内。
    返回值：(目标球拍中心y坐标, 角度是否合法/未超限)
    """
    vx_in, vy_in = hit_angle
    alpha_in = math.atan2(vy_in, vx_in)

    dx_out, dy_out = angle_req
    alpha_out = math.atan2(dy_out, dx_out)

    diff = math.pi - alpha_in - alpha_out
    theta = math.atan2(math.sin(diff), math.cos(diff)) / 2.0

    max_theta = math.pi / 8.0
    # 判定所需偏转角是否在物理极限范围内
    is_angle_valid = -max_theta - 1e-9 <= theta <= max_theta + 1e-9

    theta_clamped = max(-max_theta, min(max_theta, theta))
    d_rel = theta_clamped / (math.pi / 4.0)

    ball_y_center = hit_pos[1]
    target_paddle_y_center = ball_y_center - d_rel * racket_length
    return target_paddle_y_center, is_angle_valid


def pong_ai(paddle_frect, other_paddle_frect, ball_frect, table_size):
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

    # 预测球的运行轨迹与到达时间
    is_me, final_y, (final_vx, final_vy), flight_time = landing_point(
        v,
        ball_topleft,
        ball_frect.size,
        my_paddle_x,
        table_size,
    )

    if not is_me:
        # ------------------ 动态前瞻防守/预定位策略（升级为21点采样） ------------------
        max_opp_dist = PADDLE_SPEED * flight_time
        opp_h = other_paddle_frect.size[1]
        opp_half = opp_h / 2.0

        opp_y_min = max(opp_half, opp_y - max_opp_dist)
        opp_y_max = min(H - opp_half, opp_y + max_opp_dist)

        hit_y_min = max(opp_y_min, final_y - opp_half)
        hit_y_max = min(opp_y_max, final_y + opp_half)

        if hit_y_min <= hit_y_max:
            ball_h = ball_frect.size[1]
            opp_ball_topleft = (0.0, final_y - ball_h / 2.0)
            ret_y_list = []

            num_samples = 21
            for i in range(num_samples):
                if hit_y_min == hit_y_max:
                    y_opp = hit_y_min
                else:
                    y_opp = hit_y_min + (hit_y_max - hit_y_min) * (i / (num_samples - 1))
                v_out = get_bounce_v(
                    (final_vx, final_vy), final_y, y_opp, opp_h
                )
                _, ret_y, _, _ = landing_point(
                    v_out,
                    opp_ball_topleft,
                    ball_frect.size,
                    my_paddle_x,
                    table_size,
                )
                ret_y_list.append(ret_y)

            min_ret_y = min(ret_y_list)
            max_ret_y = max(ret_y_list)
            target_paddle_y = (min_ret_y + max_ret_y) / 2.0
        else:
            target_paddle_y = H / 2.0
        # ---------------------------------------------------------------------------

    else:
        # ------------------ 我方进攻击球决策逻辑 ------------------
        hit_pos = (my_paddle_x, final_y)
        v_in = (final_vx, final_vy)
        paddle_h = paddle_frect.size[1]
        half_h = paddle_h / 2.0

        corner_defs = {
            "up_direct": (0.0, 0.0),
            "down_direct": (0.0, float(H)),
            "up_bank": (0.0, 2.0 * H),
            "down_bank": (0.0, -float(H)),
        }

        # 1. 严格筛选真正的可行路线 (角度未超限 AND 球拍未越界)
        feasible = {}
        for name, corner in corner_defs.items():
            ang = angle_required(hit_pos, corner)
            ty, is_angle_valid = pos_required(ang, hit_pos, v_in, paddle_h)
            if is_angle_valid and (ty - half_h >= -1e-9) and (ty + half_h <= H + 1e-9):
                feasible[name] = ty

        def time_to(corner):
            speed_in = length(v_in)
            if speed_in <= 0:
                return float("inf")
            dx = corner[0] - hit_pos[0]
            dy = corner[1] - hit_pos[1]
            dist = length((dx, dy))
            return dist / (PADDLE_BOUNCE * speed_in)

        def opp_time_to_y(corner_y):
            opp_half = other_paddle_frect.size[1] / 2.0
            target = min(max(corner_y, opp_half), H - opp_half)
            return abs(opp_y - target) / PADDLE_SPEED

        # 2. 优选打法：直击对方赶不及拦截的角落
        direct_late = []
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
            if len(direct_late) == 2:
                if opp_y > H / 2.0:
                    target_paddle_y = feasible["up_direct"]
                else:
                    target_paddle_y = feasible["down_direct"]
            else:
                target_paddle_y = feasible[direct_late[0]]
        else:
            # 3. 次选打法：折线反弹打法
            prefer_up = opp_y > H / 2.0
            primary_bank = "up_bank" if prefer_up else "down_bank"
            alt_bank = "down_bank" if prefer_up else "up_bank"

            if primary_bank in feasible:
                target_paddle_y = feasible[primary_bank]
            elif alt_bank in feasible:
                target_paddle_y = feasible[alt_bank]

        # 4. 保底策略：在可触球范围内均匀采样 21 点，选离对方最远的出球点
        if target_paddle_y is None:
            min_y = max(half_h, final_y - half_h)
            max_y = min(H - half_h, final_y + half_h)

            if min_y <= max_y:
                best_ty = (min_y + max_y) / 2.0
                max_dist = -1.0
                num_samples = 21
                ball_w, ball_h = ball_frect.size
                ball_topleft_at_hit = (my_paddle_x - ball_w, final_y - ball_h / 2.0)

                for i in range(num_samples):
                    ty_cand = min_y + (max_y - min_y) * (i / (num_samples - 1))
                    v_out = get_my_bounce_v(v_in, final_y, ty_cand, paddle_h)
                    _, ret_y, _, _ = landing_point(
                        v_out,
                        ball_topleft_at_hit,
                        ball_frect.size,
                        my_paddle_x,
                        table_size,
                    )
                    dist = abs(ret_y - opp_y)
                    if dist > max_dist:
                        max_dist = dist
                        best_ty = ty_cand
                target_paddle_y = best_ty
            else:
                target_paddle_y = H / 2.0
        # -----------------------------------------------------------

    return goto(target_paddle_y, paddle_y_cur)