# coding: utf-8
"""DOFBOT 本地正运动学与辅助求解

关节参数与 dofbot_moveit/urdf/dofbot.urdf 一致（已用 IK 服务输出样本校验：
IK 反解出的关节角经本 FK 计算后，夹爪尖端 TCP 落在 IK 目标 (x, y, 0) 上，误差 < 1.5mm）。
输入舵机角度 [j1..j5]（度，90 为 URDF 零位）。
"""

import math

# 夹爪长度（米），与 dofbot_server.cpp 中 tool_param 一致
TOOL_LEN = 0.12

# 与 dofbot.urdf 一致的关节链：(origin xyz, origin rpy)，旋转轴均为 z
JOINT_DEFS = (
    ((0.0, 0.0, 0.064), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0435), (0.0, 1.5708, 0.0)),
    ((-0.08285, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ((-0.08285, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ((-0.07385, -0.00215, 0.0), (0.0, -1.5708, 0.0)),
)


def _mat_mul(a, b):
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def _trans(x, y, z):
    return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


def _rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return [[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]]


def _rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]]


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]


def _rpy(r, p, y):
    # URDF 固定轴 rpy：R = Rz(yaw) * Ry(pitch) * Rx(roll)
    return _mat_mul(_rot_z(y), _mat_mul(_rot_y(p), _rot_x(r)))


def fk_tip(servo_joints5):
    """输入舵机角度 [j1..j5]（度），返回夹爪尖端 TCP 在基座坐标系下的 (x, y, z)，单位米"""
    m = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    for i in range(5):
        xyz, rpy = JOINT_DEFS[i]
        q = math.radians(float(servo_joints5[i]) - 90.0)
        m = _mat_mul(m, _mat_mul(_trans(*xyz), _mat_mul(_rpy(*rpy), _rot_z(q))))
    tx, ty, tz = 0.0, 0.0, TOOL_LEN
    return (
        m[0][0] * tx + m[0][1] * ty + m[0][2] * tz + m[0][3],
        m[1][0] * tx + m[1][1] * ty + m[1][2] * tz + m[1][3],
        m[2][0] * tx + m[2][1] * ty + m[2][2] * tz + m[2][3],
    )


def _solve3(a, b):
    """3x3 线性方程组高斯消元"""
    m = [list(a[i]) + [b[i]] for i in range(3)]
    for i in range(3):
        p = max(range(i, 3), key=lambda r: abs(m[r][i]))
        m[i], m[p] = m[p], m[i]
        if abs(m[i][i]) < 1e-12:
            raise ValueError("singular")
        d = m[i][i]
        for j in range(i, 4):
            m[i][j] /= d
        for r in range(3):
            if r == i:
                continue
            f = m[r][i]
            for j in range(i, 4):
                m[r][j] -= f * m[i][j]
    return [m[i][3] for i in range(3)]


def lift_tip(servo5, height):
    """保持夹爪尖端 xy 不变，把它竖直抬高 height（米）；只调整 j2/j3/j4。
    数值求解本地 FK（带阻尼高斯-牛顿），失败返回 None。"""
    if abs(height) <= 1e-5:
        return [float(v) for v in servo5[:5]]
    p0 = fk_tip(servo5)
    goal = (p0[0], p0[1], p0[2] + height)
    j = [float(v) for v in servo5[:5]]
    for _ in range(15):
        p = fk_tip(j)
        err = (goal[0] - p[0], goal[1] - p[1], goal[2] - p[2])
        if math.sqrt(sum(e * e for e in err)) < 1e-4:
            break
        eps = 0.1
        jac = [[0.0] * 3 for _ in range(3)]
        for col, idx in enumerate((1, 2, 3)):
            jj = list(j)
            jj[idx] += eps
            p1 = fk_tip(jj)
            for r in range(3):
                jac[r][col] = (p1[r] - p[r]) / eps
        lam = 1e-5
        jtj = [
            [
                sum(jac[r][a] * jac[r][b] for r in range(3)) + (lam if a == b else 0.0)
                for b in range(3)
            ]
            for a in range(3)
        ]
        jte = [sum(jac[r][a] * err[r] for r in range(3)) for a in range(3)]
        try:
            d = _solve3(jtj, jte)
        except ValueError:
            return None
        j[1] += d[0]
        j[2] += d[1]
        j[3] += d[2]
        if any(j[k] < 0 or j[k] > 180 for k in (1, 2, 3)):
            return None
    p = fk_tip(j)
    if math.sqrt(sum((p[r] - goal[r]) ** 2 for r in range(3))) > 0.002:
        return None
    return j + [float(servo5[4])]
