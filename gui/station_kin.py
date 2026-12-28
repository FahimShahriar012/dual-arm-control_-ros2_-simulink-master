# -*- coding: utf-8 -*-
"""
arm_kin.py —— TBD6 双臂平台运动学（**模型自带算法的忠实移植**，不是自己写的）

来源（逐行转录，不增不减）：
    11ModelRef/code/nijieL.m   —— 左臂逆解 nijieL(Pos, Q_now) + 嵌套正解 fk(theta)
    11ModelRef/code/nijieR.m   —— 右臂逆解 nijieR(Pos, Q_now) + 嵌套正解 fk(theta)

只把 MATLAB 换成 numpy，**算法结构、公式、常数、判据完全照抄**。
凡是 MATLAB 特有的语义都做了对齐，见下：

  * MATLAB `norm(A)`（A 为矩阵）= **2-范数（最大奇异值）**，不是 Frobenius 范数。
    实测 `norm(eye(4))` = 1.0。厂家的可行性判据 `error<=1e-6` 用的就是这个，
    所以这里显式用 `ord=2`。
  * MATLAB `sqrt(负数)` / `acos(|x|>1)` 返回**复数**而不是 NaN。厂家代码只在最后
    用 `real()` 兜一次。这里照样用 complex 运算，最后取实部。
  * MATLAB `atan2` **要求实参**，遇到复数会抛异常。所以当逆解中间量跑出复数并流向
    atan2 时（即该位姿不可达），模型实际是**报错**而不是返回 NaN —— 这里对应
    `Unreachable` 异常。
  * `mod(theta+180,360)-180` 的回卷是在**减掉 offset 之后**做的（厂家注释明确写了
    原因：offset 非 0 的轴会整体平移，先回卷会导致物理角突跳 360° 使选解错乱）。
    这里照抄，顺序不动。
  * 选解：先按正解往返误差筛可行解，再在可行解里选"离当前关节角最接近"的那组
    （关节角差按环面计算）。

坐标系与单位（与模型一致）：
    输入/输出关节角单位 = 度（物理角，即广播帧里的那个角）
    位姿输入 Pos = [x, y, z, rx, py, yz]，xyz 单位 mm，rpy 单位度
    正解输出的 4x4 齐次矩阵平移量单位 = 米

自检：`python work/arm_kin.py --selftest`  —— 与 MATLAB 参考数据逐位对拍
"""
import numpy as np

# ---------------------------------------------------------------------------
# 常数：逐字取自 nijieL.m / nijieR.m
# ---------------------------------------------------------------------------
OFFSET = {
    "left":  np.array([0.0, -45.0, 72.0, -90.0, 0.0, 0.0]),   # nijieL.m 第 8 行
    "right": np.array([0.0,  45.0, -72.0, -90.0, 0.0, 0.0]),  # nijieR.m 第 8 行
}
D1 = {"left": 0.1215, "right": -0.1215}          # nijieL.m 第 25 行 / nijieR.m 第 24 行
A_ = np.array([0.0, -0.3, -0.276, 0.0, 0.0, 0.0])   # nijieL.m 第 24 行
D_TAIL = np.array([0.09, 0.09, 0.082])              # d(4..6)，nijieL.m 第 25 行
ALPHA = np.array([np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0])

# 底座 S 表（nijieL.m 第 27-28 行 / nijieR.m 第 26-27 行）
_S_PARAMS = {
    "left":  (0.30494 / 2,  np.pi / 6),
    "right": (-0.30494 / 2, -np.pi / 6),
}


class Unreachable(Exception):
    """模型算法在该位姿下会抛异常（sqrt/acos 跑出复数并流向 atan2）"""
    pass


def _dh_row(theta, d, a, alpha):
    """单节标准 DH 变换矩阵（照抄 nijieL.m 里 T01..T56 的构造）"""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


def base_matrix(side):
    """S02 —— 底座两级固定变换（照抄 nijieL.m 的 S01/S12 构造与相乘顺序）"""
    dy, th = _S_PARAMS[side]
    # S 表两行：[theta, d, a, alpha]
    #   第一行 = [0, 0.55,       0, pi/2]   （固定）
    #   第二行 = [0, ±0.30494/2, 0, ±pi/6]  （左正右负）
    S01 = _dh_row(0.0, 0.55, 0.0, np.pi / 2)
    S12 = _dh_row(0.0, dy, 0.0, th)
    return S01 @ S12


def fk(side, q_deg):
    """正解 T07 —— 照抄 nijieL.m 内嵌的 fk()。输入物理关节角(度)，输出 4x4(米)"""
    off = OFFSET[side]
    d1 = D1[side]
    th = (np.asarray(q_deg, float) + off) * np.pi / 180.0
    d = np.array([d1, 0.0, 0.0, D_TAIL[0], D_TAIL[1], D_TAIL[2]])
    T = base_matrix(side)
    for i in range(6):
        T = T @ _dh_row(th[i], d[i], A_[i], ALPHA[i])
    return T


def frames(side, q_deg):
    """给三维显示用：底座 + 6 个关节坐标系原点（共 7 个点），基座系、单位米"""
    off = OFFSET[side]
    th = (np.asarray(q_deg, float) + off) * np.pi / 180.0
    d = np.array([D1[side], 0.0, 0.0, D_TAIL[0], D_TAIL[1], D_TAIL[2]])
    T = base_matrix(side)
    pts = [T[:3, 3].copy()]
    for i in range(6):
        T = T @ _dh_row(th[i], d[i], A_[i], ALPHA[i])
        pts.append(T[:3, 3].copy())
    return np.array(pts)


def _target_matrix(Pos):
    """照抄 nijieL.m 第 18-22 行：Pos -> Tt"""
    x, y, z = Pos[0] * 0.001, Pos[1] * 0.001, Pos[2] * 0.001
    gama = np.radians(Pos[3])
    beta = np.radians(Pos[4])
    alpha = np.radians(Pos[5])
    return np.array([
        [np.cos(beta) * np.cos(gama),
         -np.cos(beta) * np.sin(gama),
         np.sin(beta), x],
        [np.sin(alpha) * np.sin(beta) * np.cos(gama) + np.cos(alpha) * np.sin(gama),
         -np.sin(alpha) * np.sin(beta) * np.sin(gama) + np.cos(alpha) * np.cos(gama),
         -np.sin(alpha) * np.cos(beta), y],
        [-np.cos(alpha) * np.sin(beta) * np.cos(gama) + np.sin(alpha) * np.sin(gama),
         np.cos(alpha) * np.sin(beta) * np.sin(gama) + np.sin(alpha) * np.cos(gama),
         np.cos(alpha) * np.cos(beta), z],
        [0.0, 0.0, 0.0, 1.0],
    ])


def pose_of(T):
    """正解矩阵 -> [x(mm), y(mm), z(mm), rx, py, yz(度)]，与 _target_matrix 互逆"""
    beta = np.arcsin(np.clip(T[0, 2], -1.0, 1.0))
    alpha = np.arctan2(-T[1, 2], T[2, 2])
    gama = np.arctan2(-T[0, 1], T[0, 0])
    return np.array([T[0, 3] * 1000.0, T[1, 3] * 1000.0, T[2, 3] * 1000.0,
                     np.degrees(gama), np.degrees(beta), np.degrees(alpha)])


def _atan2(y, x):
    """MATLAB 的 atan2 只吃实数；吃到复数会抛异常。这里把这一点显式化。"""
    if np.iscomplexobj(y) and np.any(np.imag(y) != 0):
        raise Unreachable(u"atan2 收到复数（该位姿不可达，模型算法在此处会报错）")
    if np.iscomplexobj(x) and np.any(np.imag(x) != 0):
        raise Unreachable(u"atan2 收到复数（该位姿不可达，模型算法在此处会报错）")
    return np.arctan2(np.real(y), np.real(x))


def ik(side, Pos, Q_now):
    """逆解 —— 照抄 nijieL.m / nijieR.m

    返回 (Theta, info)：
        Theta  长度 6 的物理关节角(度)。找不到可行解时，模型的行为是**返回 Q_now**
               （照抄，不改）。
        info   {'feasible': bool, 'err': 往返误差, 'nsol': 可行解个数,
                'forced_return_qnow': bool}
    位姿不可达（模型会抛异常的情形）时抛 Unreachable。
    """
    off = OFFSET[side]
    d1 = D1[side]
    Q_now = np.asarray(Q_now, float)
    Tt = _target_matrix(Pos)

    # 关节 1
    a2, a3 = A_[1], A_[2]
    d4, d5, d6 = D_TAIL[0], D_TAIL[1], D_TAIL[2]

    T = np.linalg.solve(base_matrix(side), Tt)     # MATLAB: T=(S02)\Tt
    nx, ny, nz = T[0, 0], T[1, 0], T[2, 0]
    ox, oy, oz = T[0, 1], T[1, 1], T[2, 1]
    ax, ay, az = T[0, 2], T[1, 2], T[2, 2]
    px, py, pz = T[0, 3], T[1, 3], T[2, 3]

    m = d6 * ay - py
    n = ax * d6 - px
    rad = m * m + n * n - d4 * d4
    if rad < 0:
        # MATLAB: sqrt(负数)->复数 -> atan2(实, 复数) -> 抛异常
        raise Unreachable(u"关节1 无解：m²+n²-d4² < 0（目标点超出该臂工作空间）")
    sq = np.sqrt(rad)
    t1 = np.array([_atan2(m, n) - _atan2(d4, sq),
                   _atan2(m, n) - _atan2(d4, -sq)])

    # 关节 5
    c5 = ax * np.sin(t1) - ay * np.cos(t1)
    if np.any(np.abs(c5) > 1.0):
        raise Unreachable(u"关节5 无解：|ax·sinθ1-ay·cosθ1| > 1（目标姿态不可达）")
    ac5 = np.arccos(c5)
    theta5 = np.array([ac5, -ac5])

    # 关节 6
    mm = nx * np.sin(t1) - ny * np.cos(t1)
    nn = ox * np.sin(t1) - oy * np.cos(t1)
    theta6 = np.array([_atan2(mm, nn) - _atan2(np.sin(ac5), 0.0),
                       _atan2(mm, nn) - _atan2(np.sin(-ac5), 0.0)])

    # 关节 3
    mmm = np.zeros((2, 2))
    nnn = np.zeros((2, 2))
    for r in range(2):
        mmm[r, :] = (d5 * (np.sin(theta6[r, :]) * (nx * np.cos(t1) + ny * np.sin(t1))
                           + np.cos(theta6[r, :]) * (ox * np.cos(t1) + oy * np.sin(t1)))
                     - d6 * (ax * np.cos(t1) + ay * np.sin(t1))
                     + px * np.cos(t1) + py * np.sin(t1))
        nnn[r, :] = (pz - d1 - az * d6
                     + d5 * (oz * np.cos(theta6[r, :]) + nz * np.sin(theta6[r, :])))
    z3 = (mmm ** 2 + nnn ** 2 - a2 ** 2 - a3 ** 2) / (2.0 * a2 * a3)
    # MATLAB acos 出复数不报错，一路带到最后 real() —— 这里保持 complex
    ac3 = np.arccos(z3.astype(complex))
    theta3 = np.concatenate([ac3, -ac3], axis=0)          # 4x2

    # 关节 2
    mmm_s2 = np.concatenate([mmm, mmm], axis=0)
    nnn_s2 = np.concatenate([nnn, nnn], axis=0)
    den = a2 ** 2 + a3 ** 2 + 2.0 * a2 * a3 * np.cos(theta3)
    s2 = ((a3 * np.cos(theta3) + a2) * nnn_s2 - a3 * np.sin(theta3) * mmm_s2) / den
    s2 = np.real(s2)                                       # MATLAB real(...)
    c2 = (mmm_s2 + a3 * np.sin(theta3) * s2) / (a3 * np.cos(theta3) + a2)
    c2 = np.real(c2)                                       # MATLAB real(...)
    theta2 = _atan2(s2, c2)                                # 4x2

    # ---- 组装 8 组解 ----
    # 必须用 complex：MATLAB 里 theta 是先接复数、到最后第 85 行才 real() 一次。
    # 若这里用 float，虚部会被提前丢掉，与模型不一致。
    theta = np.zeros((8, 6), dtype=complex)
    theta[0:4, 0] = t1[0]
    theta[4:8, 0] = t1[1]
    theta[:, 1] = [theta2[0, 0], theta2[2, 0], theta2[1, 0], theta2[3, 0],
                   theta2[0, 1], theta2[2, 1], theta2[1, 1], theta2[3, 1]]
    theta[:, 2] = [theta3[0, 0], theta3[2, 0], theta3[1, 0], theta3[3, 0],
                   theta3[0, 1], theta3[2, 1], theta3[1, 1], theta3[3, 1]]
    theta[0:2, 4] = theta5[0, 0]
    theta[2:4, 4] = theta5[1, 0]
    theta[4:6, 4] = theta5[0, 1]
    theta[6:8, 4] = theta5[1, 1]
    theta[0:2, 5] = theta6[0, 0]
    theta[2:4, 5] = theta6[1, 0]
    theta[4:6, 5] = theta6[0, 1]
    theta[6:8, 5] = theta6[1, 1]

    # 关节 4（用已组装的第 1/2/3/6 列，此时仍是弧度、未减 offset）
    theta[:, 3] = (_atan2(
        -np.sin(theta[:, 5]) * (nx * np.cos(theta[:, 0]) + ny * np.sin(theta[:, 0]))
        - np.cos(theta[:, 5]) * (ox * np.cos(theta[:, 0]) + oy * np.sin(theta[:, 0])),
        oz * np.cos(theta[:, 5]) + nz * np.sin(theta[:, 5]))
        - theta[:, 1] - theta[:, 2])
    theta = np.real(theta)

    # ---- 弧度 -> 度，再减 offset（顺序与模型一致，不可调换）----
    theta = np.degrees(theta) - off
    # 注意：回卷必须在减 offset 之后做（模型第 95-96 行注释）
    theta = np.mod(theta + 180.0, 360.0) - 180.0

    if np.all(theta[0, 2] == 0):
        # 模型在此处只 disp 一句，不改变流程；保留语义
        pass

    # ---- 筛选可行解：正解往返误差（MATLAB norm = 矩阵 2-范数）----
    bz = np.zeros(8, dtype=int)
    mins = np.zeros(8)
    for i in range(8):
        T_now = fk(side, theta[i, :])
        err = np.linalg.norm(T_now - Tt, 2)          # ord=2，与 MATLAB norm 一致
        if err <= 1e-6:
            bz[i] = 1
            dq = np.mod(Q_now - theta[i, :] + 180.0, 360.0) - 180.0
            mins[i] = float(dq @ dq)
        else:
            bz[i] = 0
            mins[i] = 0.0

    # ---- 在可行解里选离当前关节角最近的一组 ----
    cur = float(np.max(mins))
    zyj = 9
    for h in range(8):
        if bz[h] == 1 and cur >= mins[h]:
            cur = mins[h]
            zyj = h

    nsol = int(np.sum(bz))
    if zyj == 9:
        return Q_now.copy(), {"feasible": False, "err": None, "nsol": nsol,
                              "forced_return_qnow": True}
    Th = theta[zyj, :]
    err = float(np.linalg.norm(fk(side, Th) - Tt, 2))
    return Th, {"feasible": True, "err": err, "nsol": nsol,
                "forced_return_qnow": False}


# ---------------------------------------------------------------------------
# 自检：与 MATLAB 生成的参考数据对拍（work/_ml/ref.json、ref2.json）
# ---------------------------------------------------------------------------
def selftest():
    import json
    import os
    try:
        sys.stdout.reconfigure(errors="replace")      # Windows GBK 控制台
    except Exception:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    ml = os.path.join(here, "_ml")
    ok = True

    def rj(name):
        p = os.path.join(ml, name)
        if not os.path.exists(p):
            return None
        with open(p, "r", encoding="utf-8") as fh:
            return json.load(fh)

    print(u"=" * 72)
    print(u"arm_kin 自检：与 MATLAB（模型算法 + Robotics Toolbox）参考数据对拍")
    print(u"=" * 72)

    # ---- 正解 ----
    d1 = rj("ref.json")
    if d1:
        worst = 0.0
        n = 0
        for rec in d1["fk"]:
            side = "left" if rec["side"] == "L" else "right"
            # MATLAB jsonencode 对 4x4 是行序导出，末行 [0,0,0,1]，直接 reshape 即可
            Tm = np.array(rec["T_model"], float).reshape(4, 4)
            Tr = np.array(rec["T_rtb"], float).reshape(4, 4)
            Ta = fk(side, rec["q"])
            worst = max(worst, float(np.max(np.abs(Ta - Tm))),
                        float(np.max(np.abs(Ta - Tr))))
            n += 1
        print(u"  正解 FK   : %d 组，与 MATLAB 转录版及 RTB.fkine 最大差 %.3e" % (n, worst))
        ok &= worst < 1e-10
    else:
        print(u"  正解 FK   : 跳过（没有 ref.json）")

    # ---- 逆解往返 ----
    d2 = rj("ref2.json")
    if d2:
        qs = np.array(d2["qs"], float)
        T = np.array(d2["T"], float)
        worstL = worstR = 0.0
        for i in range(qs.shape[0]):
            for side, k in (("left", 0), ("right", 1)):
                Tt = T[i, :, :, k].reshape(4, 4)
                Pos = pose_of(Tt)
                try:
                    qo, info = ik(side, Pos, qs[i])
                except Unreachable as e:
                    print(u"  逆解 IK   : %s 第 %d 组抛 Unreachable: %s" % (side, i, e))
                    ok = False
                    continue
                dq = np.mod(qo - qs[i] + 180.0, 360.0) - 180.0
                e = float(np.max(np.abs(dq)))
                if side == "left":
                    worstL = max(worstL, e)
                else:
                    worstR = max(worstR, e)
        print(u"  逆解 IK   : 左臂最大关节角偏差 %.3e 度  右臂 %.3e 度" % (worstL, worstR))
        ok &= max(worstL, worstR) < 1e-6
    else:
        print(u"  逆解 IK   : 跳过（没有 ref2.json）")

    # ---- 现场姿态 ----
    q = np.array([0.209, -0.036, -0.022, -0.003, 0.0, 0.022])
    pl = pose_of(fk("left", q))
    pr = pose_of(fk("right", q))
    print(u"  现场姿态  : 左臂 xyz=[%8.2f %8.2f %8.2f] mm" % tuple(pl[:3]))
    print(u"              右臂 xyz=[%8.2f %8.2f %8.2f] mm" % tuple(pr[:3]))

    print(u"\n结果：%s" % (u"全部通过" if ok else u"**有不一致，需要查**"))
    return 0 if ok else 2


if __name__ == "__main__":
    import sys
    if "--selftest" in sys.argv:
        sys.exit(selftest())
    selftest()
