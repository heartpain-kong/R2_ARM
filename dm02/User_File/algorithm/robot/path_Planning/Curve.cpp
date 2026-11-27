#include "curve.h"
#include "math.h"


void bezier3D_cubic::cout
    (const fp32 &__Time,const fp32 __GSSP1[3],const fp32 __GSSP2[3],const fp32 __GSSP3[3],const fp32 __GSSP4[3])
{
    static fp32 __Time2,__Time3,__Time_n1,__Time_n2,__Time_n3;
    __Time_n1=1-__Time;
    __Time_n2 = __Time_n1*__Time_n1;
    __Time_n3 = __Time_n2*__Time_n1;
    __Time2 =   __Time*__Time;
    __Time3 = __Time2*__Time;

    x = __Time_n3*__GSSP1[0]+3*__Time_n2*__Time*__GSSP2[0]+3*__Time_n1*__Time2*__GSSP3[0]+__Time3*__GSSP4[0];
    y = __Time_n3*__GSSP1[1]+3*__Time_n2*__Time*__GSSP2[1]+3*__Time_n1*__Time2*__GSSP3[1]+__Time3*__GSSP4[1];
    z = __Time_n3*__GSSP1[2]+3*__Time_n2*__Time*__GSSP2[2]+3*__Time_n1*__Time2*__GSSP3[2]+__Time3*__GSSP4[2];

}

/* ================== 梯形速度规划器实现 ================== */

/**
 * @brief 初始化梯形速度规划
 *
 * 根据总时间、最大速度和加速度计算加速段和减速段的切换时间点
 * 如果距离太短无法达到最大速度, 则形成三角形速度曲线(无匀速段)
 */
void Class_Trapezoid::Init(fp32 __T_total, fp32 __V_max, fp32 __Accel)
{
    T_total = __T_total;
    V_max = __V_max;
    accel = __Accel;

    /* 加速到 V_max 所需时间 */
    fp32 ta = V_max / accel;

    /* 加速段走过的位移 (三角形面积的一半 = 0.5 * accel * ta^2) */
    fp32 sa = 0.5f * accel * ta * ta;

    /* 总位移为1.0, 如果加速+减速总位移超过1.0, 退化为三角形 */
    if (sa > 0.5f)
    {
        /* 退化为三角形: 加速段直接到中点然后减速 */
        ta = sqrt(1.0f / accel);
        t1 = ta;
        t2 = ta;
    }
    else
    {
        /* 三段式: 加速-匀速-减速 */
        t1 = ta;
        t2 = T_total - ta;
        if (t2 < t1) t2 = t1;
    }

    /* 重置状态 */
    t_now = 0.0f;
    s = 0.0f;
    v = 0.0f;
    finished = false;
}

/**
 * @brief 重置梯形速度规划器
 */
void Class_Trapezoid::Reset(void)
{
    t_now = 0.0f;
    s = 0.0f;
    v = 0.0f;
    finished = false;
}

/**
 * @brief 梯形速度规划更新
 *
 * 每个控制周期调用一次, 返回当前归一化位置 s ∈ [0, 1]
 * 三段位移公式:
 *   加速段: s = 0.5*accel*t²                       (t ∈ [0, t1])
 *   匀速段: s = sa + V_max*(t - t1)                (t ∈ [t1, t2])
 *   减速段: s = 1 - 0.5*accel*(T_total - t)²       (t ∈ [t2, T_total])
 */
fp32 Class_Trapezoid::Update(fp32 __dt)
{
    if (finished) return 1.0f;

    t_now += __dt;
    if (t_now >= T_total)
    {
        s = 1.0f;
        v = 0.0f;
        finished = true;
        return s;
    }

    if (t_now <= t1)
    {
        /* 加速段: s = 0.5 * accel * t² */
        s = 0.5f * accel * t_now * t_now;
        v = accel * t_now;
    }
    else if (t_now <= t2)
    {
        /* 匀速段 */
        fp32 sa = 0.5f * accel * t1 * t1;
        s = sa + V_max * (t_now - t1);
        v = V_max;
    }
    else
    {
        /* 减速段: s = 1 - 0.5 * accel * (T_total - t)² */
        fp32 t_remain = T_total - t_now;
        s = 1.0f - 0.5f * accel * t_remain * t_remain;
        v = accel * t_remain;
    }

    return s;
}

/* ================== S形速度规划器实现 ================== */

/**
 * @brief 初始化S形速度规划
 *
 * 计算7段式S曲线各阶段时间点:
 *   ① 加加速 (jerk>0, accel从0到+Accel)
 *   ② 匀加速 (accel=+Accel恒定)
 *   ③ 减加速 (jerk<0, accel从+Accel到0)
 *   ④ 匀速   (v = V_max)
 *   ⑤~⑦ 减速段(对称于①~③)
 */
void Class_S_Curve::Init(fp32 __T_total, fp32 __V_max, fp32 __Accel, fp32 __Jerk)
{
    T_total = __T_total;
    V_max = __V_max;
    accel_max = __Accel;
    jerk = __Jerk;

    /* 加加速段时间 = accel_max / jerk */
    fp32 Ta = accel_max / jerk;

    /* 加速段总时间 = 2*Ta (无匀加速段) */
    /* 加加速段结束速度 = 0.5*jerk*Ta^2 = 0.5*accel_max*Ta */
    fp32 v_half = 0.5f * accel_max * Ta;

    /* 经过加加速+减加速后的总速度增量 = 2 * v_half = accel_max * Ta */
    fp32 v_acc = accel_max * Ta;

    /* 加加速段位移 */
    fp32 s_a1 = jerk * Ta * Ta * Ta / 6.0f;
    /* 减加速段位移 (对称) */
    fp32 s_a3 = s_a1 + 0.5f * accel_max * Ta * Ta - jerk * Ta * Ta * Ta / 6.0f
               + (0.5f * accel_max * Ta) * Ta - 0.5f * accel_max * Ta * Ta + jerk * Ta * Ta * Ta / 6.0f;
    /* 简化: 总加速段位移 = accel_max * Ta^2 */
    fp32 s_acc = accel_max * Ta * Ta;

    /* 判断是否能达到V_max */
    fp32 T2 = 0.0f;  /* 匀加速段时间 */
    fp32 Ta_total;    /* 加速段总时间 */
    fp32 Tv;          /* 匀速段时间 */

    if (v_acc >= V_max)
    {
        /* 无匀加速段, 减速段V_max在加加速/减加速阶段达到 */
        Ta = sqrt(V_max / accel_max);
        v_acc = V_max;
        Ta_total = 2.0f * Ta;
        s_acc = accel_max * Ta * Ta;
    }
    else
    {
        /* 有匀加速段 */
        T2 = (V_max - v_acc) / accel_max;
        Ta_total = 2.0f * Ta + T2;
        /* 匀加速段位移 */
        fp32 s_a2 = v_acc * T2 + 0.5f * accel_max * T2 * T2;
        s_acc = s_a1 + s_a2 + s_a3;
    }

    /* 总加速段位移 + 总减速段位移 */
    fp32 s_acc_dec = 2.0f * s_acc;

    if (s_acc_dec >= 1.0f)
    {
        /* 无匀速段, 按比例缩放Ta */
        fp32 scale = powf(1.0f / s_acc_dec, 1.0f / 3.0f);
        Ta *= scale;
        Ta_total = 2.0f * Ta;
        Tv = 0.0f;
    }
    else
    {
        Tv = (1.0f - s_acc_dec) / V_max;
    }

    /* 填充各段时间点 */
    fp32 Td_total = Ta_total;  /* 减速段对称 */

    T[0] = Ta;                                                        /* 加加速完成 */
    T[1] = T[0] + T2;                                                 /* 匀加速完成 */
    T[2] = Ta_total;                                                  /* 加速段完成 */
    T[3] = T[2] + Tv;                                                 /* 匀速段完成 */
    T[4] = T[3] + Ta;                                                 /* 加减速完成 */
    T[5] = T[4] + T2;                                                 /* 匀减速完成 */
    T[6] = T[5] + Ta;                                                 /* 规划结束 */

    /* 确保时间单调递增 */
    for (int i = 1; i < 7; i++)
    {
        if (T[i] < T[i-1]) T[i] = T[i-1];
    }

    t_now = 0.0f;
    s = 0.0f;
    v = 0.0f;
    a = 0.0f;
    finished = false;
}

/**
 * @brief 重置S形速度规划器
 */
void Class_S_Curve::Reset(void)
{
    t_now = 0.0f;
    s = 0.0f;
    v = 0.0f;
    a = 0.0f;
    finished = false;
}

/**
 * @brief S形速度规划更新
 *
 * 根据当前时间 t_now 判断在哪一段, 用对应公式计算位置 s
 */
fp32 Class_S_Curve::Update(fp32 __dt)
{
    if (finished) return 1.0f;

    t_now += __dt;
    if (t_now >= T_total)
    {
        s = 1.0f;
        v = 0.0f;
        a = 0.0f;
        finished = true;
        return s;
    }

    fp32 tau;

    if (t_now < T[0])
    {
        /* 段①: 加加速段, a=jerk*t, v=jerk*t²/2, s=jerk*t³/6 */
        tau = t_now;
        a = jerk * tau;
        v = 0.5f * jerk * tau * tau;
        s = jerk * tau * tau * tau / 6.0f;
    }
    else if (t_now < T[1])
    {
        /* 段②: 匀加速段, a=accel_max恒定 */
        tau = t_now - T[0];
        fp32 a0 = jerk * T[0];
        fp32 v0 = 0.5f * jerk * T[0] * T[0];
        fp32 s0 = jerk * T[0] * T[0] * T[0] / 6.0f;
        a = accel_max;
        v = v0 + a0 * tau;
        s = s0 + v0 * tau + 0.5f * a0 * tau * tau;
    }
    else if (t_now < T[2])
    {
        /* 段③: 减加速段, a从+accel_max线性减小到0 */
        tau = t_now - T[1];
        fp32 tau_j = T[2] - T[1];
        fp32 a1 = jerk * T[0];
        fp32 v1 = 0.5f * jerk * T[0] * T[0] + accel_max * (T[1] - T[0]);
        fp32 s1 = jerk * T[0] * T[0] * T[0] / 6.0f
                + (0.5f * jerk * T[0] * T[0]) * (T[1] - T[0])
                + 0.5f * accel_max * (T[1] - T[0]) * (T[1] - T[0]);
        a = a1 - jerk * tau;
        v = v1 + a1 * tau - 0.5f * jerk * tau * tau;
        s = s1 + v1 * tau + 0.5f * a1 * tau * tau - jerk * tau * tau * tau / 6.0f;
    }
    else if (t_now < T[3])
    {
        /* 段④: 匀速段 */
        tau = t_now - T[2];
        /* 从段③结束状态 */
        fp32 tau3 = T[2] - T[1];
        fp32 a13 = jerk * T[0];
        fp32 v13 = 0.5f * jerk * T[0] * T[0] + accel_max * (T[1] - T[0]);
        fp32 s13_start = jerk * T[0] * T[0] * T[0] / 6.0f
                       + (0.5f * jerk * T[0] * T[0]) * (T[1] - T[0])
                       + 0.5f * accel_max * (T[1] - T[0]) * (T[1] - T[0]);
        fp32 v_max = v13 + a13 * tau3 - 0.5f * jerk * tau3 * tau3;
        fp32 s_end_accel = s13_start + v13 * tau3 + 0.5f * a13 * tau3 * tau3 - jerk * tau3 * tau3 * tau3 / 6.0f;
        a = 0.0f;
        v = v_max;
        s = s_end_accel + v_max * tau;
    }
    else if (t_now < T[4])
    {
        /* 段⑤: 加减速段, 从末端反向计算 */
        fp32 t_rev = T_total - t_now;
        a = -jerk * t_rev;
        v = 0.5f * jerk * t_rev * t_rev;
        s = 1.0f - jerk * t_rev * t_rev * t_rev / 6.0f;
    }
    else if (t_now < T[5])
    {
        /* 段⑥: 匀减速段 */
        fp32 tau_j7 = T[6] - T[5];
        fp32 v_start_7 = 0.5f * jerk * tau_j7 * tau_j7;
        fp32 s_7_start = 1.0f - jerk * tau_j7 * tau_j7 * tau_j7 / 6.0f;
        fp32 tau6 = T[5] - t_now;
        a = -accel_max;
        v = v_start_7 + accel_max * tau6;
        s = s_7_start - v_start_7 * tau6 - 0.5f * accel_max * tau6 * tau6;
    }
    else
    {
        /* 段⑦: 减减速段, a从-accel_max线性回到0 */
        fp32 t_rev = T_total - t_now;
        a = -jerk * t_rev;
        v = 0.5f * jerk * t_rev * t_rev;
        s = 1.0f - jerk * t_rev * t_rev * t_rev / 6.0f;
    }

    if (s > 1.0f) s = 1.0f;
    if (s < 0.0f) s = 0.0f;

    return s;
}
