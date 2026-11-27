#ifndef CURVE_H
#define CURVE_H

#include "struct_typedef.h"
#include "math_support.h"


class bezier3D_cubic {

    public:

    void cout(const fp32 &__Time,const fp32 __GSSP1[3],const fp32 __GSSP2[3],const fp32 __GSSP3[3],const fp32 __GSSP4[3]);

    inline fp32 Get_X()const;

    inline fp32 Get_Y()const;

    inline fp32 Get_Z()const;


    protected:

    fp32 x;
    fp32 y;
    fp32 z;


};

inline fp32 bezier3D_cubic::Get_X()const{
    return x;

}

inline fp32 bezier3D_cubic::Get_Y()const{
    return y;
}

inline fp32 bezier3D_cubic::Get_Z()const{
    return z;
}

/* ================== 运动曲线规划器 ================== */

/**
 * @brief 梯形速度规划器 (匀加速-匀速-匀减速)
 *
 * 将时间 t ∈ [0, T_total] 映射为归一化位置 s ∈ [0, 1]
 * 三段式: 匀加速(0→t1) + 匀速(t1→t2) + 匀减速(t2→T)
 *
 * 使用方式:
 *   1. Init(T_total, V_max, Accel) 设定参数
 *   2. 每个控制周期调用 Update(dt), 返回 s ∈ [0,1]
 *   3. s 到达 1.0 后 IsFinished() 返回 true
 */
class Class_Trapezoid
{
public:
    /**
     * @brief 初始化梯形速度规划
     * @param __T_total  总运动时间 (s)
     * @param __V_max    最大速度 (归一化单位/s)
     * @param __Accel    加速度 (归一化单位/s²)
     */
    void Init(fp32 __T_total, fp32 __V_max, fp32 __Accel);

    /**
     * @brief 每个控制周期调用一次, 更新规划器状态
     * @param __dt 时间步长 (s), 例如 0.001f
     * @return fp32 当前归一化位置 s ∈ [0, 1]
     */
    fp32 Update(fp32 __dt);

    /**
     * @brief 重置规划器到初始状态
     */
    void Reset(void);

    /**
     * @brief 检查是否已完成规划
     */
    inline bool IsFinished(void) const { return finished; }

    /**
     * @brief 获取当前速度 (归一化单位/s)
     */
    inline fp32 Get_Velocity(void) const { return v; }

protected:
    fp32 T_total;      /* 总运动时间 */
    fp32 V_max;        /* 最大速度 */
    fp32 accel;        /* 加速度大小 */
    fp32 t1, t2;       /* 加速结束时间、减速开始时间 */
    fp32 t_now;        /* 当前时间 */
    fp32 s;            /* 当前位置 s ∈ [0, 1] */
    fp32 v;            /* 当前速度 */
    bool finished;     /* 完成标志 */
};

/**
 * @brief S形速度规划器 (加加速度连续, 7段式)
 *
 * 将时间 t ∈ [0, T_total] 映射为归一化位置 s ∈ [0, 1]
 * 7段式: 加加速→匀加速→减加速→匀速→加减速→匀减速→减减速
 * 加加速度 (Jerk) 连续, 速度/加速度平滑无突变
 *
 * 使用方式:
 *   1. Init(T_total, V_max, Accel, Jerk) 设定参数
 *   2. 每个控制周期调用 Update(dt), 返回 s ∈ [0,1]
 *   3. s 到达 1.0 后 IsFinished() 返回 true
 */
class Class_S_Curve
{
public:
    /**
     * @brief 初始化S形速度规划
     * @param __T_total  总运动时间 (s)
     * @param __V_max    最大速度 (归一化单位/s)
     * @param __Accel    最大加速度 (归一化单位/s²)
     * @param __Jerk     最大加加速度 (归一化单位/s³)
     */
    void Init(fp32 __T_total, fp32 __V_max, fp32 __Accel, fp32 __Jerk);

    /**
     * @brief 每个控制周期调用一次, 更新规划器状态
     * @param __dt 时间步长 (s), 例如 0.001f
     * @return fp32 当前归一化位置 s ∈ [0, 1]
     */
    fp32 Update(fp32 __dt);

    /**
     * @brief 重置规划器到初始状态
     */
    void Reset(void);

    /**
     * @brief 检查是否已完成规划
     */
    inline bool IsFinished(void) const { return finished; }

    /**
     * @brief 获取当前归一化速度 ds/dt (1/s)
     */
    inline fp32 Get_Velocity(void) const { return v; }

    /**
     * @brief 获取当前归一化加速度 (1/s²)
     */
    inline fp32 Get_Acceleration(void) const { return a; }

protected:
    /* 参数 */
    fp32 T_total;       /* 总运动时间 */
    fp32 V_max;         /* 最大速度 */
    fp32 accel_max;     /* 最大加速度 */
    fp32 jerk;          /* 加加速度 */

    /* 各段切换时间点 */
    fp32 T[7];          /* T[0]..T[6]: 7段各段的结束时间 */

    /* 运行时状态 */
    fp32 t_now;         /* 当前时间 */
    fp32 s;             /* 当前位置 s ∈ [0, 1] */
    fp32 v;             /* 当前速度 */
    fp32 a;             /* 当前加速度 */
    bool finished;      /* 完成标志 */
};

#endif
