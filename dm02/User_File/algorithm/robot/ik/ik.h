#ifndef IK_H
#define IK_H

#include "struct_typedef.h"

extern const fp32 DH[6][4];
extern const fp32 arm_Deviation[6];
extern fp32 arm_plus_minus[6];

struct  robot_connection_12bot
{
    fp32 x;
    fp32 y;
    fp32 z;
    fp32 out_pos1;
    fp32 out_pos2;
    fp32 out_pos3;
    fp32 out_Angle1;
    fp32 out_Angle2;
    fp32 out_Angle3;
};

class kinematics_connection_12bot_robot{

    public:

    void Init(const fp32 &__W,const fp32 &__h,const fp32 &__b,const fp32 &__L1,const fp32 &__L2,const fp32 &__L3);

    void leg_invesre_calculation(const uint8_t &__leg,const fp32 &__x,const fp32 &__y,const fp32 &__z);

    void leg_correct_solution(const uint8_t &__leg,const fp32 &__pos1,const fp32 &__pos2,const fp32 &__pos3);

    inline fp32 Get_Out_Pos1(const uint8_t &__leg)const;

    inline fp32 Get_Out_Pos2(const uint8_t &__leg)const;

    inline fp32 Get_Out_Pos3(const uint8_t &__leg)const;

    inline fp32 Get_Out_Angle1(const uint8_t &__leg)const;

    inline fp32 Get_Out_Angle2(const uint8_t &__leg)const;

    inline fp32 Get_Out_Angle3(const uint8_t &__leg)const;

    inline fp32 Get_X(const uint8_t &__leg)const;

    inline fp32 Get_Y(const uint8_t &__leg)const;

    inline fp32 Get_Z(const uint8_t &__leg)const;

    protected:
    fp32 h;
    fp32 b;
    fp32 W;
    fp32 L1;
    fp32 L2;
    fp32 L3;

    robot_connection_12bot control[4];

    void invesre_calculation(robot_connection_12bot *__leg,const fp32 &__x,const fp32 &__y,const fp32 &__z);
    void correct_solution(robot_connection_12bot *__leg,const fp32 &__pos1,const fp32 &__pos2,const fp32 &__pos3);
};

inline fp32 kinematics_connection_12bot_robot::
        Get_Out_Pos1(const uint8_t &__leg)const{

        return control[__leg].out_pos1;
}

inline fp32 kinematics_connection_12bot_robot::
    Get_Out_Pos2(const uint8_t &__leg)const{

    return control[__leg].out_pos2;
}

inline fp32 kinematics_connection_12bot_robot::
    Get_Out_Pos3(const uint8_t &__leg)const{

    return control[__leg].out_pos3;
}

inline fp32 kinematics_connection_12bot_robot::
        Get_Out_Angle1(const uint8_t &__leg)const{
    return control[__leg].out_Angle2;
}

inline fp32 kinematics_connection_12bot_robot::
        Get_Out_Angle2(const uint8_t &__leg)const{
    return control[__leg].out_Angle2;
}

inline fp32 kinematics_connection_12bot_robot::
        Get_Out_Angle3(const uint8_t &__leg)const{
    return control[__leg].out_Angle3;
}

inline fp32 kinematics_connection_12bot_robot::
        Get_X(const uint8_t &__leg)const{

    return control[__leg].x;
}

inline fp32 kinematics_connection_12bot_robot::
        Get_Y(const uint8_t &__leg)const{

    return control[__leg].y;
}

inline fp32 kinematics_connection_12bot_robot::
        Get_Z(const uint8_t &__leg)const{

    return control[__leg].z;
}

// ==================== 机械臂 6 轴 IK ====================

class kinematics_mechanical_6bot_robot{

    public:

    void Init(const fp32 __DH[6][4], const fp32 *__init_q);

    void set_joint_feedback(const fp32 *__q_fb);

    void arm_invesre_calculation(const fp32 __T_set[4][4]);

    void arm_correct_solution(const fp32 *__pos,fp32 __T[4][4]);

    inline fp32 Get_Out_Pos(const uint8_t &__bot)const;

    inline fp32 Get_Motor_Out_Pos(const uint8_t &__bot)const;

    inline fp32 Get_Out_Angle(const uint8_t &__bot)const;

    inline fp32 Get_X()const;

    inline fp32 Get_Y()const;

    inline fp32 Get_Z()const;

    /**
     * @brief 设置分支锁定参考，IK 选解时会优先靠近此参考（原始空间）
     */

    protected:

    fp32 DH[6][4];
    fp32 x;
    fp32 y;
    fp32 z;
    fp32 out_pos[6];
    fp32 motor_out_pos[6];
    fp32 out_Angle[6];
    fp32 T[6][4][4];
    fp32 Te[4][4];
    fp32 L1,L2,L3,Lm;
    fp32 motor_out_last[6];  /* 上一次电机输出（连续约束用） */
    fp32 last_q[6];   // 上一次逆解结果（弧度）
    bool has_last_q;  // 是否已有有效历史

    fp32 feedback_q[6];      // 电机实际反馈（最新）
    bool has_feedback;       // 是否收到过反馈

    // 正运动学：已知关节角 q，计算末端工具位姿 Te
    void arm_forward_kinematics(const fp32 q[6], fp32 Te[4][4]) const;

    void correct_solution(const fp32 &__pos);

};

inline fp32 kinematics_mechanical_6bot_robot::
        Get_Out_Pos(const uint8_t &__bot) const{

    return out_pos[__bot-1];
}
inline fp32 kinematics_mechanical_6bot_robot::
        Get_Motor_Out_Pos(const uint8_t &__bot) const{

    return motor_out_pos[__bot-1];
}

inline fp32 kinematics_mechanical_6bot_robot::
        Get_Out_Angle(const uint8_t &__bot) const{

    return out_Angle[__bot-1];
}

inline fp32 kinematics_mechanical_6bot_robot::Get_X()const{
    return x;
}

inline fp32 kinematics_mechanical_6bot_robot::Get_Y()const{
    return y;
}

inline fp32 kinematics_mechanical_6bot_robot::Get_Z()const{
    return z;
}

#endif
