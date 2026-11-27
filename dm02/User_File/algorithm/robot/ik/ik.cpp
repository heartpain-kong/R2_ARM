#include "ik.h"
#include "math_support.h"
#include <math.h>

// DH 参数表（theta, alpha, a, d）— Standard DH 约定
const fp32 DH[6][4] = {
    {0,      0,      0,    129},
    {0,  -PI/2,      0,      0},
    {0,      0,    325,      0},
    {0,  -PI/2,      0, 226.5f},
    {0,   PI/2,      0,      0},
    {0,  -PI/2,      0,    234}
};

// 关节限制（弧度）
const fp32 q_min[6] = { -PI,   DEG2RAD(-170), DEG2RAD(-50),  -PI,   DEG2RAD(-15),  -PI };
const fp32 q_max[6] = {  PI,   DEG2RAD(15),   DEG2RAD(50),    PI,   DEG2RAD( 90),   PI };

// 关节偏差和符号修正 — 模仿腿结构的 arm_Deviation/arm_plus_minus 模式
const fp32 arm_Deviation[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
fp32 arm_plus_minus[6] = {-2, 1, -1, -1, 1, 1};


void kinematics_mechanical_6bot_robot::Init(const fp32 __DH[6][4], const fp32 *__init_q) {
    L1 = __DH[0][3];
    L2 = __DH[2][2];
    L3 = __DH[3][3];
    Lm = __DH[5][3];
    for (uint8_t i = 0; i < 6; i++) {
        DH[i][0] = __DH[i][0];
        DH[i][1] = __DH[i][1];
        DH[i][2] = __DH[i][2];
        DH[i][3] = __DH[i][3];
        math_matrix_DH(T[i], __DH[i][0], __DH[i][1], __DH[i][2], __DH[i][3]);
    }
    math_matrix_equal4x4(T[0], Te);
    for (uint8_t i = 1; i < 6; i++) math_matrix_multiplication4x4(Te, T[i], Te);

    for (uint8_t i = 0; i < 6; i++) {
        last_q[i] = __init_q[i];
        motor_out_last[i] = __init_q[i];
    }
    has_last_q = true;
}

void kinematics_mechanical_6bot_robot::arm_correct_solution(const fp32 *__pos, fp32 __T[4][4]) {
    fp32 q[6];
    for (uint8_t i = 0; i < 6; i++) {
        q[i] = __pos[i] / (fp32)arm_plus_minus[i] ;
    }
    for (uint8_t i = 0; i < 6; i++) {
        math_matrix_DH(T[i], q[i], DH[i][1], DH[i][2], DH[i][3]);
    }
    math_matrix_equal4x4(T[0], __T);
    for (uint8_t i = 1; i < 6; i++) math_matrix_multiplication4x4(__T, T[i], __T);
}

// ==================== 解析逆运动学（闭式解，完全替换原迭代法） ====================
//
// 输入: T_set = 工具末端位姿（DH d6=234 已包含工具偏移）
//       T_set 来自正运动或笛卡尔插值(含 Lm), IK 内部减去 Lm 得到腕心
// 输出: 最多 8 组解中选最优（优先贴近电机反馈/上一帧结果）
//
void kinematics_mechanical_6bot_robot::arm_invesre_calculation(const fp32 __T_set[4][4]) {
    const fp32 d1 = L1;   // 129.0 mm
    const fp32 a2 = L2;   // 325.0 mm
    const fp32 d4 = L3;   // 226.5 mm
    // Lm = 234 (工具偏移, 包含在 DH d6 中)

    /* ---- 1. 提取工具位姿 ---- */
    fp32 P_tool[3] = { __T_set[0][3], __T_set[1][3], __T_set[2][3] };
    fp32 R_tool[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            R_tool[i][j] = __T_set[i][j];

    /* 腕心 = 工具位姿 - Lm * 工具 Z 轴 */
    fp32 Wx = P_tool[0] - Lm * R_tool[0][2];
    fp32 Wy = P_tool[1] - Lm * R_tool[1][2];
    fp32 Wz = P_tool[2] - Lm * R_tool[2][2];

    /* ---- 2. θ1 两候选: 肩左/肩右 ---- */
    fp32 th1_a = atan2(Wy, Wx);
    fp32 th1_b = wrap_to_pi(th1_a + PI);

    /* ---- 3. 枚举全部有效解（最多 8 组） ---- */
    fp32 all_q[8][6];
    int n_sols = 0;

    for (int i1 = 0; i1 < 2; i1++) {
        fp32 th1 = (i1 == 0) ? th1_a : th1_b;
        fp32 c1  = arm_cos_f32(th1);
        fp32 s1  = arm_sin_f32(th1);

        /* 将腕心投影到关节1的 XZ 平面 */
        fp32 A = Wx * c1 + Wy * s1;
        fp32 B = Wz - d1;

        /* ---- 4. 余弦定理求 θ3 ---- */
        fp32 tmp = (A * A + B * B - a2 * a2 - d4 * d4) / (2.0f * a2 * d4);
        if (tmp > 1.0f || tmp < -1.0f) continue;   // 不可达
        fp32 sin_th3 = -tmp;
        fp32 cos_th3_sq = 1.0f - sin_th3 * sin_th3;
        fp32 cos_th3_pos = (cos_th3_sq > 0.0f) ? sqrtf(cos_th3_sq) : 0.0f;

        for (int i3 = 0; i3 < 2; i3++) {   // 肘上/肘下
            fp32 cos_th3 = (i3 == 0) ? cos_th3_pos : -cos_th3_pos;
            fp32 th3 = atan2(sin_th3, cos_th3);

            /* ---- 5. 平面二连杆求 θ2 ---- */
            fp32 s3 = sin_th3;
            fp32 c3 = cos_th3;
            fp32 K1 = a2 - d4 * s3;
            fp32 K2 = d4 * c3;
            fp32 th2 = wrap_to_pi(atan2(-B, A) - atan2(K2, K1));
            fp32 c2 = arm_cos_f32(th2);
            fp32 s2 = arm_sin_f32(th2);
            fp32 S23 = s2 * c3 + c2 * s3;
            fp32 C23 = c2 * c3 - s2 * s3;

            /* ---- 6. R03 = Rz(θ1) * Rx(-π/2) * Rz(θ2) * Rz(θ3) ---- */
            fp32 R03[3][3] = {
                { c1 * C23, -c1 * S23, -s1 },
                { s1 * C23, -s1 * S23,  c1 },
                {   -S23,      -C23,     0  }
            };

            /* ---- 7. R36 = R03^T * R_tool ---- */
            fp32 r13, r21, r22, r23, r33;
            r13 = R03[0][0] * R_tool[0][2] + R03[1][0] * R_tool[1][2] + R03[2][0] * R_tool[2][2];
            r21 = R03[0][1] * R_tool[0][0] + R03[1][1] * R_tool[1][0] + R03[2][1] * R_tool[2][0];
            r22 = R03[0][1] * R_tool[0][1] + R03[1][1] * R_tool[1][1] + R03[2][1] * R_tool[2][1];
            r23 = R03[0][1] * R_tool[0][2] + R03[1][1] * R_tool[1][2] + R03[2][1] * R_tool[2][2];
            r33 = R03[0][2] * R_tool[0][2] + R03[1][2] * R_tool[1][2] + R03[2][2] * R_tool[2][2];

            /* ---- 8. 球腕 IK: R36 -> θ4, θ5, θ6 ---- */
            /*     r23 = cos(q5)
             *     r13 = -cos(q4)*sin(q5)
             *     r33 =  sin(q4)*sin(q5)
             *     r21 =  sin(q5)*cos(q6)
             *     r22 = -sin(q5)*sin(q6)
             */
            fp32 c5 = r23;
            if (c5 > 1.0f)  c5 = 1.0f;
            if (c5 < -1.0f) c5 = -1.0f;
            fp32 s5_sq = 1.0f - c5 * c5;
            fp32 s5 = (s5_sq > 0.0f) ? sqrtf(s5_sq) : 0.0f;

            const fp32 S5_SAFE = 0.01f;   /* 奇异阈值: s5小于此值视为腕部奇异 */
            int n_wrist = (s5 > S5_SAFE) ? 2 : 1;

            for (int iw = 0; iw < n_wrist; iw++) {
                fp32 q4, q5, q6;

                if (s5 > S5_SAFE) {
                    q5 = atan2(s5, c5);
                    q4 = atan2(r33, -r13);
                    q6 = atan2(-r22, r21);

                    if (iw == 1) {
                        /* 翻转: q4+π, -q5, q6+π */
                        q4 = wrap_to_pi(q4 + PI);
                        q5 = -q5;
                        q6 = wrap_to_pi(q6 + PI);
                    }
                } else {
                    /* 腕部奇异: q5≈0 时 q4/q6 简并为一个自由度，
                     * atan2 数值极不稳定，直接用上一帧解避免跳变 */
                    q5 = atan2(s5, c5);
                    if (has_last_q) {
                        q4 = last_q[3];
                        q6 = last_q[5];
                        /* q5方向保持一致 */
                        fp32 d5 = q5 - last_q[4];
                        if (d5 >  PI*0.5f) q5 = last_q[4] - PI*0.5f;
                        if (d5 < -PI*0.5f) q5 = last_q[4] + PI*0.5f;
                    } else {
                        q4 = 0.0f;
                        q6 = atan2(-r13, r21);
                    }
                }

                all_q[n_sols][0] = wrap_to_pi(th1);
                all_q[n_sols][1] = wrap_to_pi(th2);
                all_q[n_sols][2] = wrap_to_pi(th3);
                all_q[n_sols][3] = wrap_to_pi(q4);
                all_q[n_sols][4] = wrap_to_pi(q5);
                all_q[n_sols][5] = wrap_to_pi(q6);
                n_sols++;
            }
        }
    }

    /* ---- 9. 选择最优解（最接近参考关节角） ---- */
    const fp32 *ref_q = nullptr;
    if      (has_feedback) ref_q = feedback_q;
    else if (has_last_q)   ref_q = last_q;

    if (n_sols > 0) {
        int best_idx = 0;
        fp32 best_dist = 1e10f;
        for (int i = 0; i < n_sols; i++) {
            for (int j = 0; j < 6; j++) {
                if (all_q[i][j] < q_min[j]) all_q[i][j] = q_min[j];
                if (all_q[i][j] > q_max[j]) all_q[i][j] = q_max[j];
            }
            fp32 dist = 0.0f;
            if (ref_q) {
                for (int j = 0; j < 6; j++) {
                    fp32 d = all_q[i][j] - ref_q[j];
                    if      (d >  PI) d -= 2.0f * PI;
                    else if (d < -PI) d += 2.0f * PI;
                    dist += d * d;
                }
            }
            if (dist < best_dist) {
                best_dist = dist;
                best_idx  = i;
            }
        }
        for (int i = 0; i < 6; i++)
            out_pos[i] = all_q[best_idx][i];
    } else {
        for (int i = 0; i < 6; i++)
            out_pos[i] = (ref_q) ? ref_q[i] : 0.0f;
    }

    /* ---- 10. 关节限幅: 按照 q_min/q_max 限制输出 ---- */
    for (int i = 0; i < 6; i++) {
        if (out_pos[i] < q_min[i]) out_pos[i] = q_min[i];
        if (out_pos[i] > q_max[i]) out_pos[i] = q_max[i];
    }
	for (int i = 0; i < 6; i++) {
        motor_out_pos[i]=out_pos[i]*arm_plus_minus[i];
    }

	
    for (int i = 0; i < 6; i++) {
        out_Angle[i] = out_pos[i] / MATH_RPM_TO_RADPS;
        last_q[i]    = out_pos[i];
        motor_out_last[i] = motor_out_pos[i];
    }
    has_last_q = true;
}

void kinematics_mechanical_6bot_robot::set_joint_feedback(const fp32 *__q_fb) {
    for (uint8_t i = 0; i < 6; i++) feedback_q[i] = __q_fb[i];
	feedback_q[2]=-feedback_q[2];
	feedback_q[0]=-feedback_q[0]/2.0f;
    has_feedback = true;
}

