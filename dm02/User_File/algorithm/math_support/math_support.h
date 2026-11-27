#ifndef MATH_SUPPORT_H
#define MATH_SUPPORT_H

#include "struct_typedef.h"
#include "arm_math.h"

#define DEG2RAD(d) ((d) * MATH_DEG_TO_RAD)

extern const float MATH_RPM_TO_RADPS;
extern const float MATH_DEG_TO_RAD;
extern const float MATH_CELSIUS_TO_KELVIN;
extern const float PI2;

template<typename Type>
Type Basic_Math_Abs(Type x)
{
    return ((x > 0) ? x : -x);
}


/**
  * @brief          int 转 fp32
  * @param[in]      x_int 要转换的数据
  * @param[in]      x_min 要转换的数据的最小值
  * @param[in]      x_max 要转换的数据的最大值
  * @param[in]      bits  要转换的数据位数
  * @retval         none
  */

fp32 uint_to_float(uint16_t x_int, fp32 x_min, fp32 x_max, uint8_t bits);

/**
  * @brief          fp32 转 int
  * @param[in]      x     要转换的数据
  * @param[in]      x_min 要转换的数据的最小值
  * @param[in]      x_max 要转换的数据的最大值
  * @param[in]      bits  要转换的数据位数
  * @retval         none
  */
uint16_t float_to_uint_f(fp32 x, fp32 x_min, fp32 x_max, uint8_t bits);

uint16_t float_to_uint_i(fp32 x, uint16_t x_min, uint16_t x_max, uint8_t bits);

fp32 motor_max_min(fp32 proto,fp32 max,fp32 min);

void LimitMax(fp32 input,fp32 max);

fp32 chassis_math_angle_set_ref(fp32 ref,fp32 set);

uint16_t Math_Endian_Reverse_16(void *Source, void *Destination);

bool math_matrix_contrastl4x4(const fp32 __array_set1[4][4],const fp32 __array_set2[4][4],const fp32 __Erroe);

void math_matrix_equal4x4(const fp32 __array_set[4][4],fp32 __array_ret[4][4]);

void math_matrix_multiplication4x4(const fp32 __array1[4][4],const fp32 __array2[4][4],fp32 __array_ret[4][4]);

void math_matrix_DH(fp32 __array_ret[4][4],const fp32 __theta,const fp32 __alpha,const fp32 __a,const fp32 __d);

void math_matrix_DH3x3(fp32 __array_ret[4][4],const fp32 __theta,const fp32 __alpha);

bool math_matrix_inverse_6x6(const fp32 A[6][6], fp32 A_inv[6][6]);

void math_matrix_transpose_6x6(const fp32 A[6][6], fp32 AT[6][6]);

void math_matrix_mult_6x6_6(const fp32 A[6][6], const fp32 v[6], fp32 res[6]);

void math_matrix_mult_6x6(const fp32 A[6][6], const fp32 B[6][6], fp32 C[6][6]);

fp32 math_pose_error(const fp32 T_tgt[4][4], const fp32 T_cur[4][4], fp32 err[6]);


fp32 wrap_to_pi(fp32 angle);


void math_geometric_jacobian(const fp32 T_chain[6][4][4], const fp32 p_end[3], fp32 J[6][6]);

bool math_lm_step_safe(const fp32 J[6][6], const fp32 err[6], fp32 lambda, fp32 dq[6]);

/* ======================== 四元数运算 ======================== */

/**
 * @brief 四元数结构体 (w + xi + yj + zk), w为标量部分
 */
typedef struct
{
    fp32 w, x, y, z;
} Quaternion;

/**
 * @brief 四元数归一化, 确保为单位四元数
 */
Quaternion Quat_Normalize(Quaternion q);

/**
 * @brief 四元数共轭
 */
Quaternion Quat_Conjugate(Quaternion q);

/**
 * @brief 四元数逆 (对于单位四元数, 逆 = 共轭)
 */
Quaternion Quat_Inverse(Quaternion q);

/**
 * @brief 四元数乘法 q = a * b
 */
Quaternion Quat_Mul(Quaternion a, Quaternion b);

/**
 * @brief 从轴角构造四元数
 * @param __angle  旋转角度 (rad)
 * @param __ax, __ay, __az  旋转轴单位向量
 */
Quaternion Quat_From_AxisAngle(fp32 __angle, fp32 __ax, fp32 __ay, fp32 __az);

/**
 * @brief 从欧拉角构造四元数 (ZYX内旋顺序: yaw-pitch-roll)
 * @param __roll  横滚角 (rad)
 * @param __pitch 俯仰角 (rad)
 * @param __yaw   偏航角 (rad)
 */
Quaternion Quat_From_Euler(fp32 __roll, fp32 __pitch, fp32 __yaw);

/**
 * @brief 四元数转欧拉角 (ZYX内旋顺序)
 * @param[out] __roll, __pitch, __yaw  输出指针
 */
void Quat_To_Euler(Quaternion q, fp32 *__roll, fp32 *__pitch, fp32 *__yaw);

/**
 * @brief 四元数转旋转矩阵 (3x3)
 * @param[out] __R 3x3旋转矩阵, 存储为 __R[行][列]
 */
void Quat_To_Rotation_Matrix(Quaternion q, fp32 __R[3][3]);

/**
 * @brief 旋转矩阵转四元数
 * @param __R 3x3旋转矩阵, 输入为 __R[行][列]
 */
Quaternion Quat_From_Rotation_Matrix(const fp32 __R[3][3]);

/**
 * @brief 四元数球面线性插值 (SLERP), 姿态平滑过渡
 * @param __t 插值因子 [0, 1], 0返回q1, 1返回q2
 * @note 内部自动选择最短路径, 小角度时退化为线性插值+归一化防止除零
 */
Quaternion Quat_Slerp(Quaternion __q1, Quaternion __q2, fp32 __t);

/**
 * @brief 从位置向量和四元数构造 4x4 齐次变换矩阵
 *        T = [R(q)  pos; 0 0 0 1]
 * @param __pos 位置 [x, y, z]
 * @param __q   姿态四元数
 * @param[out] __T 输出4x4齐次变换矩阵
 */
void Math_Matrix_From_Pos_Quat(const fp32 __pos[3], Quaternion __q, fp32 __T[4][4]);

#endif
