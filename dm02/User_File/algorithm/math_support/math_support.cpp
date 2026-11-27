#include "math_support.h"
#include <string.h>   // 可选，若使用 memset

const float PI2 = 6.2831853084;
// rad换算到deg
const float MATH_RPM_TO_RADPS = 2.0f * PI / 360.0f;
// deg换算到rad
const float MATH_DEG_TO_RAD = PI / 180.0f;
// 摄氏度换算到开氏度
const float MATH_CELSIUS_TO_KELVIN = 273.15f;

/**
  * @brief          int 转 fp32 
  * @param[in]      x_int 要转换的数据
  * @param[in]      x_min 要转换的数据的最小值
  * @param[in]      x_max 要转换的数据的最大值
  * @param[in]      bits  要转换的数据位数
  * @retval         none
  */
fp32 uint_to_float(uint16_t x_int, fp32 x_min, fp32 x_max, uint8_t bits){
	fp32 span=x_max-x_min;
	fp32 offset = x_min;
	return ((fp32)x_int)*span/((fp32)((1<<bits)-1)) + offset;
}

/**
  * @brief          fp32 转 int 
  * @param[in]      x     要转换的数据
  * @param[in]      x_min 要转换的数据的最小值
  * @param[in]      x_max 要转换的数据的最大值
  * @param[in]      bits  要转换的数据位数
  * @retval         none
  */
uint16_t float_to_uint_f(fp32 x, fp32 x_min, fp32 x_max, uint8_t bits){
	fp32 span=x_max-x_min;
	fp32 offset = x_min;
	return (uint16_t) ((x-offset)*((fp32)((1<<bits)-1))/span) ;
}

uint16_t float_to_uint_i(fp32 x, uint16_t x_min, uint16_t x_max, uint8_t bits){
	fp32 span=x_max-x_min;
	fp32 offset = x_min;
	return (uint16_t) ((x-offset)*((fp32)((1<<bits)-1))/span) ;
}

fp32 motor_max_min(fp32 proto,fp32 max,fp32 min){
	if(proto>max)return max;
	else if(proto<min) return min;
	return proto;
} 


void LimitMax(fp32 input,fp32 max)
{   
    {                     		
        if (input > max)       
        {                      
            input = max;       
        }                      
        else if (input < -max) 
        {                      
            input = -max;      
        }                      
    }
}


uint16_t Math_Endian_Reverse_16(void *Source, void *Destination)
{
    uint8_t *tmp_address_8;
    uint16_t tmp_value_16;
    tmp_address_8 = (uint8_t *) Source;
    tmp_value_16 = tmp_address_8[0] << 8 | tmp_address_8[1];

    if (Destination != nullptr)
    {
        uint8_t *tmp_source, *tmp_destination;
        tmp_source = (uint8_t *) Source;
        tmp_destination = (uint8_t *) Destination;
        tmp_destination[0] = tmp_source[1];
        tmp_destination[1] = tmp_source[0];
    }

    return (tmp_value_16);
}

/**
 * @param[in]      ref: 反馈数据
 * @param[in]      set: 设定值
 * **/

fp32 chassis_math_angle_set_ref(fp32 ref,fp32 set){
	if(set>ref){
		return set-ref<=ref+PI2-set ? set-ref : ref+PI2-set;
	}
	return ref-set<=set+PI2-ref ? ref-set : set+PI2-ref;
}

void math_matrix_equal4x4(const fp32 __array_set[4][4],fp32 __array_ret[4][4]){
    for(uint8_t i=0;i<4;++i){
        for(uint8_t j=0;j<4;++j){
            __array_ret[i][j]=__array_set[i][j];
        
        }
    }
}

bool math_matrix_contrastl4x4(const fp32 __array_set1[4][4],const fp32 __array_set2[4][4],const fp32 __Erroe){
    bool __bl=0;
    for(uint8_t i=0;i<4;++i){
        for(uint8_t j=0;j<4;++j){
            if(__array_set1[i][j]>=__array_set2[i][j]-__Erroe&&
                    __array_set1[i][j]<=__array_set2[i][j]+__Erroe)__bl=1;
            else {
                return 0;
            }
        }
    }
    return __bl;
}
fp32 __array_math[4][4];
void math_matrix_multiplication4x4(const fp32 __array1[4][4],const fp32 __array2[4][4],fp32 __array_ret[4][4]){
     
	
	for(uint8_t i=0;i<4;++i){
        for(uint8_t j=0;j<4;++j){
            
			__array_math[i][j]=0;
            for(uint8_t v=0;v<4;++v){
                __array_math[i][j]+=__array1[i][v]*__array2[v][j];
            }
        
        }
    }
	math_matrix_equal4x4(__array_math,__array_ret);
}

void math_matrix_DH(fp32 __array_ret[4][4],const fp32 __theta,const fp32 __alpha,const fp32 __a,const fp32 __d){
    __array_ret[0][0] = arm_cos_f32(__theta);
    __array_ret[0][1] = -arm_sin_f32(__theta);
    __array_ret[0][2] = 0;
    __array_ret[0][3] = __a;
    
    __array_ret[1][0] = arm_sin_f32(__theta)*arm_cos_f32(__alpha);
    __array_ret[1][1] = arm_cos_f32(__theta)*arm_cos_f32(__alpha);
    __array_ret[1][2] = -arm_sin_f32(__alpha);
    __array_ret[1][3] = -__d*arm_sin_f32(__alpha);

    __array_ret[2][0] = arm_sin_f32(__theta)*arm_sin_f32(__alpha);
    __array_ret[2][1] = arm_cos_f32(__theta)*arm_sin_f32(__alpha);
    __array_ret[2][2] = arm_cos_f32(__alpha);
    __array_ret[2][3] = __d*arm_cos_f32(__alpha);    
    
    __array_ret[3][0] = 0;
    __array_ret[3][1] = 0;
    __array_ret[3][2] = 0;
    __array_ret[3][3] = 1;
}

// % D-H 变换矩阵
// T = [cos(theta), -sin(theta), 0, a;
//      sin(theta)*cos(alpha), cos(theta)*cos(alpha), -sin(alpha), -d*sin(alpha);
//      sin(theta)*sin(alpha), cos(theta)*sin(alpha),  cos(alpha),  d*cos(alpha);
//      0, 0, 0, 1];

void math_matrix_DH3x3(fp32 __array_ret[4][4],const fp32 __theta,const fp32 __alpha){
    __array_ret[0][0] = arm_cos_f32(__theta);
    __array_ret[0][1] = arm_cos_f32(__theta);
    
    __array_ret[1][0] = arm_sin_f32(__theta)*arm_cos_f32(__alpha);
    __array_ret[1][1] = arm_cos_f32(__theta)*arm_cos_f32(__alpha);

    __array_ret[2][0] = arm_sin_f32(__theta)*arm_sin_f32(__alpha);
    __array_ret[2][1] = arm_cos_f32(__theta)*arm_sin_f32(__alpha);
    
}


/**
  * @brief  6×6 矩阵求逆（高斯-约当消元，带主元检测）
  * @param  A[6][6]   输入矩阵
  * @param  A_inv[6][6] 输出逆矩阵
  * @retval true  求逆成功
  * @retval false 矩阵奇异或近似奇异，求逆失败
  */
bool math_matrix_inverse_6x6(const fp32 A[6][6], fp32 A_inv[6][6]) {
    // 增广矩阵 [A | I]
    fp32 temp[6][12];
    uint8_t i, j, k;
    for (i = 0; i < 6; i++) {
        for (j = 0; j < 6; j++) {
            temp[i][j] = A[i][j];
            temp[i][j + 6] = (i == j) ? 1.0f : 0.0f;
        }
    }

    // 前向消元
    for (i = 0; i < 6; i++) {
        // 选主元（列主元）
        uint8_t pivot = i;
        fp32 max_val = fabsf(temp[i][i]);
        for (j = i + 1; j < 6; j++) {
            if (fabsf(temp[j][i]) > max_val) {
                max_val = fabsf(temp[j][i]);
                pivot = j;
            }
        }
        // 检查主元是否过小（奇异）
        if (max_val < 1e-8f) {
            return false;   // 矩阵不可逆
        }
        // 交换行
        if (pivot != i) {
            for (k = 0; k < 12; k++) {
                fp32 tmp = temp[i][k];
                temp[i][k] = temp[pivot][k];
                temp[pivot][k] = tmp;
            }
        }

        // 归一化主元行
        fp32 divisor = temp[i][i];
        for (k = 0; k < 12; k++) {
            temp[i][k] /= divisor;
        }

        // 消去其他行当前列
        for (j = 0; j < 6; j++) {
            if (j == i) continue;
            fp32 factor = temp[j][i];
            for (k = 0; k < 12; k++) {
                temp[j][k] -= factor * temp[i][k];
            }
        }
    }

    // 提取逆矩阵
    for (i = 0; i < 6; i++) {
        for (j = 0; j < 6; j++) {
            A_inv[i][j] = temp[i][j + 6];
        }
    }
    return true;
}
// ---------- 6x6 转置 ----------
void math_matrix_transpose_6x6(const fp32 A[6][6], fp32 AT[6][6]) {
    for (uint8_t i = 0; i < 6; i++)
        for (uint8_t j = 0; j < 6; j++)
            AT[i][j] = A[j][i];
}

// ---------- 6x6 乘 6x1 ----------
void math_matrix_mult_6x6_6(const fp32 A[6][6], const fp32 v[6], fp32 res[6]) {
    for (uint8_t i = 0; i < 6; i++) {
        res[i] = 0.0f;
        for (uint8_t j = 0; j < 6; j++)
            res[i] += A[i][j] * v[j];
    }
}

// ---------- 6x6 矩阵乘法 ----------
void math_matrix_mult_6x6(const fp32 A[6][6], const fp32 B[6][6], fp32 C[6][6]) {
    for (uint8_t i = 0; i < 6; i++)
        for (uint8_t j = 0; j < 6; j++) {
            C[i][j] = 0.0f;
            for (uint8_t k = 0; k < 6; k++)
                C[i][j] += A[i][k] * B[k][j];
        }
}

// ---------- 位姿误差 (位置 + 轴角姿态) ----------
fp32 math_pose_error(const fp32 T_tgt[4][4], const fp32 T_cur[4][4], fp32 err[6]) {
    // 位置误差
    err[0] = T_tgt[0][3] - T_cur[0][3];
    err[1] = T_tgt[1][3] - T_cur[1][3];
    err[2] = T_tgt[2][3] - T_cur[2][3];

    // 姿态误差 (R_err = R_tgt * R_cur^T)
    fp32 R_err[3][3];
    uint8_t i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) {
            R_err[i][j] = 0.0f;
            for (uint8_t k = 0; k < 3; k++)
                R_err[i][j] += T_tgt[i][k] * T_cur[j][k]; // 注意转置：R_cur^T = T_cur[j][i]? 正确应为 T_cur[i][k] * T_tgt? 我们采用常规计算 R_err = R_tgt * R_cur^T，所以 R_cur^T 是转置。这里写成 T_cur[j][k] 是因为原矩阵 T_cur 存储旋转部分，转置即行列互换。
        }
    // 上面循环正确：R_err = T_tgt * T_cur^T，因为 T_cur 的旋转部分为正交矩阵，转置等于逆。这里用 R_err[i][j] = sum_k (T_tgt[i][k] * T_cur[j][k]) 即 R_tgt * (R_cur^T)
    fp32 trace = R_err[0][0] + R_err[1][1] + R_err[2][2];
    fp32 th = acosf((trace - 1.0f) / 2.0f);
    if (th < 1e-6f) {
        err[3] = err[4] = err[5] = 0.0f;
    } else {
        fp32 s = sinf(th);
        fp32 factor = th / (2.0f * s);
        err[3] = factor * (R_err[2][1] - R_err[1][2]);
        err[4] = factor * (R_err[0][2] - R_err[2][0]);
        err[5] = factor * (R_err[1][0] - R_err[0][1]);
    }

    // 返回误差的范数
    fp32 norm = 0.0f;
    for (i = 0; i < 6; i++) norm += err[i] * err[i];
    return sqrtf(norm);
}


// 角度归一到 [-PI, PI]
fp32 wrap_to_pi(fp32 angle) {
    while (angle > PI) angle -= 2.0f * PI;
    while (angle < -PI) angle += 2.0f * PI;
    return angle;
}



/**
  * @brief  几何雅可比（6×6），基于旋量法，无需微扰
  * @param  T_chain[6][4][4]  从基座到各连杆坐标系的齐次变换矩阵
  *         T_chain[0] = T0_1, T_chain[1] = T0_2, ..., T_chain[5] = T0_6
  * @param  p_end[3]  末端执行器原点在基坐标系中的位置
  * @param  J[6][6]   输出雅可比矩阵，行0-2：位置（线速度），行3-5：姿态（角速度）
  */
void math_geometric_jacobian(const fp32 T_chain[6][4][4], const fp32 p_end[3], fp32 J[6][6]) {
    // 初始化 J 为零
    for (uint8_t i = 0; i < 6; i++)
        for (uint8_t j = 0; j < 6; j++)
            J[i][j] = 0.0f;

    fp32 z_prev[3] = {0.0f, 0.0f, 1.0f};   // 基座 Z 轴
    fp32 p_prev[3] = {0.0f, 0.0f, 0.0f};   // 基座原点

    for (uint8_t i = 0; i < 6; i++) {
        // 关节 i+1 的轴线在坐标系 {i} 的 Z 轴方向，即 T_chain[i-1] 的第三列
        if (i > 0) {
            z_prev[0] = T_chain[i-1][0][2];
            z_prev[1] = T_chain[i-1][1][2];
            z_prev[2] = T_chain[i-1][2][2];
            p_prev[0] = T_chain[i-1][0][3];
            p_prev[1] = T_chain[i-1][1][3];
            p_prev[2] = T_chain[i-1][2][3];
        }
        // 线速度部分：z_prev × (p_end - p_prev)
        fp32 dp[3];
        dp[0] = p_end[0] - p_prev[0];
        dp[1] = p_end[1] - p_prev[1];
        dp[2] = p_end[2] - p_prev[2];
        J[0][i] = z_prev[1] * dp[2] - z_prev[2] * dp[1];
        J[1][i] = z_prev[2] * dp[0] - z_prev[0] * dp[2];
        J[2][i] = z_prev[0] * dp[1] - z_prev[1] * dp[0];
        // 角速度部分：z_prev
        J[3][i] = z_prev[0];
        J[4][i] = z_prev[1];
        J[5][i] = z_prev[2];
    }
}

/**
 * @return true=成功，false=求逆失败
 */
bool math_lm_step_safe(const fp32 J[6][6], const fp32 err[6], fp32 lambda, fp32 dq[6]) {
    fp32 JT[6][6], JTJ[6][6], JTJ_inv[6][6];
    math_matrix_transpose_6x6(J, JT);
    math_matrix_mult_6x6(JT, J, JTJ);
    for (uint8_t i = 0; i < 6; i++) JTJ[i][i] += lambda * lambda;

    // 求逆，失败返回false
    if (!math_matrix_inverse_6x6(JTJ, JTJ_inv)) return false;

    fp32 JTe[6];
    math_matrix_mult_6x6_6(JT, err, JTe);
    math_matrix_mult_6x6_6(JTJ_inv, JTe, dq);
    return true;
}

/* ================== 四元数运算实现 ================== */

/**
 * @brief 四元数归一化
 */
Quaternion Quat_Normalize(Quaternion q)
{
    fp32 norm = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (norm < 1e-12f)
    {
        Quaternion ret = {1.0f, 0.0f, 0.0f, 0.0f};
        return ret;
    }
    q.w /= norm;
    q.x /= norm;
    q.y /= norm;
    q.z /= norm;
    return q;
}

/**
 * @brief 四元数共轭
 */
Quaternion Quat_Conjugate(Quaternion q)
{
    q.x = -q.x;
    q.y = -q.y;
    q.z = -q.z;
    return q;
}

/**
 * @brief 四元数逆 (对于单位四元数, 逆 = 共轭)
 */
Quaternion Quat_Inverse(Quaternion q)
{
    return Quat_Conjugate(q);
}

/**
 * @brief 四元数乘法 q = a * b
 */
Quaternion Quat_Mul(Quaternion a, Quaternion b)
{
    Quaternion ret;
    ret.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    ret.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    ret.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    ret.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return ret;
}

/**
 * @brief 从轴角构造四元数
 * @param __angle 旋转角度 (rad)
 * @param __ax, __ay, __az 旋转轴单位向量
 */
Quaternion Quat_From_AxisAngle(fp32 __angle, fp32 __ax, fp32 __ay, fp32 __az)
{
    fp32 half = __angle * 0.5f;
    fp32 s = arm_sin_f32(half);
    Quaternion ret;
    ret.w = arm_cos_f32(half);
    ret.x = __ax * s;
    ret.y = __ay * s;
    ret.z = __az * s;
    return ret;
}

/**
 * @brief 从欧拉角构造四元数 (ZYX内旋顺序: yaw-pitch-roll)
 *
 * 内旋ZYX顺序叠加旋转:
 *   q = q_yaw * q_pitch * q_roll
 */
Quaternion Quat_From_Euler(fp32 __roll, fp32 __pitch, fp32 __yaw)
{
    fp32 cy = arm_cos_f32(__yaw * 0.5f);
    fp32 sy = arm_sin_f32(__yaw * 0.5f);
    fp32 cp = arm_cos_f32(__pitch * 0.5f);
    fp32 sp = arm_sin_f32(__pitch * 0.5f);
    fp32 cr = arm_cos_f32(__roll * 0.5f);
    fp32 sr = arm_sin_f32(__roll * 0.5f);

    Quaternion ret;
    ret.w = cr * cp * cy + sr * sp * sy;
    ret.x = sr * cp * cy - cr * sp * sy;
    ret.y = cr * sp * cy + sr * cp * sy;
    ret.z = cr * cp * sy - sr * sp * cy;
    return ret;
}

/**
 * @brief 四元数转欧拉角 (ZYX内旋顺序)
 */
void Quat_To_Euler(Quaternion q, fp32 *__roll, fp32 *__pitch, fp32 *__yaw)
{
    /* 检查万向锁: sin(pitch) = 2*(w*y - x*z) */
    fp32 sin_pitch = 2.0f * (q.w * q.y - q.x * q.z);
    if (sin_pitch > 1.0f) sin_pitch = 1.0f;
    if (sin_pitch < -1.0f) sin_pitch = -1.0f;

    *__pitch = asin(sin_pitch);

    fp32 sin_roll_cos_pitch = 2.0f * (q.w * q.x + q.y * q.z);
    fp32 cos_roll_cos_pitch = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);
    *__roll = atan2(sin_roll_cos_pitch, cos_roll_cos_pitch);

    fp32 sin_yaw_cos_pitch = 2.0f * (q.w * q.z + q.x * q.y);
    fp32 cos_yaw_cos_pitch = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
    *__yaw = atan2(sin_yaw_cos_pitch, cos_yaw_cos_pitch);
}

/**
 * @brief 四元数转旋转矩阵 (3x3)
 */
void Quat_To_Rotation_Matrix(Quaternion q, fp32 __R[3][3])
{
    fp32 w = q.w, x = q.x, y = q.y, z = q.z;
    fp32 x2 = x * x, y2 = y * y, z2 = z * z;
    fp32 xy = x * y, xz = x * z, yz = y * z;
    fp32 wx = w * x, wy = w * y, wz = w * z;

    __R[0][0] = 1.0f - 2.0f * (y2 + z2);
    __R[0][1] = 2.0f * (xy - wz);
    __R[0][2] = 2.0f * (xz + wy);

    __R[1][0] = 2.0f * (xy + wz);
    __R[1][1] = 1.0f - 2.0f * (x2 + z2);
    __R[1][2] = 2.0f * (yz - wx);

    __R[2][0] = 2.0f * (xz - wy);
    __R[2][1] = 2.0f * (yz + wx);
    __R[2][2] = 1.0f - 2.0f * (x2 + y2);
}

/**
 * @brief 旋转矩阵转四元数
 * 从对角线元素最大的分量开始构造, 保证数值稳定性
 */
Quaternion Quat_From_Rotation_Matrix(const fp32 __R[3][3])
{
    Quaternion ret;
    fp32 trace = __R[0][0] + __R[1][1] + __R[2][2];

    if (trace > 0.0f)
    {
        fp32 s = sqrt(trace + 1.0f) * 2.0f;  /* s = 4*w */
        ret.w = 0.25f * s;
        ret.x = (__R[2][1] - __R[1][2]) / s;
        ret.y = (__R[0][2] - __R[2][0]) / s;
        ret.z = (__R[1][0] - __R[0][1]) / s;
    }
    else if (__R[0][0] > __R[1][1] && __R[0][0] > __R[2][2])
    {
        fp32 s = sqrt(1.0f + __R[0][0] - __R[1][1] - __R[2][2]) * 2.0f;
        ret.w = (__R[2][1] - __R[1][2]) / s;
        ret.x = 0.25f * s;
        ret.y = (__R[0][1] + __R[1][0]) / s;
        ret.z = (__R[0][2] + __R[2][0]) / s;
    }
    else if (__R[1][1] > __R[2][2])
    {
        fp32 s = sqrt(1.0f + __R[1][1] - __R[0][0] - __R[2][2]) * 2.0f;
        ret.w = (__R[0][2] - __R[2][0]) / s;
        ret.x = (__R[0][1] + __R[1][0]) / s;
        ret.y = 0.25f * s;
        ret.z = (__R[1][2] + __R[2][1]) / s;
    }
    else
    {
        fp32 s = sqrt(1.0f + __R[2][2] - __R[0][0] - __R[1][1]) * 2.0f;
        ret.w = (__R[1][0] - __R[0][1]) / s;
        ret.x = (__R[0][2] + __R[2][0]) / s;
        ret.y = (__R[1][2] + __R[2][1]) / s;
        ret.z = 0.25f * s;
    }
    return ret;
}

/**
 * @brief 四元数球面线性插值 (SLERP)
 *
 * 在单位球面上沿最短弧从 q1 平滑过渡到 q2
 * t=0 返回 q1, t=1 返回 q2
 */
Quaternion Quat_Slerp(Quaternion __q1, Quaternion __q2, fp32 __t)
{
    fp32 dot = __q1.w * __q2.w + __q1.x * __q2.x + __q1.y * __q2.y + __q1.z * __q2.z;
    Quaternion q2 = __q2;

    /* 确保走最短弧: 如果点积为负, 翻转q2 */
    if (dot < 0.0f)
    {
        q2.w = -__q2.w;
        q2.x = -__q2.x;
        q2.y = -__q2.y;
        q2.z = -__q2.z;
        dot = -dot;
    }

    const fp32 DOT_THRESHOLD = 0.9995f;

    /* 角度接近0时退化为线性插值再归一化, 防止除零 */
    if (dot > DOT_THRESHOLD)
    {
        Quaternion ret;
        ret.w = __q1.w + __t * (q2.w - __q1.w);
        ret.x = __q1.x + __t * (q2.x - __q1.x);
        ret.y = __q1.y + __t * (q2.y - __q1.y);
        ret.z = __q1.z + __t * (q2.z - __q1.z);
        return Quat_Normalize(ret);
    }

    fp32 theta = acos(dot);
    fp32 sin_theta = arm_sin_f32(theta);
    fp32 s1 = arm_sin_f32((1.0f - __t) * theta) / sin_theta;
    fp32 s2 = arm_sin_f32(__t * theta) / sin_theta;

    Quaternion ret;
    ret.w = s1 * __q1.w + s2 * q2.w;
    ret.x = s1 * __q1.x + s2 * q2.x;
    ret.y = s1 * __q1.y + s2 * q2.y;
    ret.z = s1 * __q1.z + s2 * q2.z;
    return ret;
}

/**
 * @brief 从位置向量和四元数构造4x4齐次变换矩阵
 *
 *  T = | R(q)  pos |
 *      | 0^T    1  |
 */
void Math_Matrix_From_Pos_Quat(const fp32 __pos[3], Quaternion __q, fp32 __T[4][4])
{
    fp32 R[3][3];
    Quat_To_Rotation_Matrix(__q, R);

    for (uint8_t i = 0; i < 3; ++i)
    {
        for (uint8_t j = 0; j < 3; ++j)
        {
            __T[i][j] = R[i][j];
        }
    }
    __T[0][3] = __pos[0];
    __T[1][3] = __pos[1];
    __T[2][3] = __pos[2];

    __T[3][0] = 0.0f;
    __T[3][1] = 0.0f;
    __T[3][2] = 0.0f;
    __T[3][3] = 1.0f;
}

