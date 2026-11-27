#include "robot_task.h"
#include "alg_slope.h"
#include "motor_task.h"
#include "robot_sports_data.h"
#include "Dynamic.h"
#include "ik.h"
#include "curve.h"

uint8_t control_task_init_bl=0;

extern Class_Motor_LZ motor_lz[motor_LZ_N];
extern motor_lz_control motor_lz_data[motor_LZ_N];

extern Class_Motor_DJ motor_DJ[motor_DJ_N];
extern motor_dj_control motor_dj_data[motor_DJ_N];

extern Class_Motor_DM motor_dm[motor_DM_N];
extern motor_DM_control motor_dm_data[motor_DM_N];

Class_chassis_M4 chassis;

fp32 T_D[4][4];

fp32 out_arm_pos[6];
fp32 Pos_arm[6];
fp32 w_arm[6]={0,0,0,0,0,0};

Class_Slope arm_slope[6];

Dynamic_mechanical_6bot_robot robot_Dynamic;
kinematics_mechanical_6bot_robot  robot_ik;
kinematics_mechanical_6bot_robot  planning_ik;


void robot_init(){
    chassis.Init(chassis_init_xy[0],chassis_init_xy[1],chassis_init_xy[2],chassis_init_xy[3],
            chassis_wheel_init,chassis_wheel_R);

	Pos_arm[0]= motor_dm_data[0].recv.Now_Pos;
	Pos_arm[1]= motor_dm_data[1].recv.Now_Pos;
	Pos_arm[2]= motor_lz_data[0].recv.Now_Pos;
	Pos_arm[3]= motor_dm_data[2].recv.Now_Pos;
	Pos_arm[4]= motor_lz_data[1].recv.Now_Pos;
	Pos_arm[5]= motor_lz_data[2].recv.Now_Pos;
	robot_ik.Init(DH,Pos_arm);
	planning_ik.Init(DH, Pos_arm);

	robot_ik.set_joint_feedback(Pos_arm);
	planning_ik.set_joint_feedback(Pos_arm);

	motor_task_init();
	arm_plan_case_init();
}


void robot_chassis_M_motion(const fp32 __X_Y_W[3]){

    chassis.count(__X_Y_W);
    for(uint8_t i=0;i<4;i++){
        motor_dj_data[i].send.W = chassis.Get_Speed(i);
    }

}


void arm_control_task_ik(){

	Pos_arm[0]= motor_dm_data[0].recv.Now_Pos;
	Pos_arm[1]= motor_dm_data[1].recv.Now_Pos;
	Pos_arm[2]= motor_lz_data[0].recv.Now_Pos;
	Pos_arm[3]= motor_dm_data[2].recv.Now_Pos;
	Pos_arm[4]= motor_lz_data[1].recv.Now_Pos;
	Pos_arm[5]= motor_lz_data[2].recv.Now_Pos;

	robot_ik.arm_correct_solution(Pos_arm,T_D);
	robot_ik.set_joint_feedback(Pos_arm);
	robot_ik.arm_invesre_calculation(T_D);

    debug_current_pos[0] = T_D[0][3];
    debug_current_pos[1] = T_D[1][3];
    debug_current_pos[2] = T_D[2][3];

    fp32 R[3][3];
    for (uint8_t i = 0; i < 3; i++)
        for (uint8_t j = 0; j < 3; j++)
            R[i][j] = T_D[i][j];
    Quaternion q = Quat_From_Rotation_Matrix(R);
    Quat_To_Euler(q, &debug_current_euler[0], &debug_current_euler[1], &debug_current_euler[2]);

}


void arm_control_task_init(){
	Pos_arm[0]= motor_dm_data[0].recv.Now_Pos;
	Pos_arm[1]= motor_dm_data[1].recv.Now_Pos;
	Pos_arm[2]= motor_lz_data[0].recv.Now_Pos;
	Pos_arm[3]= motor_dm_data[2].recv.Now_Pos;
	Pos_arm[4]= motor_lz_data[1].recv.Now_Pos;
	Pos_arm[5]= motor_lz_data[2].recv.Now_Pos;

	robot_ik.arm_correct_solution(Pos_arm,T_D);
	robot_ik.set_joint_feedback(Pos_arm);
	robot_ik.arm_invesre_calculation(T_D);

	motor_dm_data[0].send.Pos=robot_ik.Get_Motor_Out_Pos(1);
	motor_dm_data[1].send.Pos=robot_ik.Get_Motor_Out_Pos(2);
	motor_lz_data[0].send.Pos=robot_ik.Get_Motor_Out_Pos(3);
	motor_dm_data[2].send.Pos=robot_ik.Get_Motor_Out_Pos(4);
	motor_lz_data[1].send.Pos=robot_ik.Get_Motor_Out_Pos(5);
	motor_lz_data[2].send.Pos=robot_ik.Get_Motor_Out_Pos(6);

}

uint8_t   debug_current_out = 0;

void arm_control_task_T(){
	/* 读反馈并转换到关节角空间，再传入动力学 */
	{
		fp32 raw[6], q_arm[6], qd_arm[6];

		raw[0] = motor_dm_data[0].recv.Now_Pos;
		raw[1] = motor_dm_data[1].recv.Now_Pos;
		raw[2] = motor_lz_data[0].recv.Now_Pos;
		raw[3] = motor_dm_data[2].recv.Now_Pos;
		raw[4] = motor_lz_data[1].recv.Now_Pos;
		raw[5] = motor_lz_data[2].recv.Now_Pos;

		w_arm[0] = motor_dm_data[0].send.W;
		w_arm[1] = motor_dm_data[1].send.W;
		w_arm[2] = motor_lz_data[0].send.W;
		w_arm[3] = motor_dm_data[2].send.W;
		w_arm[4] = motor_lz_data[1].send.W;
		w_arm[5] = motor_lz_data[2].send.W;

		for (int k = 0; k < 6; k++) {
			q_arm[k]  = raw[k]  / (fp32)arm_plus_minus[k];
			qd_arm[k] = w_arm[k] / (fp32)arm_plus_minus[k];
		}
		robot_Dynamic.Dynamic_T_FeedForward_count(q_arm, qd_arm);
	}

	motor_dm_data[0].send.T_ff = 0;
	motor_dm_data[1].send.T_ff = robot_Dynamic.Get_T_ff(2);
	motor_lz_data[0].send.T_ff = robot_Dynamic.Get_T_ff(3);
	motor_dm_data[2].send.T_ff = 0;
	motor_lz_data[1].send.T_ff = robot_Dynamic.Get_T_ff(5);
	motor_lz_data[2].send.T_ff = 0;


	motor_dm_data[0].send.Kp=10.0;
	motor_dm_data[0].send.Kd=0.5f;
	motor_dm_data[1].send.Kp=50.0;
	motor_dm_data[1].send.Kd=3.0f;
	motor_lz_data[0].send.Kp=40.0f;
	motor_lz_data[0].send.Kd=2.5f;
	motor_dm_data[2].send.Kp=10.0f;
	motor_dm_data[2].send.Kd=0.02f;
	motor_lz_data[1].send.Kp=5.0f;
	motor_lz_data[1].send.Kd=0.5f;
	motor_lz_data[2].send.Kp=10.0f;
	motor_lz_data[2].send.Kd=1.0f;
	if(debug_current_out==1){
		for(uint8_t i=0;i<3;++i){
			debug_target_pos[i]=debug_current_pos[i];
			debug_target_euler[i]=debug_current_euler[i];
		}
		debug_current_out=0;
	}

}

/* ================== 运动规划控制（关空间梯形逼近） ================== */

static Class_S_Curve   planner;
static bool            planning_initialized = false;

fp32 planning_T_des[4][4];
fp32 planning_s = 0.0f;

fp32 planning_start_pos[3];
fp32 planning_target_pos[3];
Quaternion planning_start_q;
Quaternion planning_target_q;

/* 关空间目标：启动时 IK 一次，之后每周期斜坡逼近 */
static fp32             joint_target[6];
static Class_Slope      joint_slope[6];

bool   arm_plan_active = false;


/* ===== 调试数组 ===== */
fp32 debug_target_pos[3] = {300.0f, 0.0f, 400.0f};
fp32 debug_target_euler[3] = {0.0f, 0.0f, 0.0f};
fp32 arm_motion_time = 1.0f;  /* 运动总时间（秒） */
fp32 debug_current_pos[3] = {0.0f, 0.0f, 0.0f};
fp32 debug_current_euler[3] = {0.0f, 0.0f, 0.0f};

/**
 * @brief 初始化运动规划器
 */
void arm_planning_init(void)
{
    fp32 q_fb[6];
    q_fb[0] = motor_dm_data[0].recv.Now_Pos;
    q_fb[1] = motor_dm_data[1].recv.Now_Pos;
    q_fb[2] = motor_lz_data[0].recv.Now_Pos;
    q_fb[3] = motor_dm_data[2].recv.Now_Pos;
    q_fb[4] = motor_lz_data[1].recv.Now_Pos;
    q_fb[5] = motor_lz_data[2].recv.Now_Pos;
    planning_ik.set_joint_feedback(q_fb);

    fp32 T_cur[4][4];
    robot_ik.arm_correct_solution(q_fb, T_cur);

    planning_start_pos[0] = T_cur[0][3];
    planning_start_pos[1] = T_cur[1][3];
    planning_start_pos[2] = T_cur[2][3];

    fp32 R[3][3];
    for (uint8_t i = 0; i < 3; i++)
        for (uint8_t j = 0; j < 3; j++)
            R[i][j] = T_cur[i][j];
    planning_start_q = Quat_From_Rotation_Matrix(R);

    planning_target_pos[0] = planning_start_pos[0];
    planning_target_pos[1] = planning_start_pos[1];
    planning_target_pos[2] = planning_start_pos[2];
    planning_target_q = planning_start_q;

    planner.Init(1.0f, 0.5f, 2.0f, 20.0f);
    arm_plan_active = false;
    planning_initialized = true;
}

/**
 * @brief 启动一次笛卡尔空间规划（关空间斜坡）
 */
void arm_planning_start(const fp32 __target_pos[3], Quaternion __target_q,
                         fp32 __T_total)
{
    if (!planning_initialized) return;

    fp32 q_fb[6];
    q_fb[0] = motor_dm_data[0].recv.Now_Pos;
    q_fb[1] = motor_dm_data[1].recv.Now_Pos;
    q_fb[2] = motor_lz_data[0].recv.Now_Pos;
    q_fb[3] = motor_dm_data[2].recv.Now_Pos;
    q_fb[4] = motor_lz_data[1].recv.Now_Pos;
    q_fb[5] = motor_lz_data[2].recv.Now_Pos;
    planning_ik.set_joint_feedback(q_fb);

    fp32 T_cur[4][4];
    robot_ik.arm_correct_solution(q_fb, T_cur);

    planning_start_pos[0] = T_cur[0][3];
    planning_start_pos[1] = T_cur[1][3];
    planning_start_pos[2] = T_cur[2][3];

    fp32 R[3][3];
    for (uint8_t i = 0; i < 3; i++)
        for (uint8_t j = 0; j < 3; j++)
            R[i][j] = T_cur[i][j];
    planning_start_q = Quat_From_Rotation_Matrix(R);

    planning_target_pos[0] = __target_pos[0];
    planning_target_pos[1] = __target_pos[1];
    planning_target_pos[2] = __target_pos[2];
    planning_target_q = __target_q;

    /* 对目标位姿做一次 IK，存目标关节角 */
    {
        fp32 T_tgt[4][4];
        Math_Matrix_From_Pos_Quat(__target_pos, __target_q, T_tgt);
        planning_ik.arm_invesre_calculation(T_tgt);
        for (int k = 0; k < 6; k++){
            joint_target[k] = planning_ik.Get_Motor_Out_Pos(k+1);
            Pos_arm[k] = q_fb[k];
        }
    }

    /* 初始化斜坡：速度 = 最大移动距离 / (T_total * 1000)，每 1ms 步进 */
    {
        float motor_now[6];
        motor_now[0] = motor_dm_data[0].recv.Now_Pos;
        motor_now[1] = motor_dm_data[1].recv.Now_Pos;
        motor_now[2] = motor_lz_data[0].recv.Now_Pos;
        motor_now[3] = motor_dm_data[2].recv.Now_Pos;
        motor_now[4] = motor_lz_data[1].recv.Now_Pos;
        motor_now[5] = motor_lz_data[2].recv.Now_Pos;

        for (int k = 0; k < 6; k++) {
            fp32 d = joint_target[k] - motor_now[k];
            fp32 abs_d = fabsf(d);
            fp32 speed = (abs_d > 0.0001f) ? (abs_d / (__T_total * 1000.0f)) : 0.001f;
            if (speed < 0.001f) speed = 0.001f;
            joint_slope[k].Init(speed, speed, Slope_First_TARGET);
            joint_slope[k].Set_Now_Planning(motor_now[k]);
            joint_slope[k].Set_Target(joint_target[k]);
        }
    }

    arm_plan_active = true;
}

bool arm_planning_is_finished(void)
{
    return !arm_plan_active;
}

bool arm_planning_update(void)
{
    if (!planning_initialized || !arm_plan_active)
        return false;

    /* ---------- 1. 斜坡步进目标关节角 ---------- */
    bool all_done = true;
    for (int k = 0; k < 6; k++) {
        Pos_arm[k] = joint_slope[k].TIM_Calculate_PeriodElapsedCallback(Pos_arm[k], joint_target[k]);
        if (fabsf(Pos_arm[k] - joint_target[k]) > 0.0005f) all_done = false;
    }

    /* 动力学前馈 */
    w_arm[0] = motor_dm_data[0].send.W;
    w_arm[1] = motor_dm_data[1].send.W;
    w_arm[2] = motor_lz_data[0].send.W;
    w_arm[3] = motor_dm_data[2].send.W;
    w_arm[4] = motor_lz_data[1].send.W;
    w_arm[5] = motor_lz_data[2].send.W;

    /* 动力学前馈 — 将 Pos_arm/w_arm 从电机原始值空间转换到关节角空间 */
    {
        fp32 q_arm[6], qd_arm[6];
        for (int k = 0; k < 6; k++) {
            q_arm[k]  = Pos_arm[k]  / (fp32)arm_plus_minus[k];
            qd_arm[k] = w_arm[k]   / (fp32)arm_plus_minus[k];
        }
        robot_Dynamic.Dynamic_T_FeedForward_count(q_arm, qd_arm);
    }

    motor_dm_data[0].send.T_ff = 0;
    motor_dm_data[1].send.T_ff =  robot_Dynamic.Get_T_ff(2);
    motor_lz_data[0].send.T_ff =  robot_Dynamic.Get_T_ff(3);
    motor_dm_data[2].send.T_ff =  0;
    motor_lz_data[1].send.T_ff =  robot_Dynamic.Get_T_ff(5);
    motor_lz_data[2].send.T_ff =  0;

    /* ---------- 3. 电机输出 ---------- */
    motor_dm_data[0].send.Pos = Pos_arm[0];
    motor_dm_data[1].send.Pos = Pos_arm[1];
    motor_lz_data[0].send.Pos = Pos_arm[2];
    motor_dm_data[2].send.Pos = Pos_arm[3];
    motor_lz_data[1].send.Pos = Pos_arm[4];
    motor_lz_data[2].send.Pos = Pos_arm[5];

    /* ---------- 4. 检查完成 ---------- */
    if (all_done)
    {
        arm_plan_active = false;
        return false;
    }
    return true;
}

/* ================== 调试控制 ================== */

void arm_plan_case_init(void)
{
    arm_planning_init();
}

void arm_plan_case_start(void)
{
    Quaternion target_q = Quat_From_Euler(debug_target_euler[0],
                                          debug_target_euler[1],
                                          debug_target_euler[2]);
    arm_planning_start(debug_target_pos, target_q,arm_motion_time);
    arm_plan_active = true;
}

void arm_plan_case_loop(void)
{
    if (!arm_plan_active && arm_planning_is_finished())
    {
    }
}
