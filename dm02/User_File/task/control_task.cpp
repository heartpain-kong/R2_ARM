#include "control_task.h"
#include "math_support.h"
#include "motor_task.h"
#include "tim.h"
#include "robot_task.h"
#include "control_behaviour.h"
#include "alg_slope.h"

behaviour_control_class behaviour;

Class_Slope behaviour_xy_slope[3];
fp32 behaviour_xyw[3];

uint8_t arm_control_t=0;

/* ===== Debug 触发标志 ===== */
uint8_t debug_start_flag = 0;

void Task1ms_Callback(){
    /* ====== 调试触发（Keil Watch 窗口设 debug_start_flag=1） ====== */
    if (debug_start_flag && !arm_plan_active)
    {
        debug_start_flag = 0;
        arm_plan_case_start();
    }

    behaviour.mode_set();

    /* ====== 底盘控制 ====== */
    {
        remoto_control_mode mode = behaviour.Get_control_mode();
        if (mode == control_chassis_run || mode == control_chassis_run1
            || mode == control_system_stop)
        {
            behaviour_xyw[0] = behaviour_xy_slope[0].TIM_Calculate_PeriodElapsedCallback(behaviour_xyw[0], behaviour.Get_X());
            behaviour_xyw[1] = behaviour_xy_slope[1].TIM_Calculate_PeriodElapsedCallback(behaviour_xyw[1], behaviour.Get_Y());
            behaviour_xyw[2] = behaviour_xy_slope[2].TIM_Calculate_PeriodElapsedCallback(behaviour_xyw[2], behaviour.Get_W());
            robot_chassis_M_motion(behaviour_xyw);
        }
    }

    /* ====== 机械臂控制 ====== */
    if (arm_plan_active)
    {
        /* 规划中：1ms 固定节奏步进斜坡 */
        arm_planning_update();
    }
    else
    {
        if      (arm_control_t == 0) arm_control_task_init();
        else if (arm_control_t == 2) arm_control_task_T();
    }

    /* ====== 电机 CAN 指令发送 ====== */
    motor_task();

    if (!arm_plan_active) arm_plan_case_loop();
    arm_control_task_ik();
}

void Task500us_Callback (){}

void Task25ns_Callback (){}

void control_task_init(){
	behaviour.Init();
	behaviour_xy_slope[0].Init(0.01,0.01,Slope_First_TARGET);
	behaviour_xy_slope[1].Init(0.01,0.01,Slope_First_TARGET);
	behaviour_xy_slope[2].Init(0.01,0.01,Slope_First_TARGET);
	robot_init();

   	HAL_TIM_Base_Start_IT(&htim7);
  	HAL_TIM_Base_Start_IT(&htim8);

	control_task_init_bl=1;
}


void control_task (){
    /* 全部实时控制在 Task1ms_Callback 中完成，主循环保留为空 */
}


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM7)
    {
        Task500us_Callback();
    }
    else if (htim->Instance == TIM8)
    {
        Task1ms_Callback();
    }
	else if (htim->Instance == TIM6)
    {
        Task25ns_Callback();
    }
}
