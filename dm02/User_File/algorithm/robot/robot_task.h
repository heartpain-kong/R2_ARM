#ifndef ROBOT_TASK_H
#define ROBOT_TASK_H

#include "struct_typedef.h"
#include "math_support.h"

extern uint8_t control_task_init_bl;

void robot_init();

void robot_chassis_M_motion(const fp32 __X_Y_W[3]);
void arm_control_task_ik();
void arm_control_task();
void arm_control_task_T();
void arm_control_task_init();

/* ================== 运动规划控制 ================== */

void arm_planning_init(void);

void arm_planning_start(const fp32 __target_pos[3], Quaternion __target_q,
                         fp32 __T_total);

bool arm_planning_update(void);

void arm_planning_tick(fp32 __dt);

bool arm_planning_is_finished(void);

/* ================== 规划参数（外部可读） ================== */

extern fp32 planning_T_des[4][4];
extern fp32 planning_s;

extern fp32 planning_start_pos[3];
extern fp32 planning_target_pos[3];
extern Quaternion planning_start_q;
extern Quaternion planning_target_q;

extern bool   arm_plan_active;

void arm_plan_case_init(void);
void arm_plan_case_start(void);
void arm_plan_case_loop(void);

/* ================== Debug ================== */

extern fp32 debug_target_pos[3];
extern fp32 debug_target_euler[3];
extern fp32 arm_motion_time;

extern fp32 debug_current_pos[3];
extern fp32 debug_current_euler[3];

#endif
