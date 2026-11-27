#ifndef MOTOR_TASK_H
#define MOTOR_TASK_H

#include "motor_LZ.h"
#include "motor_DJ.h"
#include "motor_YS.h"
#include "motor_DM.h"

#define motor_DM_N 3
#define motor_LZ_N 3
#define motor_DJ_N 4

//灵足电机类和控制所需数据
extern Class_Motor_LZ motor_lz[motor_LZ_N];
extern motor_lz_control motor_lz_data[motor_LZ_N];

//大疆电机类和控制所需数据
extern Class_Motor_DJ motor_DJ[motor_DJ_N];
extern motor_dj_control motor_dj_data[motor_DJ_N];


//达妙电机类和控制所需数据
extern Class_Motor_DM motor_dm[motor_DM_N];
extern motor_DM_control motor_dm_data[motor_DM_N];


void motor_LZ_Data_send(Class_Motor_LZ *__motor_lz,motor_lz_control data,const Enum_Motor_LZ_Mode &__Mode);
void motor_DJ_Data_send(Class_Motor_DJ *__motor_dj,Struct_send_motor_DJ data);

void motor_LZ_Data_recv(Class_Motor_LZ *__motor_lz,Struct_recv_motor_Lz *data);
void motor_DJ_Data_recv(Class_Motor_DJ *__motor_dj,Struct_recv_motor_DJ *data);

void motor_DM_Data_recv(Class_Motor_DM *__motor_DM,Struct_recv_motor_DM *data);
void motor_DM_Data_send(Class_Motor_DM *__motor_DM,motor_DM_control data,const Enum_Motor_DM_Mode &__Mode);


void motor_task_init();
void motor_task();


#endif
