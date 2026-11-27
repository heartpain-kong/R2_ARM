#ifndef ROBOT_SPORTS_DATA_H
#define ROBOT_SPORTS_DATA_H

#include "struct_typedef.h"
#include "chassis.h"

fp32 chassis_init_xy[4][2]={
     1,   -1,
     -1,    -1,
     -1,   1,
     1,   1, 
};
chassis_M_angle chassis_wheel_init[4] = {CHASSIS_B,CHASSIS_A,CHASSIS_B,CHASSIS_A};
fp32 chassis_wheel_R = 127.0f/2.0f;

#endif
