#include "motor_task.h"
#include "motor_LZ.h"
#include "motor_DJ.h"
#include "motor_YS.h"
#include "motor_DM.h"
#include "crc_ccitt.h"
#include "tim.h"
#include "math_support.h"


extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

//灵足电机类和控制所需数据
Class_Motor_LZ motor_lz[motor_LZ_N];
motor_lz_control motor_lz_data[motor_LZ_N];

//大疆电机类和控制所需数据
Class_Motor_DJ motor_DJ[motor_DJ_N];
motor_dj_control motor_dj_data[motor_DJ_N];

//达妙电机类和控制所需数据
Class_Motor_DM motor_dm[motor_DM_N];
motor_DM_control motor_dm_data[motor_DM_N];

fp32 motor_lz_pid_pos[motor_LZ_N][4]={
	5.0f, 	0.05f,	0.0f,	0.0f,
	2.5f, 	0.04f,	0.0f,	0.0f,
	1.0f, 	0.01f,	0.0f,	0.0f,
};

fp32 motor_lz_pid_w[motor_LZ_N][4]={
	1.0f, 	0.0f,	0.1f,	0.0f,
	0.6f, 	0.0f,	0.05f,	0.0f,
	0.0f, 	0.0f,	0.1f,	0.0f,

};


fp32 motor_dm_pid_pos[motor_DM_N][4]={
	3.0f, 	0.05f,	0.0f,	0.0f,
	8.0f, 	0.3f,	0.0f,	0.0f,
	0.0f, 	0.0f,	0.0f,	0.0f,
};

fp32 motor_dm_pid_w[motor_DM_N][4]={
	0.6f, 	0.0f,	0.05f,	0.0f,
	1.2f, 	0.0f,	0.1f,	0.0f,
	0.0f, 	0.0f,	0.0f,	0.0f,

};

fp32 motor_dj_pid_pos[motor_DJ_N][4]={
	0.6f, 	0.0f,	0.05f,	0.0f,
	1.2f, 	0.0f,	0.1f,	0.0f,
	0.0f, 	0.0f,	0.0f,	0.0f,
	0.6f, 	0.0f,	0.05f,	0.0f,

};

fp32 motor_dj_pid_w[motor_DJ_N][4]={

	3.0f, 	0.15f,	0.0f,	0.0f,
	3.2f, 	0.2f,	0.0f,	0.0f,
	3.2f, 	0.2f,	0.0f,	0.0f,
	3.0f, 	0.15f,	0.0f,	0.0f,
};

void motor_LZ_Data_send(Class_Motor_LZ *__motor_lz,motor_lz_control *__data,const Enum_Motor_LZ_Mode &__Mode);
void motor_DJ_Data_send(Class_Motor_DJ *__motor_dj,Struct_send_motor_DJ data);

void motor_LZ_Data_recv(Class_Motor_LZ *__motor_lz,Struct_recv_motor_Lz *data);
void motor_DJ_Data_recv(Class_Motor_DJ *__motor_dj,Struct_recv_motor_DJ *data);

void motor_DM_Data_send(Class_Motor_DM *__motor_DM,motor_DM_control *__data,const Enum_Motor_DM_Mode &__Mode);
void motor_DM_Data_recv(Class_Motor_DM *__motor_DM,Struct_recv_motor_DM *data);

/**
 * @brief CAN1的回调函数
 * @param Header can指针
 * @param *Buffer CAN接收数据数组
 * @return void
 */
void CAN1_Callback(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer)
{
	
	
    uint8_t id = Header.Identifier >>8;
    uint8_t mode =(Header.Identifier>>24)&0x1F;
    switch (mode)
    {
		case 0x18:
		case 0x02:
			
		if(id==1){
			motor_lz[0].can_recv(Header.Identifier,Buffer);
			motor_LZ_Data_recv(&motor_lz[0],&motor_lz_data[0].recv);

		}else if(id==2){
			motor_lz[1].can_recv(Header.Identifier,Buffer);
			motor_LZ_Data_recv(&motor_lz[1],&motor_lz_data[1].recv);

		}else if(id==3){
			motor_lz[2].can_recv(Header.Identifier,Buffer);
			motor_LZ_Data_recv(&motor_lz[2],&motor_lz_data[2].recv);

		}
        
		break;
		default:
		{
			break;
		}
    }
}

/**
 * @brief CAN2的回调函数
 * @param Header can指针
 * @param *Buffer CAN接收数据数组
 * @return void
 */
void CAN2_Callback(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer)
{
    switch ( Header.Identifier)
	{
		
		case motor_DM_master_id:
		{			
			uint8_t DM_can_recv = Buffer[0] &0x0F;
			if(DM_can_recv==1){
				motor_dm[0].can_recv(Buffer);
				motor_DM_Data_recv(&motor_dm[0],&motor_dm_data[0].recv);
			}else if(DM_can_recv==2){
				motor_dm[1].can_recv(Buffer);
				motor_DM_Data_recv(&motor_dm[1],&motor_dm_data[1].recv);
			}else if(DM_can_recv==3){
				motor_dm[2].can_recv(Buffer);
				motor_DM_Data_recv(&motor_dm[2],&motor_dm_data[2].recv);
			}
		}

		default:
		{
			break;
		}
	}
}


/**
 * @brief CAN3的回调函数
 * @param Header can指针
 * @param *Buffer CAN接收数据数组
 * @return void
 */
uint32_t id;
uint8_t data[8];
void CAN3_Callback(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer)
{
	id =Header.Identifier;
	for(uint8_t v=0;v<8;v++)data[v]=Buffer[v];
  switch ( Header.Identifier)
	{
		
		case CAN_M1_ID:
		case CAN_M2_ID:
		case CAN_M3_ID:
		case CAN_M4_ID:
		case CAN_M5_ID:
		case CAN_M6_ID:
		case CAN_M7_ID:
		case CAN_M8_ID:
		case CAN_M9_ID:
		case CAN_MA_ID:
		case CAN_MB_ID:
		{
			motor_DJ[Header.Identifier-CAN_M1_ID].can_recv(Buffer); 
      motor_DJ_Data_recv(&motor_DJ[Header.Identifier-CAN_M1_ID],
                    &motor_dj_data[Header.Identifier-CAN_M1_ID].recv);
			break;
		}

		default:
		{
			break;
		}
	}
}

/**
 * @brief 灵足电机的接收数据传递
 * @param __motor_lz 电机的类指针
 * @param *data 电机接收数据指针(外部定义方便计算)
 * @return void
 */
void motor_LZ_Data_recv(Class_Motor_LZ *__motor_lz,Struct_recv_motor_Lz *data){
    data->MError = __motor_lz->Get_MError();
    data->mode = __motor_lz->Get_mode();
    data->Now_Angle = __motor_lz->Get_Now_Angle();
    data->Now_Pos = __motor_lz->Get_Now_Pos();
    data->Now_W = __motor_lz->Get_Now_W();
    data->Now_T = __motor_lz->Get_Now_T();
    data->Now_Temperature = __motor_lz->Get_Now_Temperature();
}

/**
 * @brief 灵足电机的发送数据传递
 * @param __motor_lz 电机的类指针
 * @param data 电机发送数据(外部定义方便传递数据)
 * @return void
 */
void motor_LZ_Data_send(Class_Motor_LZ *__motor_lz,motor_lz_control *__data,const Enum_Motor_LZ_Mode &__Mode){
    static fp32 __send_LZ_pos,__send_LZ_T;
    static bool __send_LZ_bl;
    __send_LZ_bl=0;
    __send_LZ_pos = __data->send.Pos;

    if(__data->send.Pos>__data->send.Pos_max) __send_LZ_pos=__data->send.Pos_max,__send_LZ_bl=1;
    else if(__data->send.Pos<__data->send.Pos_min) __send_LZ_pos=__data->send.Pos_min,__send_LZ_bl=1;
    if(__data->recv.Now_Pos>__data->send.Pos_max)__send_LZ_bl=1;
    else if(__data->recv.Now_Pos<__data->send.Pos_min)__send_LZ_bl=1;

    /* 目标与当前位置差过大 → 保护 */
    {
        fp32 diff = __send_LZ_pos - __data->recv.Now_Pos;
        if (diff > 0.2f || diff < -0.2f){ 
			__send_LZ_bl = 1;
			__motor_lz->Set_Angle(0.0f);
			__motor_lz->Set_Pos(0.0f);
			__motor_lz->Set_T(0.0f);
			__motor_lz->Set_W(0.0f);
			__motor_lz->Set_Kp(0.0f);
			__motor_lz->Set_Kd(0.0f);
		}
    }

    if(__Mode==Motor_LZ_T_control){
    
        
        __motor_lz->PID_Pos.Set_Target(__send_LZ_pos);
        __motor_lz->PID_Pos.Set_Now(__data->recv.Now_Pos);
        __motor_lz->PID_Pos.Cout();
        
        __motor_lz->PID_W.Set_Target(__data->send.W);
        __motor_lz->PID_W.Set_Now(__data->recv.Now_W);
        __motor_lz->PID_W.Cout();
        
        if(__send_LZ_bl)
            __send_LZ_T =0 ;
        else 
            __send_LZ_T = __data->send.T_ff  + __motor_lz->PID_W.Get_Out()+__motor_lz->PID_Pos.Get_Out();

        __motor_lz->Set_Angle(0);
        __motor_lz->Set_Pos(__send_LZ_pos);
        __motor_lz->Set_T(__send_LZ_T);

        __motor_lz->Set_W(__data->send.W);
        __motor_lz->Set_Kp( __data->send.Kp);
        __motor_lz->Set_Kd( __data->send.Kd);
    
    }else{
    
        __motor_lz->Set_Angle(__data->send.Angle);
        __motor_lz->Set_Pos(__data->send.Pos);
        __motor_lz->Set_T(__data->send.T);
        __motor_lz->Set_W(__data->send.W);
        __motor_lz->Set_Kp(__data->send.Kp);
        __motor_lz->Set_Kd(__data->send.Kd);
    }
}


/**
 * @brief 灵足电机的初始化
 * @param hfdcan can的指针
 * @param __motor_lz 电机的类指针
 * @param id 电机CAN_id
 * @param *data 电机接收数据指针(外部定义方便计算)
 * @return void
 */
void motor_LZ_Init(FDCAN_HandleTypeDef *hfdcan,Class_Motor_LZ *__motor_lz,const motor_LZ_Model __model,uint8_t id,motor_lz_control *data){
    __motor_lz->Init(hfdcan,id,__model,Motor_LZ_Pos_control);
    HAL_Delay(1);
    while(__motor_lz->Get_Now_Angle() ==0){
        __motor_lz->lose();
        
        HAL_Delay(1);
    }
    HAL_Delay(1);
    while(__motor_lz->Get_mode() ==0){
        __motor_lz->enable();
        
        HAL_Delay(1);
    }
    motor_LZ_Data_recv(__motor_lz,&data->recv);
    __motor_lz->active_recv(1);
	HAL_Delay(1);
	data->send.Angle = data->recv.Now_Angle;
	data->send.Pos = data->recv.Now_Pos ;
    __motor_lz->Set_Status(Motor_LZ_Status_ENABLE);

}

/**
 * @brief 大疆电机的发送数据传递
 * @param __motor_dj 电机的类指针
 * @param data 电机发送数据(外部定义方便传递数据)
 * @return void
 */
void motor_DJ_Data_send(Class_Motor_DJ *__motor_dj,Struct_send_motor_DJ data){
    __motor_dj->Set_Pos(data.Pos);
    __motor_dj->Set_T(data.T);
    __motor_dj->Set_W(data.W);
}

/**
 * @brief 大疆电机的发送数据传递
 * @param __motor_dj 电机的类指针
 * @param *data 电机接收数据指针(外部定义方便计算)
 * @return void
 */
void motor_DJ_Data_recv(Class_Motor_DJ *__motor_dj,Struct_recv_motor_DJ *data){
    data->Now_pos = __motor_dj->Get_Now_pos();
    data->Now_T = __motor_dj->Get_Now_T();
    data->Now_W = __motor_dj->Get_Now_W();
}

/**
 * @brief 大疆电机的初始化
 * @param hfdcan can的指针
 * @param __motor_dj 电机的类指针
 * @param id 电机CAN_id
 * @param *data 电机接收数据指针(外部定义方便计算)
 * @return void
 */
void motor_DJ_Init(FDCAN_HandleTypeDef *hfdcan,Class_Motor_DJ *__motor_dj,uint8_t id,Struct_recv_motor_DJ *data){
    __motor_dj->Init(hfdcan,id,MOTOR_DJ_M3508,motor_DJ_speed);
    HAL_Delay(1);
    while(__motor_dj->Get_Now_pos() ==0){
        HAL_Delay(1);
    }
    motor_DJ_Data_recv(__motor_dj,data);
}

/**
 * @brief 达妙电机的接收数据传递
 * @param __motor_DM 电机的类指针
 * @param data 电机接收数据指针(外部定义方便计算)
 * @return void
 */
void motor_DM_Data_recv(Class_Motor_DM *__motor_DM,Struct_recv_motor_DM *data){
    data->MError = __motor_DM->Get_MError();
    data->mode = __motor_DM->Get_mode();
    data->Now_Angle = __motor_DM->Get_Now_Angle();
    data->Now_Pos = __motor_DM->Get_Now_Pos();
    data->Now_W = __motor_DM->Get_Now_W();
    data->Now_T = __motor_DM->Get_Now_T();
    data->motor_Temperature = __motor_DM->Get_motor_Temperature();
    data->mos_Temperature = __motor_DM->Get_mos_Temperature();

}


/**
 * @brief 达妙电机的发送数据传递
 * @param __motor_DM 电机的类指针
 * @param data 电机发送数据(外部定义方便传递数据)
 * @return void
 */
void motor_DM_Data_send(Class_Motor_DM *__motor_DM,motor_DM_control *__data,const Enum_Motor_DM_Mode &__Mode){
    static fp32 __send_DM_pos,__send_DM_T;
    static bool __send_DM_bl;
    __send_DM_bl=0;
    __send_DM_pos = __data->send.Pos;

    if(__data->send.Pos>__data->send.Pos_max) __send_DM_pos=__data->send.Pos_max,__send_DM_bl=1;
    else if(__data->send.Pos<__data->send.Pos_min) __send_DM_pos=__data->send.Pos_min,__send_DM_bl=1;
    if(__data->recv.Now_Pos>__data->send.Pos_max)__send_DM_bl=1;
    else if(__data->recv.Now_Pos<__data->send.Pos_min)__send_DM_bl=1;

    /* 目标与当前位置差过大 → 保护 */
    {
        fp32 diff = __send_DM_pos - __data->recv.Now_Pos;
        if (diff > 0.2f || diff < -0.2f) {
			__send_DM_bl = 1;
			__motor_DM->Set_Angle(0);
			__motor_DM->Set_Pos(0);
			__motor_DM->Set_T(0);
			__motor_DM->Set_W(0);
			__motor_DM->Set_Kp(0);
			__motor_DM->Set_Kd(0);
		}
    }

    if(__Mode==Motor_DM_T_control){
    
        
        __motor_DM->PID_Pos.Set_Target(__send_DM_pos);
        __motor_DM->PID_Pos.Set_Now(__data->recv.Now_Pos);
        __motor_DM->PID_Pos.Cout();
        
        __motor_DM->PID_W.Set_Target(__data->send.W);
        __motor_DM->PID_W.Set_Now(__data->recv.Now_W);
        __motor_DM->PID_W.Cout();
        
        if(__send_DM_bl)
            __send_DM_T =0 ;
        else 
            __send_DM_T = __data->send.T_ff  + __motor_DM->PID_W.Get_Out()+__motor_DM->PID_Pos.Get_Out();

        __motor_DM->Set_Angle(0);
        __motor_DM->Set_Pos(__send_DM_pos);
        __motor_DM->Set_T(__send_DM_T);

        __motor_DM->Set_W(__data->send.W);
        __motor_DM->Set_Kp( __data->send.Kp);
        __motor_DM->Set_Kd( __data->send.Kd);
    
    }else{
    
        __motor_DM->Set_Angle(__data->send.Angle);
        __motor_DM->Set_Pos(__data->send.Pos);
        __motor_DM->Set_T(__data->send.T);
        __motor_DM->Set_W(__data->send.W);
        __motor_DM->Set_Kp(__data->send.Kp);
        __motor_DM->Set_Kd(__data->send.Kd);
    }
}

/**
 * @brief 达妙电机的初始化
 * @param hfdcan can的指针
 * @param __motor_DM 电机的类指针
 * @param id 电机CAN_id
 * @param *data 电机接收数据指针(外部定义方便计算)
 * @return void
 */
void motor_DM_Init(FDCAN_HandleTypeDef *hfdcan,Class_Motor_DM *__motor_DM ,const motor_DM_Model __model,uint8_t id,motor_DM_control *data){
    __motor_DM->Init(hfdcan,id,__model,Motor_DM_Pos_control);
    HAL_Delay(10);
    
    while(__motor_DM->Get_Now_Pos() ==0){
        __motor_DM->enable();
        HAL_Delay(1);
    }
	
    motor_DM_Data_recv(__motor_DM,&data->recv);
	 motor_DM_Data_recv(__motor_DM,&data->recv);
    data->send.Pos = data->recv.Now_Pos;
    data->send.Angle = data->recv.Now_Angle;
	
    HAL_Delay(1);

}

/**
 * @brief 电机的初始化
 * @return void
 */
void motor_task_init(){


    //大疆电机的初始化
   bsp_can_init(&hfdcan3,CAN3_Callback);//CAN2回调函数的初始化
   for(uint8_t i=0;i<motor_DJ_N;i++){
       motor_DJ_Init(&hfdcan3,&motor_DJ[i],1+i,&motor_dj_data[i].recv);
	    motor_DJ[i].PID_speed.Init(motor_dj_pid_w[i][0],motor_dj_pid_w[i][1],
			motor_dj_pid_w[i][2],motor_dj_pid_w[i][3],10000.0f,10000.0f);
    	motor_DJ[i].PID_Angle.Init(motor_dj_pid_pos[i][0],motor_dj_pid_pos[i][1],
			motor_dj_pid_pos[i][2],motor_dj_pid_pos[i][3],10000.0f,10000.0f);
   }

   // 达妙电机的初始化
    bsp_can_init(&hfdcan2,CAN2_Callback);//CAN3回调函数的初始化
	motor_DM_Init(&hfdcan2,&motor_dm[0],MOTOR_DM_J4310,1,&motor_dm_data[0]);
   
	motor_dm_data[0].send.Pos_max = PI;
	motor_dm_data[0].send.Pos_min = -PI;
   
   	motor_dm[0].PID_Pos.Init(motor_dm_pid_pos[0][0],motor_dm_pid_pos[0][1],motor_dm_pid_pos[0][2],
		motor_dm_pid_pos[0][3],3.0f,1.0f);

	motor_dm[0].PID_W.Init(motor_dm_pid_w[0][0],motor_dm_pid_w[0][1],motor_dm_pid_w[0][2],
		motor_dm_pid_w[0][3],3.0f,1.0f);
   
    motor_DM_Init(&hfdcan2,&motor_dm[1],MOTOR_DM_J10010L,2,&motor_dm_data[1]);
	
   	motor_dm_data[1].send.Pos_max = PI*15.0f/180.0f;
	motor_dm_data[1].send.Pos_min = -PI*170.0f/180.0f;
   
   	motor_dm[1].PID_Pos.Init(motor_dm_pid_pos[1][0],motor_dm_pid_pos[1][1],motor_dm_pid_pos[1][2],
		motor_dm_pid_pos[1][3],50.0f,10.0f);

	motor_dm[1].PID_W.Init(motor_dm_pid_w[1][0],motor_dm_pid_w[1][1],motor_dm_pid_w[1][2],
		motor_dm_pid_w[1][3],50.0f,10.0f);

   	motor_DM_Init(&hfdcan2,&motor_dm[2],MOTOR_DM_G6220,3,&motor_dm_data[2]);
	
   	motor_dm_data[2].send.Pos_max = PI;
	motor_dm_data[2].send.Pos_min = -PI;
   
   	motor_dm[2].PID_Pos.Init(motor_dm_pid_pos[2][0],motor_dm_pid_pos[2][1],motor_dm_pid_pos[2][2],
		motor_dm_pid_pos[2][3],1.0f,1.0f);

	motor_dm[2].PID_W.Init(motor_dm_pid_w[2][0],motor_dm_pid_w[2][1],motor_dm_pid_w[2][2],
		motor_dm_pid_w[2][3],1.0f,1.0f);
    
   	HAL_Delay(2500);
   	//    //灵足电机的初始化
   	bsp_can_init(&hfdcan1,CAN1_Callback);//CAN1回调函数的初始化
   	motor_LZ_Init(&hfdcan1,&motor_lz[0],MOTOR_LZ_02,1,&motor_lz_data[0]);
	
	motor_lz_data[0].send.Pos_max = PI*50.0f/180.0f;
	motor_lz_data[0].send.Pos_min = -PI*50.0f/180.0f;
	
	motor_lz[0].PID_Pos.Init(motor_lz_pid_pos[0][0],motor_lz_pid_pos[0][1],motor_lz_pid_pos[0][2],
		motor_lz_pid_pos[0][3],7.0f,3.0f);

	motor_lz[0].PID_W.Init(motor_lz_pid_w[0][0],motor_lz_pid_w[0][1],motor_lz_pid_w[0][2],
		motor_lz_pid_w[0][3],7.0f,3.0f);

	
  	motor_LZ_Init(&hfdcan1,&motor_lz[1],MOTOR_LZ_05,2,&motor_lz_data[1]);
	
	motor_lz_data[1].send.Pos_max = PI*90/180.0f;
	motor_lz_data[1].send.Pos_min = -PI*15/180.0f;
	
	motor_lz[1].PID_Pos.Init(motor_lz_pid_pos[1][0],motor_lz_pid_pos[1][1],motor_lz_pid_pos[1][2],
		motor_lz_pid_pos[1][3],2.5f,2.0f);

	motor_lz[1].PID_W.Init(motor_lz_pid_w[1][0],motor_lz_pid_w[1][1],motor_lz_pid_w[1][2],
		motor_lz_pid_w[1][3],2.5f,2.0f);

	
   	motor_LZ_Init(&hfdcan1,&motor_lz[2],MOTOR_LZ_05,3,&motor_lz_data[2]);
	motor_lz_data[2].send.Pos_max = PI;
	motor_lz_data[2].send.Pos_min = -PI;
    
	motor_lz[2].PID_Pos.Init(motor_lz_pid_pos[2][0],motor_lz_pid_pos[2][1],motor_lz_pid_pos[2][2],
		motor_lz_pid_pos[2][3],2.5f,2.0f);

	motor_lz[2].PID_W.Init(motor_lz_pid_w[2][0],motor_lz_pid_w[2][1],motor_lz_pid_w[2][2],
		motor_lz_pid_w[2][3],2.5f,2.0f);
    
	
}

void motor_task_zero_init(){


}

/**
 * @brief 电机任务
 * @return void
 */
uint8_t bl;

void motor_task(){
//    //灵足电机的发送
	
	if(bl==0){
		motor_LZ_Data_send(&motor_lz[0],&motor_lz_data[0],Motor_LZ_T_control);	
		motor_lz[0].can_send();
		
		motor_LZ_Data_send(&motor_lz[1],&motor_lz_data[1],Motor_LZ_T_control);	
		motor_lz[1].can_send();
		
		motor_LZ_Data_send(&motor_lz[2],&motor_lz_data[2],Motor_LZ_Pos_control);
		motor_lz[2].can_send();
		

		motor_DM_Data_send (&motor_dm[0],&motor_dm_data[0],Motor_DM_Pos_control);
		motor_dm[0].can_send();
		
		motor_DM_Data_send (&motor_dm[1],&motor_dm_data[1],Motor_DM_T_control);
		motor_dm[1].can_send();

		motor_DM_Data_send (&motor_dm[2],&motor_dm_data[2],Motor_DM_Pos_control);
		motor_dm[2].can_send();
	}else {
//		motor_LZ_Data_send(&motor_lz[0],&motor_lz_data[0],Motor_LZ_T_control);	
//		motor_lz[0].zero();

		motor_LZ_Data_send(&motor_lz[1],&motor_lz_data[1],Motor_LZ_T_control);	
		motor_lz[1].zero();

		motor_LZ_Data_send(&motor_lz[2],&motor_lz_data[2],Motor_LZ_Pos_control);
		motor_lz[2].zero();


//		motor_DM_Data_send (&motor_dm[0],&motor_dm_data[0],Motor_DM_Pos_control);
//		motor_dm[0].zero();

//		motor_DM_Data_send (&motor_dm[1],&motor_dm_data[1],Motor_DM_T_control);
//		motor_dm[1].zero();

		motor_DM_Data_send (&motor_dm[2],&motor_dm_data[2],Motor_DM_Pos_control);
		motor_dm[2].zero();
		bl=0;
	}
   // //大疆电机的数据传递
 	for(uint8_t i=0;i<motor_DJ_N;i++){
		motor_DJ_Data_send(&motor_DJ[i],motor_dj_data[i].send);
	    motor_DJ[i].PID_Calculate_Data();
 	} 
 
   motor_DJ_can_send ();
	
}




