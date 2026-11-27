#include "control_behaviour.h"
#include "math_support.h"
#include "robot_task.h"

void behaviour_control_class::Init(){
	remote_control_init();
	x=0;
	y=0;
	w=0;
	control_mode = control_system_stop;
}
 

void behaviour_control_class::mode_set(){

	if(control_task_init_bl==0)return;

	if(remote_ctrl.rc.s[1]==1&&(remote_ctrl.rc.ch[3]/100==0&&remote_ctrl.rc.ch[2]/100==0
			&&remote_ctrl.rc.ch[0]/100==0)){
		control_mode = control_system_stop;
		
		x= 0;
		y= 0;
		w= 0;
	}else if(remote_ctrl.rc.s[1]==1&&remote_ctrl.rc.s[0]==3&&(remote_ctrl.rc.ch[3]/100!=0
		||remote_ctrl.rc.ch[2]/100!=0||remote_ctrl.rc.ch[0]/100!=0)){

		if(control_mode!=control_system_stop&&control_mode!=control_chassis_run)return;

		control_mode = control_chassis_run;
		x=remote_ctrl.rc.ch[2]/100!=0 ? remote_ctrl.rc.ch[2]/100.0f : 0;
		y=remote_ctrl.rc.ch[3]/100!=0 ? remote_ctrl.rc.ch[3]/100.0f: 0;
		w=remote_ctrl.rc.ch[0]/100!=0 ? remote_ctrl.rc.ch[0]/200.0f : 0;
		if(abs(x)>abs(y)){
			y=0;
		}
		else{
			x=0;
		}


	}else if(remote_ctrl.rc.s[1]==1&&remote_ctrl.rc.s[0]==2&&(remote_ctrl.rc.ch[3]/100!=0
		||remote_ctrl.rc.ch[2]/100!=0||remote_ctrl.rc.ch[0]/100!=0)){

		if(control_mode!=control_system_stop&&control_mode!=control_chassis_run1)return;
		control_mode = control_chassis_run1;
		x=remote_ctrl.rc.ch[2]/100!=0 ? remote_ctrl.rc.ch[2]/100.0f : 0;
		y=remote_ctrl.rc.ch[3]/100!=0 ? remote_ctrl.rc.ch[3]/100.0f: 0;
		w=remote_ctrl.rc.ch[0]/100!=0 ? remote_ctrl.rc.ch[0]/200.0f : 0;

	}else if(remote_ctrl.rc.s[1]==1&&remote_ctrl.rc.s[0]==3){
		if(control_mode!=control_system_stop)return;
		control_mode =  control_arm ;
	
		
		
	}

	

	
}
