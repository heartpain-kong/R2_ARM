#ifndef CONTROL_BEHAVIOUR_H
#define CONTROL_BEHAVIOUR_H

#include "struct_typedef.h"

#include "remote_control.h"

enum remoto_control_mode
{
    control_system_stop = 0,
    control_chassis_run =1,
    control_chassis_run1 =2,
    control_arm =3,
};

class behaviour_control_class{

public:
    
    void Init();

    void mode_set();

    inline remoto_control_mode Get_control_mode()const;
 
    inline fp32 Get_X()const;

	inline fp32 Get_Y()const;

	inline fp32 Get_W()const;


protected:

    remoto_control_mode control_mode;
    
    fp32 x;
    fp32 y;
    fp32 w;
    
};


inline remoto_control_mode behaviour_control_class::Get_control_mode()const{
    return control_mode;
}
 
inline fp32 behaviour_control_class::Get_X()const{
    return x;
}

inline fp32 behaviour_control_class::Get_Y()const{
    return y;
}

inline fp32 behaviour_control_class::Get_W()const{
    return w;
}


#endif

