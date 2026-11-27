#include "Dynamic.h"
#include "math_support.h"


void Dynamic_mechanical_6bot_robot::
    Dynamic_T_FeedForward_count(const fp32 *__pos,const fp32 *__W){

   T_ff[0] = 0.38697*__W[0]*T_ff_count_ration*0.5f;

   T_ff[1] = 1.30680 * __W[1] 
      - 0.00016 * arm_cos_f32(__pos[1] + __pos[2]) 
      - 0.84424 * arm_sin_f32(__pos[1] + 1.57078 ) 
      + 0.43505 * arm_sin_f32(__pos[1] + __pos[2])
      + 0.01812 * arm_sin_f32(__pos[3] - __pos[4]) * arm_cos_f32(__pos[1] + __pos[2])
      - 0.01812 * arm_cos_f32(__pos[1] + __pos[2]) * arm_sin_f32(__pos[3] + __pos[4]) 
      + 0.00001 * arm_cos_f32(__pos[1] + __pos[2]) * arm_cos_f32(__pos[3])
      + 0.03304 * arm_cos_f32(__pos[1] + __pos[2]) * arm_sin_f32(__pos[3])
      + 0.03625 * arm_sin_f32(__pos[1] + __pos[2]) * arm_cos_f32(__pos[4])
      - 0.00001 * arm_sin_f32(__pos[1] + __pos[2]) * arm_cos_f32(__pos[5]) * arm_sin_f32(__pos[4]);

   T_ff[1]*=T_ff_count_ration*2;
    
   T_ff[2] = 1.60710 * __W[2] 
      - 0.00016 * arm_cos_f32(__pos[1] + __pos[2]) 
      + 0.43505 * arm_sin_f32(__pos[1] + __pos[2])
      + 0.01812 * arm_sin_f32(__pos[3] - __pos[4]) * arm_cos_f32(__pos[1] + __pos[2])
      - 0.01812 * arm_cos_f32(__pos[1] + __pos[2]) * arm_sin_f32(__pos[3] + __pos[4]) 
      + 0.00001 * arm_cos_f32(__pos[1] + __pos[2]) * arm_cos_f32(__pos[3])
      + 0.03304 * arm_cos_f32(__pos[1] + __pos[2]) * arm_sin_f32(__pos[3])
      + 0.03625 * arm_sin_f32(__pos[1] + __pos[2]) * arm_cos_f32(__pos[4])
      - 0.00001 * arm_sin_f32(__pos[1] + __pos[2]) * arm_cos_f32(__pos[5]) * arm_sin_f32(__pos[4]);

   T_ff[2]*=T_ff_count_ration*0.4f;

   T_ff[3] = 0.01898 * __W[3] 
      + 0.01812 * arm_cos_f32(__pos[3] - __pos[4]) * arm_sin_f32(__pos[1] + __pos[2]) 
      - 0.01812 * arm_cos_f32(__pos[3] + __pos[4]) * arm_sin_f32(__pos[1] + __pos[2]) 
      + 0.03304 * arm_sin_f32(__pos[1] + __pos[2]) * arm_cos_f32(__pos[3]);
    
   T_ff[3]*=T_ff_count_ration;

   T_ff[4] = 0.02783 * __W[4] 
      - 0.01812 * arm_cos_f32(__pos[3] - __pos[4]) * arm_sin_f32(__pos[1] + __pos[2]) 
      - 0.01812 * arm_cos_f32(__pos[3] + __pos[4]) * arm_sin_f32(__pos[1] + __pos[2]) 
      + 0.03625 * arm_cos_f32(__pos[1] + __pos[2]) * arm_sin_f32(__pos[4]) 
      + 0.00001 * arm_cos_f32(__pos[1] + __pos[2]) * arm_cos_f32(__pos[5]) * arm_cos_f32(__pos[4]);
    
   T_ff[4]*=T_ff_count_ration*-0.2;

   T_ff[5] = 0.02855 * __W[5]
      -0.00001*arm_cos_f32(__pos[1] + __pos[2]) * arm_sin_f32(__pos[4]) * arm_sin_f32(__pos[5]);
    
   T_ff[5]*=T_ff_count_ration;
   

}

