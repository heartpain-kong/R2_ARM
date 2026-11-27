#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include "struct_typedef.h"

#ifdef __cplusplus

extern "C"
{
#endif

void control_task_init();
void control_task ();

/* ===== Debug 触发标志 ===== */
/**
 * @brief 在 Watch 窗口将此值设为 1, 即用 debug_target_pos/q 启动一次规划
 *        执行完成后自动清零
 */
extern uint8_t debug_start_flag;

#ifdef __cplusplus
};

#endif

#endif
