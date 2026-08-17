#include "pc_task.h"


void pc_task(void)
{
    while (1)
    {
        osDelay(PC_TASK_PERIOD_MS);
    }
}