#include "pc_task.h"

void pc_task(void)
{
    while (1)
    {
        PC_Info_Upload();
        osDelay(PC_TASK_PERIOD_MS);
    }
}