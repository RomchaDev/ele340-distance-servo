#include "core.h"
#include "scheduler.h"
#include "operations_config.h"

void Core_Start(void)
{
    Operations_Init();                      // defined by each node
}

void Core_Run(void)
{
    for (;;)
        RunDueOperations();
}

// Runs from HAL_Init() on; until Core_Start() all operations are zero (disabled), so none runs.
void Core_Tick(void)
{
    Scheduler_Tick();
}
