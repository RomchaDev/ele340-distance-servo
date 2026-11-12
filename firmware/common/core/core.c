#include "core.h"
#include "scheduler.h"
#include "operations_config.h"

Result Core_Start(void)                     // from main(), after the peripheral setup
{
    return Operations_Init();               // defined by each node
}

void Core_Run(void)                         // from main(), after Core_Start; never returns
{
    for (;;)
        RunDueOperations();
}

// From SysTick_Handler, every 1 ms
Result Core_Tick(void)
{
    return Scheduler_Tick();
}
