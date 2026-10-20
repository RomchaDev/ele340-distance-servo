#include "core.h"
#include "scheduler.h"
#include "operations_config.h"

void Core_Start(void)                       // from main(), after the peripheral setup
{
    Operations_Init();                      // defined by each node
}

void Core_Run(void)                         // from main(), after Core_Start; never returns
{
    for (;;)
        RunDueOperations();
}

// From SysTick_Handler, every 1 ms
void Core_Tick(void)
{
    Scheduler_Tick();
}
