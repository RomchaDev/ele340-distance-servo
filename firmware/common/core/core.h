// Glue between a node's CubeMX project and our code. Called from CubeMX USER CODE sections:
// main() after the MX_..._Init() calls: Core_Start(); Core_Run();  SysTick_Handler(): Core_Tick();

#ifndef CORE_H
#define CORE_H

#include "result.h"

Result Core_Start(void);    // creates the node's operations and starts its UARTs
void Core_Run(void);        // never returns, so no Result: runs the due operations
Result Core_Tick(void);     // every 1 ms, from SysTick_Handler

#endif
