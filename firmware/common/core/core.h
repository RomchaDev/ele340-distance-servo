// Glue between a node's CubeMX project and our code. Called from CubeMX USER CODE sections:
// main() after the MX_..._Init() calls: Core_Start(); Core_Run();  SysTick_Handler(): Core_Tick();

#ifndef CORE_H
#define CORE_H

void Core_Start(void);      // creates the node's operations and starts its UARTs
void Core_Run(void);        // never returns: runs the due operations
void Core_Tick(void);       // every 1 ms, from SysTick_Handler

#endif
