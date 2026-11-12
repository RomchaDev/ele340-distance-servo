// Cooperative scheduler: SysTick marks operations as due, the main loop runs them.

#ifndef SCHEDULER_H
#define SCHEDULER_H

#include "periodic_operation.h"

Result Scheduler_Tick(void);                            // every 1 ms (SysTick, via Core_Tick)
Result RunDueOperations(void);                          // call continuously from the main loop
Result RunOperationNow(int id);                         // non-periodic run; main context only, never from an ISR
Result SetOperationEnabled(int id, bool enabled);       // switch an operation on/off at runtime
Result HandleErr(PeriodicOperation *op, Result r);      // called for every failed processor run

#endif
