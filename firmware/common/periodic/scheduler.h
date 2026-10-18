// Cooperative scheduler: SysTick marks operations as due, the main loop runs them.

#ifndef SCHEDULER_H
#define SCHEDULER_H

#include "periodic_operation.h"

void Scheduler_Tick(void);                              // every 1 ms (SysTick, via Core_Tick)
void RunDueOperations(void);                            // call continuously from the main loop
Result RunOperationNow(int id);                         // non-periodic run; main context only, never from an ISR
void SetOperationEnabled(int id, bool enabled);         // switch an operation on/off at runtime
void HandleErr(PeriodicOperation *op, Result r);        // called for every processor error

#endif
