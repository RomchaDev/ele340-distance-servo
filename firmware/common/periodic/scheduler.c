// Processors keep non-reentrant state (e.g. a half-assembled frame), so they run in the main
// context only; an interrupt may only set `due`. Array order is run order: producers before users.

#include "scheduler.h"
#include "operations_config.h"

void Scheduler_Tick(void)                  // every 1 ms, from Core_Tick in the SysTick interrupt
{
    for (int i = 0; i < operationCount; i++) {
        PeriodicOperation *op = &operations[i];
        if (!op->enabled) continue;
        if (++op->ticks >= op->period) {
            op->ticks = 0;                  // always reset, also after a processor error
            if (op->due) op->missedCount++; // previous run has not happened yet: deadline missed
            op->due = true;
        }
    }
}

static Result run(PeriodicOperation *op)
{
    Result r = op->processor(op);
    if (r.code != RES_OK && r.code != RES_NO_DATA)
        HandleErr(op, r);
    return r;
}

void RunDueOperations(void)                // from Core_Run, in the main loop
{
    for (int i = 0; i < operationCount; i++) {
        PeriodicOperation *op = &operations[i];
        if (!op->enabled || !op->due) continue;
        op->due = false;
        run(op);
    }
}

Result RunOperationNow(int id)
{
    if (id < 0 || id >= operationCount) return RESULT(RES_ERR_KIND);
    if (!operations[id].enabled) return RESULT(RES_DISABLED);
    return run(&operations[id]);            // does not touch `due` or `ticks`: the periodic run stays
}

// Write order matters because SysTick may interrupt: enable sets `enabled` last, disable clears it
// first. The operation's own state is kept while disabled.
void SetOperationEnabled(int id, bool enabled)
{
    if (id < 0 || id >= operationCount) return;
    PeriodicOperation *op = &operations[id];
    if (enabled) {
        op->ticks = 0;
        op->due = false;
        op->enabled = true;
    } else {
        op->enabled = false;
        op->due = false;
    }
}

// Counts errors per operation. TODO: fault codes, LEDs, safe state.
void HandleErr(PeriodicOperation *op, Result r)
{
    (void)r;
    op->errorCount++;
}
