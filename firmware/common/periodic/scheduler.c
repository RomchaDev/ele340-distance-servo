// Processors keep non-reentrant state (e.g. a half-assembled frame), so they run in the main
// context only; an interrupt may only set `due`. Array order is run order: producers before users.

#include "scheduler.h"
#include "operations_config.h"

#define MISS_AFTER_MS 5u                    // a long pass delays the 1 ms operations by 1-2 ms: not a miss

Result Scheduler_Tick(void)                // every 1 ms, from Core_Tick in the SysTick interrupt
{
    for (int i = 0; i < operationCount; i++) {
        PeriodicOperation *op = &operations[i];
        if (!op->enabled) continue;
        if (op->due && ++op->waited == MISS_AFTER_MS) op->missedCount++;   // once per late run
        if (++op->ticks >= op->period) {
            op->ticks = 0;                  // also after a processor error
            if (!op->due) op->waited = 0;
            op->due = true;
        }
    }
    return RESULT(RES_OK);
}

static Result run(PeriodicOperation *op)
{
    Result r = op->processor(op);
    if (r.code != RES_OK && r.code != RES_NO_DATA)
        HandleErr(op, r);
    return r;
}

// The results are consumed by HandleErr; the loop itself cannot fail.
Result RunDueOperations(void)              // from Core_Run, in the main loop
{
    for (int i = 0; i < operationCount; i++) {
        PeriodicOperation *op = &operations[i];
        if (!op->enabled || !op->due) continue;
        op->due = false;
        run(op);
    }
    return RESULT(RES_OK);
}

Result RunOperationNow(int id)
{
    if (id < 0 || id >= operationCount) return RESULT(RES_ERR_KIND);
    if (!operations[id].enabled) return RESULT(RES_DISABLED);
    return run(&operations[id]);            // does not touch `due` or `ticks`: the periodic run stays
}

// Write order matters because SysTick may interrupt: enable sets `enabled` last, disable clears it
// first. The operation's own state is kept while disabled.
Result SetOperationEnabled(int id, bool enabled)
{
    if (id < 0 || id >= operationCount) return RESULT(RES_ERR_KIND);
    PeriodicOperation *op = &operations[id];
    if (enabled) {
        op->ticks = 0;
        op->due = false;
        op->enabled = true;
    } else {
        op->enabled = false;
        op->due = false;
    }
    return RESULT(RES_OK);
}

// Only counts failed runs (register 16 on the control node); one failed run is not a fault.
// Error bits, LEDs and stopping the servo are done by the control node's health check (health.c).
Result HandleErr(PeriodicOperation *op, Result r)
{
    (void)r;
    op->errorCount++;
    return RESULT(RES_OK);
}
