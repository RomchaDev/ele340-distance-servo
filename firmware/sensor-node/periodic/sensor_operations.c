#include "sensor_operations.h"
#include "messages.h"
#include "distance_sensor.h"
#include "accelerometer.h"

#define ACCEL_FAILS_NOT_RESPONDING 10u      // reads in a row; 50 ms at a 5 ms period

static SensorStatus status;                 // sent by the status operation
static uint8_t accelFailsInRow;

static Result make(PeriodicOperation *op, int id, uint32_t periodMs, Processor processor)
{
    *op = (PeriodicOperation){ .id = id, .enabled = true, .period = periodMs, .processor = processor };
    return RESULT(RES_OK);
}

Result MakeDistanceOperation(PeriodicOperation *op, int id, uint32_t periodMs)
{
    return make(op, id, periodMs, ProcessDistanceOperation);
}

Result MakeAccelerationOperation(PeriodicOperation *op, int id, uint32_t periodMs)
{
    return make(op, id, periodMs, ProcessAccelerationOperation);
}

Result MakeSensorStatusOperation(PeriodicOperation *op, int id, uint32_t periodMs)
{
    return make(op, id, periodMs, ProcessSensorStatusOperation);
}

Result Sensor_SetStatusFlag(uint8_t flag, bool on)
{
    if (on) status.flags |= flag;
    else status.flags &= (uint8_t)~flag;
    return RESULT(RES_OK);
}

Result ProcessDistanceOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessDistanceOperation) return RESULT(RES_ERR_KIND);
    DistanceOperationData *d = &op->data.node.distance;

    Result r = DistanceSensor_ReadVoltage(&d->tenthMv);
    if (r.code != RES_OK) return r;
    return Report_Voltage(d->tenthMv);      // every reading: the control node judges the range
}

// A single failed read is only counted; the flag is set once the accelerometer stops responding.
Result ProcessAccelerationOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessAccelerationOperation) return RESULT(RES_ERR_KIND);
    Acceleration a;
    Result r = Accelerometer_Read(&a);
    bool ok = r.code == RES_OK;
    if (ok) {
        accelFailsInRow = 0;
    } else {
        status.accelErrors++;
        if (accelFailsInRow < ACCEL_FAILS_NOT_RESPONDING) accelFailsInRow++;
    }
    bool notResponding = accelFailsInRow >= ACCEL_FAILS_NOT_RESPONDING;
    Sensor_SetStatusFlag(SENSOR_STATUS_ACCEL_NOT_RESPONDING, notResponding);
    if (!ok) return r;
    return Report_Acceleration(&a);
}

Result ProcessSensorStatusOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessSensorStatusOperation) return RESULT(RES_ERR_KIND);
    return Report_SensorStatus(&status);
}
