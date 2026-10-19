#include "sensor_operations.h"
#include "messages.h"
#include "distance_sensor.h"
#include "accelerometer.h"

#define ACCEL_FAILS_NOT_RESPONDING 10u      // reads in a row; 50 ms at a 5 ms period

static SensorStatus status;                 // sent by the status operation
static uint8_t accelFailsInRow;

PeriodicOperation MakeDistanceOperation(int id, uint32_t periodMs)
{
    return (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessDistanceOperation,
    };
}

PeriodicOperation MakeAccelerationOperation(int id, uint32_t periodMs)
{
    return (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessAccelerationOperation,
    };
}

PeriodicOperation MakeSensorStatusOperation(int id, uint32_t periodMs)
{
    return (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessSensorStatusOperation,
    };
}

void Sensor_SetStatusFlag(uint8_t flag, bool on)
{
    if (on) status.flags |= flag;
    else status.flags &= (uint8_t)~flag;
}

Result ProcessDistanceOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessDistanceOperation) return RESULT(RES_ERR_KIND);
    DistanceOperationData *d = &op->data.node.distance;

    bool inRange = DistanceSensor_ReadMm(&d->distanceMm);
    if (!inRange && !(status.flags & SENSOR_STATUS_DISTANCE_RANGE))
        status.rangeEvents++;               // counted once per event, not per read
    Sensor_SetStatusFlag(SENSOR_STATUS_DISTANCE_RANGE, !inRange);
    return Report_Distance(d->distanceMm);
}

// A single failed read is only counted; the flag is set once the accelerometer stops responding.
Result ProcessAccelerationOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessAccelerationOperation) return RESULT(RES_ERR_KIND);
    Acceleration a;
    bool ok = Accelerometer_Read(&a);
    if (ok) {
        accelFailsInRow = 0;
    } else {
        status.accelErrors++;
        if (accelFailsInRow < ACCEL_FAILS_NOT_RESPONDING) accelFailsInRow++;
    }
    Sensor_SetStatusFlag(SENSOR_STATUS_ACCEL_NOT_RESPONDING, accelFailsInRow >= ACCEL_FAILS_NOT_RESPONDING);
    if (!ok) return RESULT(RES_ERR_HW);
    return Report_Acceleration(&a);
}

Result ProcessSensorStatusOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessSensorStatusOperation) return RESULT(RES_ERR_KIND);
    return Report_SensorStatus(&status);
}
