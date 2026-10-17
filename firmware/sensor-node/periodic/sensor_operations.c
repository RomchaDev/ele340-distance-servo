#include "sensor_operations.h"
#include "messages.h"
#include "distance_sensor.h"
#include "accelerometer.h"

static uint8_t statusCode;                  // SENSOR_STATUS_... bits, 0 = OK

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
    if (on) statusCode |= flag;
    else statusCode &= (uint8_t)~flag;
}

Result ProcessDistanceOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessDistanceOperation) return RESULT(RES_ERR_KIND);
    DistanceOperationData *d = &op->data.node.distance;

    Sensor_SetStatusFlag(SENSOR_STATUS_DISTANCE_RANGE, !DistanceSensor_ReadMm(&d->distanceMm));
    return Report_Distance(d->distanceMm) ? RESULT(RES_OK) : RESULT(RES_ERR_SEND);
}

Result ProcessAccelerationOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessAccelerationOperation) return RESULT(RES_ERR_KIND);
    Acceleration a;
    bool ok = Accelerometer_Read(&a);
    Sensor_SetStatusFlag(SENSOR_STATUS_ACCEL_ERROR, !ok);
    if (!ok) return RESULT(RES_ERR_HW);
    return Report_Acceleration(&a) ? RESULT(RES_OK) : RESULT(RES_ERR_SEND);
}

Result ProcessSensorStatusOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessSensorStatusOperation) return RESULT(RES_ERR_KIND);
    return Report_SensorStatus(statusCode) ? RESULT(RES_OK) : RESULT(RES_ERR_SEND);
}
