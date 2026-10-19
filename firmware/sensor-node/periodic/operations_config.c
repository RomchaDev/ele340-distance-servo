// Operations of the sensor node: the only place that lists what runs periodically.

#include "operations_config.h"

#ifndef COMM_TEST                           // real operations; the test ones are in operations_config_test.c
#include "sensor_operations.h"
#include "distance_sensor.h"
#include "accelerometer.h"

PeriodicOperation operations[OPERATION_COUNT];
const int operationCount = OPERATION_COUNT;

void Operations_Init(void)
{
    UART_Init(UART_RS422);                  // baud rate etc. in CubeMX
    bool distanceOk = DistanceSensor_Init();
    bool accelOk = Accelerometer_Init();
    Sensor_SetStatusFlag(SENSOR_STATUS_INIT_ERROR, !(distanceOk && accelOk));

    // Line load at 115200 baud (~11,500 B/s): acceleration 2,400 + distance 400 + status 140 B/s
    // (6 framing bytes per frame) = ~26 %.
    //                                                    id                 period [ms]
    operations[OP_ID_DISTANCE]      = MakeDistanceOperation    (OP_ID_DISTANCE,      20);   // GP2Y0A02YK0F updates every 38.3 +- 9.6 ms
    operations[OP_ID_ACCELERATION]  = MakeAccelerationOperation(OP_ID_ACCELERATION,   5);
    operations[OP_ID_SENSOR_STATUS] = MakeSensorStatusOperation(OP_ID_SENSOR_STATUS, 50);
}

#endif
