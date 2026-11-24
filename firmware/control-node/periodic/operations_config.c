// Operations of the control node: the only place that lists what runs periodically.

#include "operations_config.h"

#ifndef TEST_BUILD                          // real operations; the tests are in operations_config_*_test.c
#include "operation_constructors.h"
#include "pid_controller.h"
#include "modbus_registers.h"
#include "app_handlers.h"
#include "stream_messages.h"
#include "linmot.h"
#include "health.h"
#include "calibration.h"
#include "open_loop.h"
#include "recorder.h"
#include "curve.h"
#include "messages.h"

PeriodicOperation operations[OPERATION_COUNT];
const int operationCount = OPERATION_COUNT;

#define OP(id) &operations[id], id          // the first two arguments of every constructor

// Returns the first error; the operations are created in any case.
Result Operations_Init(void)
{
    Result r = UART_Init(UART_RS422);       // baud rates etc. in CubeMX
    r = Result_First(r, UART_Init(UART_PC));
    r = Result_First(r, LinMot_Init());
    r = Result_First(r, Registers_Init());
    r = Result_First(r, Curve_Init());     // no stored curve: the servo refuses to run until calibrated
    Curve curve;
    Curve_Get(&curve);
    r = Result_First(r, Report_Curve(&curve));

    //                                                           id                period [ms]  ...
    // RS-422: the core operation receives, then one operation per message type takes its frames
    r = Result_First(r, MakeStreamCoreOperation(OP(OP_ID_SENSOR_LINK),     1, UART_RS422));
    r = Result_First(r, MakeUartStreamOperation(OP(OP_ID_VOLTAGE),         1, UART_RS422, MSG_VOLTAGE,       HandleVoltage));
    r = Result_First(r, MakeUartStreamOperation(OP(OP_ID_ACCELERATION),    1, UART_RS422, MSG_ACCELERATION,  HandleAcceleration));
    r = Result_First(r, MakeUartStreamOperation(OP(OP_ID_SENSOR_STATUS),  50, UART_RS422, MSG_SENSOR_STATUS, HandleSensorStatus));

    r = Result_First(r, MakeModbusCoreOperation(OP(OP_ID_PC_LINK),         1, UART_PC, registers, REG_COUNT));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_SETPOINT_REG),    5, &registers[REG_SETPOINT],   HandleSetpoint));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_COMMAND_REG),    10, &registers[REG_COMMAND],    HandleCommand));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_CONTROLLER_REG), 10, &registers[REG_CONTROLLER], HandleController));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_STROKE_REG),      1, &registers[REG_STROKE],     HandleStroke));    // in the pass of the write: a calibrate right after it sees the stroke
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_CAL_TARGET_REG),  5, &registers[REG_CAL_TARGET], HandleCalibrationTarget));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_TEST_SPEED_REG),  1, &registers[REG_TEST_SPEED], HandleTestSpeed));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_REC_CONTROL_REG), 1, &registers[REG_REC_CONTROL], HandleRecControl));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_REC_INDEX_REG),   1, &registers[REG_REC_INDEX], HandleRecIndex));    // in the pass of the write: the next read sees the window
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_CURVE_REG),      10, &registers[REG_CURVE_COUNT], HandleCurve));

    r = Result_First(r, MakeTaskOperation      (OP(OP_ID_PID_CONTROLLER), PID_PERIOD_MS, HandlePidController));
    r = Result_First(r, MakeTaskOperation      (OP(OP_ID_CALIBRATION),    CALIBRATION_PERIOD_MS, HandleCalibration));
    r = Result_First(r, MakeTaskOperation      (OP(OP_ID_OPEN_LOOP),      OPEN_LOOP_PERIOD_MS, HandleOpenLoop));
    r = Result_First(r, MakeTaskOperation      (OP(OP_ID_LINMOT),         1, LinMot_Update));    // the limits brake between the commands too

    //                                                                    port   pin        trigger inverted
    r = Result_First(r, MakeGpioOperation(OP(OP_ID_START_STOP_BUTTON), 10, GPIOA, GPIO_PIN_0, true,  false, HandleStartStopButton));  // Discovery USER button, pressed = HIGH
    r = Result_First(r, MakeGpioOperation(OP(OP_ID_ESTOP_STATE),       10, GPIOF, GPIO_PIN_4, false, true,  HandleEstopState));       // SW1, pressed = LOW; the stop itself: estop.c

    return Result_First(r, MakeTaskOperation(OP(OP_ID_HEALTH_CHECK), HEALTH_PERIOD_MS, HandleHealthCheck));
}

#endif
