// Operations of the control node: the only place that lists what runs periodically.

#include "operations_config.h"

#ifndef TEST_BUILD                          // real operations; the tests are in operations_config_*_test.c
#include "operation_constructors.h"
#include "controller.h"
#include "panel.h"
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
#include "errors.h"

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
    r = Result_First(r, Curve_Init());      // no stored curve: the servo refuses to run until calibrated
    Curve curve;
    Curve_Get(&curve);
    r = Result_First(r, Report_Curve(&curve));
    r = Result_First(r, Controller_Init());
    r = Result_First(r, Health_Init());

    //                                                           id                period [ms]  ...
    // RS-422: the core operation receives, one operation per message type takes its frames
    r = Result_First(r, MakeStreamCoreOperation(OP(OP_ID_SENSOR_LINK),     1, UART_RS422));
    r = Result_First(r, MakeUartStreamOperation(OP(OP_ID_VOLTAGE),         1, UART_RS422, MSG_VOLTAGE,       HandleVoltage));
    r = Result_First(r, MakeUartStreamOperation(OP(OP_ID_ACCELERATION),    1, UART_RS422, MSG_ACCELERATION,  HandleAcceleration));
    r = Result_First(r, MakeUartStreamOperation(OP(OP_ID_SENSOR_STATUS),  50, UART_RS422, MSG_SENSOR_STATUS, HandleSensorStatus));
    r = Result_First(r, MakeUartStreamOperation(OP(OP_ID_PANEL_REQUEST), PANEL_PERIOD_MS, UART_RS422, MSG_PANEL_REQUEST, HandlePanelRequest));

    r = Result_First(r, MakeModbusCoreOperation(OP(OP_ID_PC_LINK),         1, UART_PC, registers, REG_COUNT));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_SETPOINT_REG),    5, &registers[REG_SETPOINT],   HandleSetpoint));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_COMMAND_REG),    10, &registers[REG_COMMAND],    HandleCommand));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_CONTROLLER_REG),  1, &registers[REG_CONTROLLER], HandleController));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_STROKE_REG),      1, &registers[REG_STROKE],     HandleStroke));    // in the pass of the write: a calibrate right after it sees the stroke
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_CAL_TARGET_REG),  5, &registers[REG_CAL_TARGET], HandleCalibrationTarget));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_TEST_SPEED_REG),  1, &registers[REG_TEST_SPEED], HandleTestSpeed));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_REC_CONTROL_REG), 1, &registers[REG_REC_CONTROL], HandleRecControl));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_REC_INDEX_REG),   1, &registers[REG_REC_INDEX], HandleRecIndex));    // in the pass of the write: the next read sees the window
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_CURVE_REG),      10, &registers[REG_CURVE_COUNT], HandleCurve));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_ERRORS_CLEAR_REG), 1, &registers[REG_ERRORS_LATCHED], HandleErrorsClear));

    r = Result_First(r, MakeTaskOperation      (OP(OP_ID_CONTROL_LOOP),   CTRL_PERIOD_MS, HandleControlLoop));
    r = Result_First(r, MakeTaskOperation      (OP(OP_ID_CALIBRATION),    CALIBRATION_PERIOD_MS, HandleCalibration));
    r = Result_First(r, MakeTaskOperation      (OP(OP_ID_OPEN_LOOP),      OPEN_LOOP_PERIOD_MS, HandleOpenLoop));
    r = Result_First(r, MakeTaskOperation      (OP(OP_ID_LINMOT),         1, LinMot_Update));    // the limits brake between the commands too
    r = Result_First(r, MakeTaskOperation      (OP(OP_ID_CONTROLLER_STORE), CTRL_STORE_PERIOD_MS, HandleControllerStore));

    //                                                                    port   pin        trigger inverted
    r = Result_First(r, MakeGpioOperation(OP(OP_ID_USER_BUTTON), PANEL_PERIOD_MS, GPIOA, GPIO_PIN_0, false, false, HandleUserButton));  // pressed = HIGH
    r = Result_First(r, MakeGpioOperation(OP(OP_ID_ESTOP_STATE),               10, GPIOF, GPIO_PIN_4, false, true,  HandleEstopState));  // SW1, pressed = LOW
    r = Result_First(r, MakeTaskOperation(OP(OP_ID_PANEL_STATE), PANEL_STATE_PERIOD_MS, HandlePanelState));     // to the sensor node

    return Result_First(r, MakeTaskOperation(OP(OP_ID_HEALTH_CHECK), HEALTH_PERIOD_MS, HandleHealthCheck));
}

#endif
