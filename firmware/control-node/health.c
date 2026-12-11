#include "health.h"
#include "app_handlers.h"
#include "modbus_registers.h"
#include "operations_config.h"
#include "stream.h"
#include "errors.h"
#include "estop.h"
#include "curve.h"

#ifndef TEST_BUILD                          // reads operations of the real operation list

#define PC_LINK_TIMEOUT_MS   1000u          // the PC must send a request at least this often
#define WARN_HOLD_MS         1000u          // a counted event keeps its warning active this long
#define STARTUP_MS           300u           // the sensor node's first status frame is not late before this
#define BLINK_HALF_PERIOD_MS 200u           // a multiple of HEALTH_PERIOD_MS, so the blink is even

// Discovery user LEDs (UM1570, section 6.4), clockwise from the top: LD3, LD5, LD7, LD9, LD10, LD8, LD6, LD4
#define LED_PORT    GPIOE
#define LED_RUN     GPIO_PIN_9              // LD3, red:    on running, blinking e-stop, off stopped
#define LED_SENSOR  GPIO_PIN_15             // LD6, green:  on OK, blinking holding or sensor node fault, off link lost
#define LED_PC      GPIO_PIN_8              // LD4, blue:   on PC connected
#define LED_FAULT   GPIO_PIN_13             // LD10, red:   on drive not following, blinking no zero or no curve
#define LED_WARNING GPIO_PIN_14             // LD8, orange: on missed deadline, blinking link errors
#define LED_UNUSED  (GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12)   // LD5, LD7, LD9: off

static uint32_t pcRequests;                 // the slave's request count at the last change
static uint32_t pcRequestTick;              // when it last changed
static bool isPcStartup = true;             // no PC request yet
static bool pcConnected;

typedef struct { uint32_t count, tick; bool seen; } Watch;    // a counter that raises a warning when it grows
static Watch sensorLinkWatch, pcLinkWatch, deadlineWatch;

static void set(int reg, uint32_t value)    // counters keep their low 16 bits and wrap
{
    Modbus_Set(&registers[reg], (uint16_t)value);
}

static void set_led(uint16_t pin, bool on)
{
    HAL_GPIO_WritePin(LED_PORT, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

// True while the counter grew within WARN_HOLD_MS; the first value seen is the baseline.
static bool grew(Watch *w, uint32_t count, bool count_now, uint32_t now)
{
    if (w->seen && count != w->count && count_now) w->tick = now + WARN_HOLD_MS;
    else if (!w->seen) w->tick = now;
    w->count = count;
    w->seen = true;
    return (int32_t)(w->tick - now) > 0;
}

// From the PC link's request count at call time, so a calibrate right after the first request
// does not see a result up to HEALTH_PERIOD_MS old ("not connected") and stop at once.
static void update_pc_connected(uint32_t now)
{
    const ModbusStats *pc = &operations[OP_ID_PC_LINK].data.modbusCore.slave.stats;
    if (pc->requests != pcRequests) {
        pcRequests = pc->requests;
        pcRequestTick = now;
        isPcStartup = false;
    }
    pcConnected = !isPcStartup && now - pcRequestTick < PC_LINK_TIMEOUT_MS;
}

Result Health_Init(void)
{
    GPIO_InitTypeDef g = { .Pin = LED_FAULT | LED_WARNING | LED_UNUSED, .Mode = GPIO_MODE_OUTPUT_PP,
                           .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_LOW };
    HAL_GPIO_Init(LED_PORT, &g);            // PE8, PE9, PE10, PE15 are set up by CubeMX
    HAL_GPIO_WritePin(LED_PORT, LED_FAULT | LED_WARNING | LED_UNUSED, GPIO_PIN_RESET);
    return RESULT(RES_OK);
}

static void show(uint16_t err, uint32_t now)
{
    bool blink = (now / BLINK_HALF_PERIOD_MS) % 2u == 0;
    bool running, calibrating, openLoop;
    App_IsRunning(&running);
    App_IsCalibrating(&calibrating);
    App_IsOpenLoop(&openLoop);
    set_led(LED_RUN, (err & ERR_ESTOP) ? blink : (running || calibrating || openLoop));
    set_led(LED_SENSOR, !(err & ERR_SENSOR_LINK) && (!(err & (ERR_HOLDING | ERR_SENSOR_NODE)) || blink));
    set_led(LED_PC, pcConnected);
    set_led(LED_FAULT, (err & ERR_DRIVE) || ((err & ERR_SETUP) && blink));
    set_led(LED_WARNING, (err & ERR_MISSED_DEADLINE) || ((err & ERR_LINKS) && blink));
}

// The counters are owned by the modules that count them; this only reads them.
Result HandleHealthCheck(void)
{
    uint32_t now = HAL_GetTick();
    const ModbusStats *pc = &operations[OP_ID_PC_LINK].data.modbusCore.slave.stats;
    StreamStats link;
    SensorStatus sensor;
    bool linkLost, calibrated, running, calibrating, openLoop;
    uint16_t timeouts, rangeEvents, stroke;
    Stream_Stats(UART_RS422, &link);
    App_SensorStatus(&sensor);
    App_IsSensorLinkLost(&linkLost);
    App_DistanceTimeouts(&timeouts);
    App_RangeEvents(&rangeEvents);
    App_StrokeMm(&stroke);
    Curve_IsValid(&calibrated);
    App_IsRunning(&running);
    App_IsCalibrating(&calibrating);
    App_IsOpenLoop(&openLoop);
    linkLost = linkLost && now >= STARTUP_MS;

    set(REG_LOST_FRAMES, link.lost);
    set(REG_RX_ERRORS, link.errors);
    set(REG_PC_ERRORS, pc->errors);
    set(REG_ACCEL_ERRORS, sensor.accelErrors);
    set(REG_RANGE_EVENTS, rangeEvents);
    set(REG_DISTANCE_TIMEOUTS, timeouts);

    uint32_t failed = 0, missed = 0;
    for (int i = 0; i < operationCount; i++) {
        failed += operations[i].errorCount;
        missed += operations[i].missedCount;
        set(REG_MISSED_DEADLINES + i, operations[i].missedCount);
    }
    set(REG_FAILED_RUNS, failed);
    update_pc_connected(now);

    Result r = Errors_Set(ERR_NO_CURVE, !calibrated);
    r = Result_First(r, Errors_Set(ERR_NO_ZERO, stroke == 0));
    r = Result_First(r, Errors_Set(ERR_ESTOP, estopActive));
    r = Result_First(r, Errors_Set(ERR_SENSOR_LINK, linkLost));
    if (linkLost) {                         // the sensor node's flags and the range would be stale
        r = Result_First(r, Errors_Set(ERR_TOO_CLOSE | ERR_TOO_FAR | ERR_SENSOR_NODE | ERR_RETURN_LINK, false));
    } else {
        r = Result_First(r, Errors_Set(ERR_SENSOR_NODE,
                                       sensor.flags & (SENSOR_STATUS_ACCEL_NOT_RESPONDING | SENSOR_STATUS_INIT_ERROR)));
        r = Result_First(r, Errors_Set(ERR_RETURN_LINK,
                                       (sensor.flags & SENSOR_STATUS_CONTROL_LINK_LOST) && now >= STARTUP_MS));
    }
    r = Result_First(r, Errors_Set(ERR_SENSOR_LINK_ERRORS, grew(&sensorLinkWatch, link.errors + link.lost, !linkLost, now)));
    r = Result_First(r, Errors_Set(ERR_PC_LINK_ERRORS, grew(&pcLinkWatch, pc->errors, true, now)));
    // only while driving: storing the list or the curve stops the CPU on purpose
    r = Result_First(r, Errors_Set(ERR_MISSED_DEADLINE, grew(&deadlineWatch, missed, running, now)));

    uint16_t err;
    Errors_Active(&err);
    uint16_t stops = running ? ERR_BLOCKING : (uint16_t)(ERR_BLOCKING & ~ERR_NO_CURVE);   // calibrating needs no curve
    if ((running || calibrating || openLoop) && (err & stops)) r = Result_First(r, App_Stop());
    show(err, now);
    return r;
}

Result Health_IsPcConnected(bool *out)
{
    update_pc_connected(HAL_GetTick());
    *out = pcConnected;
    return RESULT(RES_OK);
}

#endif
