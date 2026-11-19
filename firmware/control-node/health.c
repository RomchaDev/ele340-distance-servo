#include "health.h"
#include "app_handlers.h"
#include "modbus_registers.h"
#include "operations_config.h"
#include "stream.h"

#ifndef TEST_BUILD                          // reads operations of the real operation list

#define PC_LINK_TIMEOUT_MS   1000u          // the PC must send a request at least this often
#define BLINK_HALF_PERIOD_MS 200u           // a multiple of HEALTH_PERIOD_MS, so the blink is even

#define LED_PORT       GPIOE                // Discovery user LEDs (UM1570, section 6.4)
#define SENSOR_LED_PIN GPIO_PIN_15          // LD6, green
#define PC_LED_PIN     GPIO_PIN_8           // LD4, blue

static uint32_t pcRequests;                 // the slave's request count at the last change
static uint32_t pcRequestTick;              // when it last changed
static bool isPcStartup = true;             // no PC request yet
static bool pcConnected;

static void set(int reg, uint32_t value)    // counters keep their low 16 bits and wrap
{
    Modbus_Set(&registers[reg], (uint16_t)value);
}

static void set_led(uint16_t pin, bool on)
{
    HAL_GPIO_WritePin(LED_PORT, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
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

// The counters are owned by the modules that count them; this only reads them.
Result HandleHealthCheck(void)
{
    uint32_t now = HAL_GetTick();
    const ModbusStats *pc = &operations[OP_ID_PC_LINK].data.modbusCore.slave.stats;
    StreamStats link;
    SensorStatus sensor;
    bool linkLost, outOfRange;
    uint16_t timeouts, rangeEvents;
    Stream_Stats(UART_RS422, &link);
    App_SensorStatus(&sensor);
    App_IsSensorLinkLost(&linkLost);
    App_DistanceTimeouts(&timeouts);
    App_IsOutOfRange(&outOfRange);
    App_RangeEvents(&rangeEvents);
    // without the link, the sensor node's flags and the range would be stale
    uint16_t sensorState = linkLost ? REG_SENSOR_LINK_LOST
                                    : (uint16_t)(sensor.flags | (outOfRange ? REG_SENSOR_OUT_OF_RANGE : 0u));

    set(REG_SENSOR_STATE, sensorState);
    set(REG_LOST_FRAMES, link.lost);
    set(REG_RX_ERRORS, link.errors);
    set(REG_PC_ERRORS, pc->errors);
    set(REG_ACCEL_ERRORS, sensor.accelErrors);
    set(REG_RANGE_EVENTS, rangeEvents);
    set(REG_DISTANCE_TIMEOUTS, timeouts);

    uint32_t failed = 0;
    for (int i = 0; i < operationCount; i++) {
        failed += operations[i].errorCount;
        set(REG_MISSED_DEADLINES + i, operations[i].missedCount);
    }
    set(REG_FAILED_RUNS, failed);

    update_pc_connected(now);

    // Sensor LED: on = OK, blinking = sensor status bit set, off = link lost.
    bool blinkOn = (now / BLINK_HALF_PERIOD_MS) % 2u == 0;
    set_led(SENSOR_LED_PIN, !linkLost && (sensorState == 0 || blinkOn));
    set_led(PC_LED_PIN, pcConnected);
    return RESULT(RES_OK);
}

Result Health_IsPcConnected(bool *out)
{
    update_pc_connected(HAL_GetTick());
    *out = pcConnected;
    return RESULT(RES_OK);
}

#endif
