#include "stm32f3xx_hal.h"
#include "panel.h"
#include "stream_messages.h"
#include "sensor_operations.h"

#define CLICK_MIN_MS        30u             // shorter: contact bounce
#define CLICK_MAX_MS        1000u           // a click is shorter; 1-3 s does nothing
#define HOLD_ZERO_MS        3000u
#define REQUEST_SENDS       3u              // each request is sent this often, one per PANEL_PERIOD_MS
#define CONTROL_LINK_TIMEOUT_MS 150u        // three panel state frames

// Discovery user LEDs (UM1570, section 6.4)
#define LED_PORT GPIOE
#define LED_LINK GPIO_PIN_15                // LD6, green: the control node's panel state arrives
static const uint16_t CTRL_LED[PANEL_CONTROLLERS + 1u] = {   // by controller id
    [1] = GPIO_PIN_11,                      // LD7, green
    [2] = GPIO_PIN_10,                      // LD5, orange
    [3] = GPIO_PIN_9,                       // LD3, red
    [4] = GPIO_PIN_12,                      // LD9, blue
    [5] = GPIO_PIN_14,                      // LD8, orange
};

static PanelState state;
static uint32_t stateTick;
static bool haveState;
static bool wasPressed;
static uint32_t pressTick;
static PanelRequest request;                // number 0 = none yet
static uint8_t sendsLeft;

Result Panel_Init(void)
{
    GPIO_InitTypeDef g = { .Pin = GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_14, .Mode = GPIO_MODE_OUTPUT_PP,
                           .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_LOW };
    HAL_GPIO_Init(LED_PORT, &g);            // PE8, PE9, PE10, PE15 are set up by CubeMX
    return RESULT(RES_OK);
}

Result HandlePanelState(const StreamFrame *frame)
{
    Result r = Decode_PanelState(frame, &state);
    if (r.code != RES_OK) return r;
    stateTick = HAL_GetTick();
    haveState = true;
    return RESULT(RES_OK);
}

static void ask(uint8_t action)
{
    request.action = action;
    request.number++;                       // the control node acts once per number
    sendsLeft = REQUEST_SENDS;
}

static void show(bool linked, uint32_t held)
{
    for (uint8_t id = 1; id <= PANEL_CONTROLLERS; id++) {
        bool on = linked && (held >= HOLD_ZERO_MS || id == state.controller);
        HAL_GPIO_WritePin(LED_PORT, CTRL_LED[id], on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    HAL_GPIO_WritePin(LED_PORT, LED_LINK, linked ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

Result HandleUserButton(bool pressed)
{
    uint32_t now = HAL_GetTick();
    if (pressed && !wasPressed) pressTick = now;
    uint32_t held = pressed ? now - pressTick : 0u;
    if (!pressed && wasPressed) {
        uint32_t ms = now - pressTick;
        if (ms >= HOLD_ZERO_MS) ask(PANEL_TAKE_ZERO);
        else if (ms >= CLICK_MIN_MS && ms < CLICK_MAX_MS) ask(PANEL_NEXT_CONTROLLER);
    }
    wasPressed = pressed;

    bool linked = haveState && now - stateTick <= CONTROL_LINK_TIMEOUT_MS;
    Result r = Sensor_SetStatusFlag(SENSOR_STATUS_CONTROL_LINK_LOST, !linked && now > CONTROL_LINK_TIMEOUT_MS);
    show(linked, held);
    if (sendsLeft == 0) return r;
    sendsLeft--;
    uint8_t p[STREAM_MAX_PAYLOAD], len;
    Encode_PanelRequest(&request, p, &len);
    return Result_First(r, Stream_Send(UART_RS422, MSG_PANEL_REQUEST, p, len));
}
