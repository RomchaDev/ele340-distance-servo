#include "stm32f3xx_hal.h"
#include "panel.h"
#include "app_handlers.h"
#include "controller.h"
#include "stream_messages.h"

#define CLICK_MIN_MS    30u                 // shorter: contact bounce
#define CLICK_MAX_MS    1000u               // longer: not a click, ignored
#define REQUEST_SAME_MS 1000u               // the sensor node repeats a request; the same number within this is a repeat

_Static_assert(CTRL_SLOTS <= PANEL_CONTROLLERS, "the sensor node shows up to PANEL_CONTROLLERS controllers");

static bool wasPressed;
static uint32_t pressTick;
static bool haveRequest;
static uint8_t lastNumber;
static uint32_t lastRequestTick;

Result HandleUserButton(bool pressed)
{
    uint32_t now = HAL_GetTick();
    Result r = RESULT(RES_OK);
    if (pressed && !wasPressed) pressTick = now;
    if (!pressed && wasPressed) {
        uint32_t ms = now - pressTick;
        if (ms >= CLICK_MIN_MS && ms < CLICK_MAX_MS) r = App_StartStop();
    }
    wasPressed = pressed;
    return r;
}

Result HandlePanelState(void)
{
    PanelState s = { 0 };
    Controller_Get(&s.controller);
    for (uint8_t id = 1; id <= CTRL_SLOTS; id++) {
        bool listed;
        Controller_IsListed(id, &listed);
        if (listed) s.listMask |= (uint8_t)(1u << (id - 1u));
    }
    uint8_t p[STREAM_MAX_PAYLOAD], len;
    Encode_PanelState(&s, p, &len);
    return Stream_Send(UART_RS422, MSG_PANEL_STATE, p, len);
}

Result HandlePanelRequest(const StreamFrame *frame)
{
    PanelRequest q;
    Result r = Decode_PanelRequest(frame, &q);
    if (r.code != RES_OK) return r;
    uint32_t now = HAL_GetTick();
    bool repeat = haveRequest && q.number == lastNumber && now - lastRequestTick < REQUEST_SAME_MS;
    haveRequest = true;
    lastNumber = q.number;
    lastRequestTick = now;
    if (repeat) return RESULT(RES_NO_DATA);
    if (q.action == PANEL_NEXT_CONTROLLER) return Controller_Next();
    if (q.action == PANEL_TAKE_ZERO) return App_SetZeroHere();
    return RESULT(RES_ERR_KIND);
}
