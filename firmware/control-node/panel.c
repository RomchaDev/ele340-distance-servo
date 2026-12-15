#include "stm32f3xx_hal.h"
#include "panel.h"
#include "app_handlers.h"
#include "controller.h"
#include "stream_messages.h"

#define CLICK_MIN_MS    30u                 // shorter: contact bounce
#define CLICK_MAX_MS    1000u               // longer: not a click, ignored
#define RELEASE_QUIET_MS 150u               // a press ends once released this long; release bounce stays in the press
#define REQUEST_SAME_MS 1000u               // the sensor node repeats a request; the same number within this is a repeat

_Static_assert(CTRL_SLOTS <= PANEL_CONTROLLERS, "the sensor node shows up to PANEL_CONTROLLERS controllers");

static bool wasPressed;
static bool releasing;                      // released, but not yet for RELEASE_QUIET_MS
static uint32_t pressTick;
static uint32_t releaseTick;
static bool haveRequest;
static uint8_t lastNumber;
static uint32_t lastRequestTick;

Result HandleUserButton(bool pressed)
{
    uint32_t now = HAL_GetTick();
    Result r = RESULT(RES_OK);
    if (pressed) {
        if (!wasPressed && !releasing) pressTick = now;     // a new press, not release bounce
        releasing = false;
    } else if (wasPressed) {
        releasing = true;
        releaseTick = now;
    } else if (releasing && now - releaseTick >= RELEASE_QUIET_MS) {
        releasing = false;
        uint32_t ms = releaseTick - pressTick;
        if (ms >= CLICK_MIN_MS && ms < CLICK_MAX_MS) r = App_StartStop();
#if defined(FAULT_INJECTION)
        else if (ms >= CLICK_MAX_MS) { uint32_t t0 = HAL_GetTick(); while (HAL_GetTick() - t0 < 20u) {} }  // test build: a 20 ms stall
#endif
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
