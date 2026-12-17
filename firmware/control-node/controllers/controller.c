#include <math.h>
#include <stddef.h>
#include <string.h>
#include "controller.h"
#include "control_params.h"
#include "pid.h"
#include "predictor.h"
#include "smith.h"
#include "setpoint_profile.h"
#include "app_handlers.h"
#include "linmot.h"
#include "messages.h"
#include "flash_page.h"
#include "crc16.h"
#include "errors.h"
#include "calibration.h"

#define PRED_DEAD_MM 3.0f                   // smallest error deadband [mm]: near the sensor its steps are finer
#define MAGIC        0xC7110001u            // record layout version 1

// Out of reach: the LinMot at a soft limit while the error stays larger than this, for REACH_MS: hold.
#define REACH_ERROR_MM 20.0f
#define REACH_EDGE_MM  0.5f
#define REACH_MS       500u
// Drive not following: from an error of at least DRIVE_ERROR_MM, after DRIVE_TRAVEL_MM of travel
// towards the setpoint and DRIVE_SETTLE_MS (the sensor shows the travel ~70 ms late), the error must
// have shrunk by DRIVE_MIN_SHARE of K x travel. Judged once per run, on a move that starts within
// DRIVE_START_MS of the start: a target that moves away as fast as the slider follows also leaves the
// error unchanged, so the check needs a still target, and a drive that ignores the pulses (reset
// without homing) does so from the first move.
#define DRIVE_ERROR_MM  40.0f
#define DRIVE_TRAVEL_MM 30.0f
#define DRIVE_SETTLE_MS 150u
#define DRIVE_MIN_SHARE 0.25f
#define DRIVE_WINDOW_MS 2000u
#define DRIVE_START_MS  1000u

// The presets, tuned on the rig (docs/control-tuning-procedure.md, section 8).    Kp    Ti    Td    Tf     sigmaA
static const ControllerSetup PRESETS[CTRL_SLOTS] = {
    { SETUP_USED | SETUP_KALMAN | SETUP_SMITH, 0, { 8.0f, 0.0f, 0.0f, 0.05f, 450.0f } },   // flagship
    { SETUP_USED,                              0, { 4.0f, 0.0f, 0.0f, 0.02f, 300.0f } },   // without Kalman
    { SETUP_USED | SETUP_KALMAN,               0, { 3.0f, 0.0f, 0.0f, 0.05f, 300.0f } },   // without Smith
};

typedef struct {
    uint32_t magic;
    ControllerSetup setups[CTRL_SLOTS];
    uint16_t crc;                           // CRC-16 of everything before it
    uint16_t pad;
} Record;

static Record saved;                        // the list in flash
static uint8_t choice = CTRL_DEFAULT;

static bool restart = true;                 // the next computation starts afresh
static uint16_t lastCount;                  // distance counter at the last computation
static uint8_t lastChoice;
static Pid pid;
static Slew slew;
static Predictor predictor;
static Smith smith;
static SetpointProfile profile;
static bool reachPending;
static uint32_t reachSince;
typedef enum { CHECK_IDLE, CHECK_ARMED, CHECK_WAIT } CheckStage;
static CheckStage checkStage;
static float checkPos, checkErr, checkTravel;
static uint32_t checkTick;
static uint32_t startTick;                  // last tick while stopped, so the start of the run
static bool driveJudged;                    // the check of this run is done

// CRC-16 of a record up to its crc field, to tell a good record from a broken one
static uint16_t record_crc(const Record *r)
{
    uint16_t crc;
    Crc16((const uint8_t *)r, (uint16_t)offsetof(Record, crc), &crc);
    return crc;
}

// True if the record in flash is ours (magic), intact (CRC), and has at least one controller in the list
static bool is_valid(const Record *r)
{
    if (r->magic != MAGIC || r->crc != record_crc(r)) return false;   // erased page or old layout
    bool any = false;
    for (uint8_t i = 0; i < CTRL_SLOTS; i++) {
        if (r->setups[i].flags & ~SETUP_FLAGS) return false;
        any = any || (r->setups[i].flags & SETUP_USED);
    }
    return any;
}

// True if the id is 1..5 and that slot holds a controller (not deleted)
static bool in_list(uint8_t id)
{
    ControllerSetup s;
    return id >= 1u && id <= CTRL_SLOTS && Read_Setup(id, &s).code == RES_OK && (s.flags & SETUP_USED);
}

// At start-up: loads the controller list from flash into the registers (the presets if flash has none),
// then selects the default controller
Result Controller_Init(void)
{
    const Record *stored = (const Record *)FLASH_PAGE_SETUPS;
    bool valid = is_valid(stored);
    if (valid) {
        saved = *stored;
    } else {
        memset(&saved, 0, sizeof saved);
        saved.magic = MAGIC;
        memcpy(saved.setups, PRESETS, sizeof PRESETS);
    }
    for (uint8_t i = 0; i < CTRL_SLOTS; i++) Report_Setup(i + 1u, &saved.setups[i]);
    if (!valid) {                           // the presets differ from `saved` now, so they are stored once
        memset(saved.setups, 0, sizeof saved.setups);
        Errors_Latch(ERR_LIST_DEFAULTS);
    }
    choice = CTRL_DEFAULT;
    if (!in_list(choice)) Controller_NextId(&choice);
    return Report_Controller(choice);
}

// Makes the given controller the one in use, if it is in the list
Result Controller_Select(uint8_t id)
{
    if (!in_list(id)) return RESULT(RES_ERR_KIND);
    choice = id;
    return Report_Controller(choice);
}

// The id of the next controller in the list after the selected one, wrapping from 5 to 1
Result Controller_NextId(uint8_t *id)
{
    for (uint8_t k = 1; k <= CTRL_SLOTS; k++) {
        uint8_t c = (uint8_t)((choice - 1u + k) % CTRL_SLOTS + 1u);
        if (in_list(c)) { *id = c; return RESULT(RES_OK); }
    }
    *id = choice;
    return RESULT(RES_NO_DATA);
}

// Selects the next controller in the list (the sensor node's USER button)
Result Controller_Next(void)
{
    uint8_t id;
    Controller_NextId(&id);
    return Controller_Select(id);
}

// The id of the controller in use
Result Controller_Get(uint8_t *id)
{
    *id = choice;
    return RESULT(RES_OK);
}

// Whether a controller id is in the list (for the panel state sent to the sensor node)
Result Controller_IsListed(uint8_t id, bool *out)
{
    *out = in_list(id);
    return RESULT(RES_OK);
}

// ERR_OUT_OF_REACH after REACH_MS at a soft limit with a large error; clears at once.
static bool out_of_reach(float pos, float e)
{
    uint16_t stroke;
    App_StrokeMm(&stroke);
    float hi = (float)stroke - CAL_END_MARGIN_MM;
    bool atLimit = (pos <= REACH_EDGE_MM && e < -REACH_ERROR_MM) || (pos >= hi - REACH_EDGE_MM && e > REACH_ERROR_MM);
    uint32_t now = HAL_GetTick();
    if (!atLimit) reachPending = false;
    else if (!reachPending) { reachPending = true; reachSince = now; }
    bool out = reachPending && now - reachSince >= REACH_MS;
    Errors_Set(ERR_OUT_OF_REACH, out);
    return out;
}

// False once the LinMot was sent DRIVE_TRAVEL_MM towards the setpoint and the error did not shrink.
// e = distance - setpoint; a positive LinMot travel brings the target closer.
static bool drive_following(float pos, float e, bool init)
{
    uint32_t now = HAL_GetTick();
    if (driveJudged) return true;
    if (init || (checkStage != CHECK_IDLE && now - checkTick > DRIVE_WINDOW_MS)) checkStage = CHECK_IDLE;
    switch (checkStage) {
    case CHECK_IDLE:
        if (now - startTick > DRIVE_START_MS) { // Just started => always follows
            driveJudged = true;
            return true;
        }
        if (fabsf(e) >= DRIVE_ERROR_MM) { // e >= DRIVE_ERROR_MM => armed
            checkStage = CHECK_ARMED;
            checkPos = pos; // Fix current position
            checkErr = e;
            checkTick = now;
        }
        return true;
    case CHECK_ARMED:
        checkTravel = (pos - checkPos) * (checkErr > 0.0f ? 1.0f : -1.0f); // travel = commanded pos - initial pos
        if (checkTravel >= DRIVE_TRAVEL_MM) { // checkTravel > minimal travel => start waiting
            checkStage = CHECK_WAIT;
            checkTick = now;
        }
        return true;
    default:
        if (now - checkTick < DRIVE_SETTLE_MS) return true; // Waiting too short => follows
        checkStage = CHECK_IDLE;
        driveJudged = true;
        return fabsf(checkErr) - fabsf(e) >= DRIVE_MIN_SHARE * PLANT_K * checkTravel; // Doesn't follow if e changed by less than 25% within DRIVE_SETTLE_MS
    }
}

// Every 100 ms while stopped: saves the controller list to flash if the PC changed it
Result HandleControllerStore(void)
{
    bool running, calibrating, openLoop;
    App_IsRunning(&running);
    App_IsCalibrating(&calibrating);
    App_IsOpenLoop(&openLoop);
    if (running || calibrating || openLoop) return RESULT(RES_NO_DATA);    // the page erase stops the CPU
    Record r = saved;
    for (uint8_t i = 0; i < CTRL_SLOTS; i++) Read_Setup(i + 1u, &r.setups[i]);
    if (memcmp(r.setups, saved.setups, sizeof r.setups) == 0) return RESULT(RES_NO_DATA);
    r.crc = record_crc(&r);
    saved = r;                              // also if the write fails: no retry every 100 ms
    return FlashPage_Write(FLASH_PAGE_SETUPS, &r, sizeof r);
}

// The control loop: on every new distance, runs the selected controller and sends the speed to the LinMot
Result HandleControlLoop(void)
{
    bool running, timeout;
    App_IsRunning(&running);
    App_IsDistanceTimeout(&timeout);        // a stale distance must not drive the motor (hold)
    if (!running) {
        startTick = HAL_GetTick();
        driveJudged = false;
        reachPending = false;
        Errors_Set(ERR_OUT_OF_REACH, false);
    }
    if (!running || timeout) {
        restart = true;
        return App_SetSpeedCommand(0.0f);
    }
    uint16_t count;
    App_DistanceCount(&count);
    // The loop runs every 1 ms but computes only on a new distance sample (every 10 ms, also when the value
    // repeats): the controllers are designed for Ts = 10 ms.
    if (count == lastCount && !restart) return RESULT(RES_NO_DATA);
    lastCount = count;

    int16_t yi, ri;
    App_DistanceMm(&yi);
    App_SetpointMm(&ri);
    float y = yi, r = ri, pos;
    LinMot_PositionMm(&pos);
    ControllerSetup s;
    Read_Setup(choice, &s);                 // the list changes only while stopped
    const PidGains *g = &s.gains;
    bool kalman = s.flags & SETUP_KALMAN;

    if (!drive_following(pos, y - r, restart)) {
        restart = true;
        return Result_First(Errors_Set(ERR_DRIVE, true), App_Stop());
    }
    if (out_of_reach(pos, y - r)) {          // hold until the target is reachable again
        restart = true;
        return App_SetSpeedCommand(0.0f);
    }

    bool init = restart || choice != lastChoice;
    restart = false;
    lastChoice = choice;
    if (init) {
        Pid_Reset(&pid);
        slew.last = 0.0f;
    }
    // Own travel in the last 70 ms that the reading cannot show yet (Smith predictor); 0 without it.
    float unseen = (s.flags & SETUP_SMITH) ? Smith_Step(&smith, pos, kalman ? 0.0f : g->tf, init) : 0.0f;

    float u;
    if (kalman) {                           // estimate and target speed, setpoint profile
        float ff, ffr;
        // m: the estimated distance NOW = Kalman distance at the reading's time (70 ms ago)
        //    + the target's travel since (v x 70 ms) - our own travel since (unseen).
        float m = Predictor_Step(&predictor, y, pos, init, g->sigmaA, &ff) - unseen;
        float rp = Profile_Step(&profile, r, m, init, &ffr);   // setpoint on its path; ffr = path speed
        // Deadband: half a sensor step at the current distance (~4 mm at 600 mm, ~10 mm at 900 mm), >= 3 mm.
        // No target speed (ff == 0) counts as a still target: hysteresis and half gain in Pid_Step.
        PidShape sh = { .dead = fmaxf(PRED_DEAD_MM, 0.5f * SensorStepMm(m)), .still = ff == 0.0f };
        // u = slew( shaped P on (m - rp) + target-speed feed-forward ) + profile speed. All terms are speeds:
        // Kp [1/s] x error [mm] = mm/s.
        u = Slew_Step(&slew, Pid_Step(&pid, m, rp, g, ff, &sh)) + ffr;
    } else {                                // the low-passed reading; no target speed, so taken as still
        PidShape sh = { .dead = fmaxf(PRED_DEAD_MM, 0.5f * SensorStepMm(r)), .still = true, .lowpass = true,
                        .offset = unseen };
        u = Slew_Step(&slew, Pid_Step(&pid, y, r, g, 0.0f, &sh));
    }
    return App_SetSpeedCommand(Limit(u, LINMOT_MAX_SPEED_MM_S));
}
