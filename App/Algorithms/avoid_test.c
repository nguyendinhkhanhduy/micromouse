#include "avoid_test.h"
#include "n20_test.h"
#include "vl53_test.h"

volatile Avoid_TestState avoid_test;
static uint32_t state_started;
static uint8_t escaping;
static volatile uint8_t enabled;
void Avoid_Test_Enable(uint8_t value) { enabled=value; }
void Avoid_Test_Prepare(void)
{
    enabled=0; N20_Test_Stop();
    avoid_test=(Avoid_TestState){0}; escaping=0;
    if(!n20_test.ready) { avoid_test.error=1; avoid_test.state=AVOID_FAULT; }
    else if(!vl53_test[1].ready || !vl53_test[2].ready) {
        avoid_test.error=2; avoid_test.state=AVOID_FAULT;
    } else { avoid_test.state=AVOID_STARTUP; state_started=HAL_GetTick(); }
}

static void Enter(AvoidState state)
{
    avoid_test.state = state;
    state_started = HAL_GetTick();
}

static void Fault(uint8_t error)
{
    N20_Test_Stop();
    avoid_test.error = error;
    Enter(AVOID_FAULT);
}

static void Drive(int left, int right, AvoidState state)
{
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    if(!enabled) { __set_PRIMASK(irq); return; }
    N20_SetDrive((int8_t)(left * AVOID_LEFT_POLARITY),
                 (int8_t)(right * AVOID_RIGHT_POLARITY));
    Enter(state);
    __set_PRIMASK(irq);
}

static uint8_t ReadPair(void)
{
    /* ST's single-shot API blocks. */
    N20_Test_Stop();
    VL53_Test_ReadOne(1); /* J5 RIGHT, PA5 */
    VL53_Test_ReadOne(2); /* J6 LEFT, PA6 */
    if (!vl53_test[1].valid || !vl53_test[2].valid ||
        vl53_test[1].api_status != 0 || vl53_test[2].api_status != 0) {
        Fault(3);
        return 0;
    }
    avoid_test.right_mm = vl53_test[1].mm;
    avoid_test.left_mm = vl53_test[2].mm;
    return 1;
}

void Avoid_Test_Init(void)
{
    avoid_test = (Avoid_TestState){0};
    escaping = 0;
    N20_Test_Init();
    N20_Test_Stop(); /* Cancel the six-step automatic motor test. */
    if (!n20_test.ready || n20_test.status != HAL_OK) { Fault(1); return; }
    VL53_Test_InitSelected(0x06U); /* Only J5 and J6, independent of test mask. */
    if (!vl53_test[1].ready || !vl53_test[2].ready) { Fault(2); return; }
    Enter(AVOID_STARTUP);
    enabled=1;
}

void Avoid_Test_Task(void)
{
    if(!enabled) { N20_Test_Stop(); return; }
    uint32_t elapsed = HAL_GetTick() - state_started;
    switch (avoid_test.state) {
    case AVOID_STARTUP:
        if (elapsed >= 3000U) Enter(AVOID_SCAN);
        break;
    case AVOID_SCAN:
        if (!ReadPair()) break;
        if (avoid_test.right_mm < AVOID_TRIGGER_MM ||
            avoid_test.left_mm < AVOID_TRIGGER_MM) {
            if (avoid_test.attempts >= 3U) { Enter(AVOID_BLOCKED); break; }
            ++avoid_test.attempts;
            escaping = 1;
            Drive(-AVOID_DUTY_PERCENT, -AVOID_DUTY_PERCENT, AVOID_REVERSE);
        } else if (escaping && (avoid_test.right_mm < AVOID_CLEAR_MM ||
                                avoid_test.left_mm < AVOID_CLEAR_MM)) {
            Enter(AVOID_SCAN_TURN);
        } else {
            escaping = 0;
            avoid_test.attempts = 0;
            Drive(AVOID_DUTY_PERCENT, AVOID_DUTY_PERCENT, AVOID_FORWARD);
        }
        break;
    case AVOID_FORWARD:
        if (elapsed >= AVOID_FORWARD_MS) { N20_Test_Stop(); Enter(AVOID_SCAN); }
        break;
    case AVOID_REVERSE:
        if (elapsed >= AVOID_REVERSE_MS) { N20_Test_Stop(); Enter(AVOID_SETTLE); }
        break;
    case AVOID_SETTLE:
        if (elapsed >= 150U) Enter(AVOID_SCAN_TURN);
        break;
    case AVOID_SCAN_TURN:
        if (!ReadPair()) break;
        if (avoid_test.right_mm < AVOID_TRIGGER_MM &&
            avoid_test.left_mm < AVOID_TRIGGER_MM) { Enter(AVOID_BLOCKED); break; }
        /* Larger distance wins; exact tie alternates the previous direction. */
        if (avoid_test.right_mm > avoid_test.left_mm) avoid_test.turn = 1;
        else if (avoid_test.left_mm > avoid_test.right_mm) avoid_test.turn = -1;
        else avoid_test.turn = avoid_test.turn == 1 ? -1 : 1;
        Drive(avoid_test.turn * AVOID_DUTY_PERCENT,
              -avoid_test.turn * AVOID_DUTY_PERCENT, AVOID_TURN);
        ++avoid_test.maneuvers;
        break;
    case AVOID_TURN:
        if (elapsed >= AVOID_TURN_MS) { N20_Test_Stop(); Enter(AVOID_SCAN); }
        break;
    case AVOID_BLOCKED:
        if (elapsed < 300U) break;
        if (!ReadPair()) break;
        if (avoid_test.right_mm >= AVOID_CLEAR_MM && avoid_test.left_mm >= AVOID_CLEAR_MM) {
            escaping = 0;
            avoid_test.attempts = 0;
            Enter(AVOID_SCAN);
        } else Enter(AVOID_BLOCKED);
        break;
    case AVOID_FAULT:
    default:
        N20_Test_Stop();
        break;
    }
}
