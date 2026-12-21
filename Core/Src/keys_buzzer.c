#include "keys_buzzer.h"
#include "meter_config.h"
#include "main.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    bool          raw_last;
    bool          stable;
    uint32_t      change_tick;
    uint32_t      press_tick;
    bool          long_fired;
    KeyEvent_t    pending_evt;
} KeyState_t;

static KeyState_t s_keys[KEY_ID_COUNT] = {
    { KEY_MODE_GPIO_Port, KEY_MODE_Pin, false, false, 0, 0, false, KEY_EVT_NONE },
    { KEY_HOLD_GPIO_Port, KEY_HOLD_Pin, false, false, 0, 0, false, KEY_EVT_NONE },
    { KEY_UP_GPIO_Port,   KEY_UP_Pin,   false, false, 0, 0, false, KEY_EVT_NONE },
    { KEY_DOWN_GPIO_Port, KEY_DOWN_Pin, false, false, 0, 0, false, KEY_EVT_NONE }
};

static bool     s_buzzer_cont       = false;
static bool     s_buzzer_beep_on    = false;
static uint32_t s_buzzer_beep_until = 0U;

static void Buzzer_WritePin(bool active)
{
#if BUZZER_ACTIVE_LOW
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, active ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, active ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}

void KeysBuzzer_Init(void)
{
    s_buzzer_cont    = false;
    s_buzzer_beep_on = false;
    Buzzer_WritePin(false);

    uint32_t now = HAL_GetTick();
    for (uint8_t i = 0; i < KEY_ID_COUNT; i++) {
        bool pressed = (HAL_GPIO_ReadPin(s_keys[i].port, s_keys[i].pin) == GPIO_PIN_RESET);
        s_keys[i].raw_last    = pressed;
        s_keys[i].stable      = pressed;
        s_keys[i].change_tick = now;
        s_keys[i].press_tick  = now;
        s_keys[i].long_fired  = pressed; /* 防止上电按住误触发 */
        s_keys[i].pending_evt = KEY_EVT_NONE;
    }
}

void Keys_Scan(void)
{
    uint32_t now = HAL_GetTick();

    for (uint8_t i = 0; i < KEY_ID_COUNT; i++) {
        KeyState_t *k = &s_keys[i];
        bool raw = (HAL_GPIO_ReadPin(k->port, k->pin) == GPIO_PIN_RESET);

        if (raw != k->raw_last) {
            k->raw_last    = raw;
            k->change_tick = now;
        }

        if ((now - k->change_tick) >= KEY_DEBOUNCE_MS) {
            if (raw != k->stable) {
                k->stable = raw;
                if (k->stable) {
                    /* 刚按下 */
                    k->press_tick = now;
                    k->long_fired = false;
                } else {
                    /* 刚松开：若未触发过长按则产生短按事件 */
                    if (!k->long_fired) {
                        k->pending_evt = KEY_EVT_SHORT;
                    }
                }
            } else if (k->stable && !k->long_fired) {
                /* 持续按下达到长按阈值 */
                if ((now - k->press_tick) >= KEY_LONG_PRESS_MS) {
                    k->long_fired  = true;
                    k->pending_evt = KEY_EVT_LONG;
                }
            }
        }
    }
}

KeyEvent_t Keys_PopEvent(KeyId_t id)
{
    if (id >= KEY_ID_COUNT) {
        return KEY_EVT_NONE;
    }
    KeyEvent_t evt = s_keys[id].pending_evt;
    s_keys[id].pending_evt = KEY_EVT_NONE;
    return evt;
}

void Buzzer_SetContinuous(bool on)
{
    s_buzzer_cont = on;
    Buzzer_Update();
}

void Buzzer_BeepMs(uint16_t duration_ms)
{
    s_buzzer_beep_on    = true;
    s_buzzer_beep_until = HAL_GetTick() + (uint32_t)duration_ms;
    Buzzer_Update();
}

void Buzzer_Update(void)
{
    if (s_buzzer_beep_on) {
        if ((int32_t)(HAL_GetTick() - s_buzzer_beep_until) >= 0) {
            s_buzzer_beep_on = false;
        }
    }
    Buzzer_WritePin(s_buzzer_cont || s_buzzer_beep_on);
}
