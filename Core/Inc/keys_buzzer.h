#ifndef __KEYS_BUZZER_H
#define __KEYS_BUZZER_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    KEY_ID_MODE = 0,
    KEY_ID_HOLD = 1,
    KEY_ID_UP   = 2,
    KEY_ID_DOWN = 3,
    KEY_ID_COUNT
} KeyId_t;

typedef enum {
    KEY_EVT_NONE  = 0,
    KEY_EVT_SHORT = 1,
    KEY_EVT_LONG  = 2
} KeyEvent_t;

void KeysBuzzer_Init(void);
void Keys_Scan(void);
KeyEvent_t Keys_PopEvent(KeyId_t id);

void Buzzer_SetContinuous(bool on);
void Buzzer_BeepMs(uint16_t duration_ms);
void Buzzer_Update(void);

#endif /* __KEYS_BUZZER_H */
