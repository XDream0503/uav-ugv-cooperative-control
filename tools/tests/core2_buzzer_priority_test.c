#include <assert.h>
#include <stdint.h>

#define _PIN_MAP_H_
#define _CONFIG_CHASSIS_REMOTE_H_
#define _CHASSIS_LINK_H_
#define _zf_driver_gpio_h_

#define BEEP_PIN (1u)
#define BEEP_TICKS_SHORT (200u)

#define CHASSIS_LINK_BUZZER_SILENT      (0u)
#define CHASSIS_LINK_BUZZER_1HZ         (1u)
#define CHASSIS_LINK_BUZZER_LONG        (2u)
#define CHASSIS_LINK_BUZZER_3S          (3u)
#define CHASSIS_LINK_BUZZER_WARN        (4u)
#define CHASSIS_LINK_BUZZER_ARMED_IDLE  (5u)
#define CHASSIS_LINK_BUZZER_WAITING     (6u)
#define CHASSIS_LINK_BUZZER_THREE_BEEPS (7u)
#define CHASSIS_LINK_BUZZER_LORA_IDLE   (8u)

#define GPO (0u)
#define GPIO_LOW (0u)
#define GPO_PUSH_PULL (0u)

static uint8_t gpioLevel;
static uint32_t gpioWrites;

static void testGpioInit(uint8_t pin, uint8_t mode, uint8_t level, uint8_t pull)
{
    (void) pin;
    (void) mode;
    (void) pull;
    gpioLevel = level;
    gpioWrites++;
}

static void testGpioHigh(uint8_t pin)
{
    (void) pin;
    gpioLevel = 1u;
    gpioWrites++;
}

static void testGpioLow(uint8_t pin)
{
    (void) pin;
    gpioLevel = 0u;
    gpioWrites++;
}

#define gpio_init(pin, mode, level, pull) testGpioInit((pin), (mode), (level), (pull))
#define gpio_high(pin) testGpioHigh((pin))
#define gpio_low(pin) testGpioLow((pin))

#include "../../core2_cyt4bb7/project/code/app/buzzer.c"

static void expectPatternStartsHigh(uint8_t pattern)
{
    uint32_t before = gpioWrites;
    buzzerSetPattern(pattern);
    buzzerTick();
    assert(gpioWrites == before + 1u);
    assert(gpioLevel == 1u);
}

int main(void)
{
    buzzerInit();
    assert(gpioLevel == 0u);

    expectPatternStartsHigh(CHASSIS_LINK_BUZZER_WAITING);
    expectPatternStartsHigh(CHASSIS_LINK_BUZZER_LORA_IDLE);
    expectPatternStartsHigh(CHASSIS_LINK_BUZZER_3S);
    expectPatternStartsHigh(CHASSIS_LINK_BUZZER_THREE_BEEPS);

    buzzerSetPattern(CHASSIS_LINK_BUZZER_SILENT);
    buzzerBeepEvent(2u);
    buzzerTick();
    assert(gpioLevel == 1u);

    rhythmTick = 5000u;
    buzzerSetHardwareInitFault(1u);
    buzzerBeepEvent(2u);
    buzzerTick();
    assert(gpioLevel == 0u); /* hardware fault suppresses the pending event */

    buzzerSetHardwareInitFault(0u);
    buzzerSetPattern(CHASSIS_LINK_BUZZER_WARN);
    rhythmTick = 250u;
    buzzerBeepEvent(2u);
    buzzerTick();
    assert(gpioLevel == 0u); /* WARN phase suppresses the pending event */

    buzzerSetRunaway(1u);
    buzzerTick();
    assert(gpioLevel == 1u); /* runaway overrides every lower-priority request */

    buzzerSetRunaway(0u);
    buzzerSetPattern(CHASSIS_LINK_BUZZER_SILENT);
    eventRemainTicks = 0u;
    buzzerTick();
    assert(gpioLevel == 0u);
    return 0;
}
