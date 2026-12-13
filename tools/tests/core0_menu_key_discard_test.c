#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "menuKey.h"

#define MENU_KEY_SHOCK_PERIOD_MS  (10u)
#define MENU_KEY_LONG_PERIOD_MS   (1000u)
#define GPIO_HIGH                 (1u)
#define GPI                       (0u)
#define GPI_PULL_UP               (0u)
#define MENU_KEY_RELEASE_LEVEL    GPIO_HIGH

static const uint8_t keyPins[MENU_KEY_COUNT] = {0u, 1u, 2u, 3u, 4u};
static uint8_t physicalLevel[MENU_KEY_COUNT];

static void gpio_init(uint8_t pin, uint8_t mode, uint8_t level, uint8_t pull)
{
    (void) mode;
    (void) pull;
    physicalLevel[pin] = level;
}

static uint8_t gpio_get_level(uint8_t pin)
{
    return physicalLevel[pin];
}

#include "menuKeyStateMachineImpl.h"

static void scanMany(uint32_t count)
{
    uint32_t i;
    for (i = 0u; i < count; i++) menuKeyScan();
}

static void testDiscardedPressCannotCrossUnlock(uint32_t scansBeforeDiscard)
{
    menuKeyInit(10u);
    physicalLevel[MENU_KEY_5] = 0u;
    scanMany(scansBeforeDiscard);

    menuKeyDiscardUntilRelease(MENU_KEY_5);
    scanMany(150u);
    assert(menuKeyGetState(MENU_KEY_5) == MENU_KEY_RELEASE);

    physicalLevel[MENU_KEY_5] = GPIO_HIGH;
    menuKeyScan();
    assert(menuKeyGetState(MENU_KEY_5) == MENU_KEY_RELEASE);

    physicalLevel[MENU_KEY_5] = 0u;
    scanMany(5u);
    physicalLevel[MENU_KEY_5] = GPIO_HIGH;
    menuKeyScan();
    assert(menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS);
}

int main(void)
{
    testDiscardedPressCannotCrossUnlock(5u);
    testDiscardedPressCannotCrossUnlock(120u);
    puts("Core0 menu key discard-until-release tests PASS");
    return 0;
}
