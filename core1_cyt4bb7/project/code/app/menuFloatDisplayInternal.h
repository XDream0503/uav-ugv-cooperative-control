#ifndef MENU_FLOAT_DISPLAY_INTERNAL_H
#define MENU_FLOAT_DISPLAY_INTERNAL_H

#include <stdint.h>

#include "zf_device_ips114.h"

#define MENU_FLOAT_DISPLAY_DECIMALS_MAX (8u)
#define MENU_FLOAT_DISPLAY_CHARS        (15u)

static uint8_t menuFloatDisplayDigitsU64(uint64_t value)
{
    uint8_t digits = 1u;

    while (value >= 10u)
    {
        value /= 10u;
        digits++;
    }
    return digits;
}

static void menuFloatDisplayShowLiteral(uint16_t x,
    uint16_t y,
    const char *literal)
{
    char buf[MENU_FLOAT_DISPLAY_CHARS + 1u];
    uint8_t i;
    uint8_t length = 0u;

    while ((literal[length] != '\0') && (length < MENU_FLOAT_DISPLAY_CHARS))
    {
        length++;
    }
    for (i = 0u; i < MENU_FLOAT_DISPLAY_CHARS; i++)
    {
        buf[i] = ' ';
    }
    for (i = 0u; i < length; i++)
    {
        buf[MENU_FLOAT_DISPLAY_CHARS - length + i] = literal[i];
    }
    buf[MENU_FLOAT_DISPLAY_CHARS] = '\0';
    ips114_show_string(x, y, buf);
}

static uint8_t menuFloatDisplayDecimalsForStep(float step)
{
    uint8_t decimals = 0u;
    double scaled = (step < 0.0f) ? -(double) step : (double) step;

    if (!(scaled > 0.0))
    {
        return MENU_FLOAT_DISPLAY_DECIMALS_MAX;
    }
    while (decimals < MENU_FLOAT_DISPLAY_DECIMALS_MAX)
    {
        uint64_t rounded;
        double difference;

        if (!(scaled < (double) UINT64_MAX) ||
            !((scaled + 0.5) < (double) UINT64_MAX))
        {
            return MENU_FLOAT_DISPLAY_DECIMALS_MAX;
        }
        rounded = (uint64_t) (scaled + 0.5);
        difference = scaled - (double) rounded;

        if (difference < 0.0)
        {
            difference = -difference;
        }
        if (difference <= 0.000001)
        {
            break;
        }
        scaled *= 10.0;
        decimals++;
    }
    return decimals;
}

static uint8_t menuFloatDisplayDecimalsForValue(double value)
{
    uint8_t decimals;
    double scale = 1.0;
    double tolerance = 0.0000001;

    if (value < 0.0)
    {
        value = -value;
    }
    if (!(value >= 0.0) || !(value < (double) UINT64_MAX))
    {
        return MENU_FLOAT_DISPLAY_DECIMALS_MAX;
    }
    for (decimals = 0u; decimals < MENU_FLOAT_DISPLAY_DECIMALS_MAX; decimals++)
    {
        double scaled = value * scale;
        uint64_t rounded;
        double difference;

        if (!(scaled < (double) UINT64_MAX) ||
            !((scaled + 0.5) < (double) UINT64_MAX))
        {
            return MENU_FLOAT_DISPLAY_DECIMALS_MAX;
        }
        rounded = (uint64_t) (scaled + 0.5);
        difference = value - ((double) rounded / scale);

        if (difference < 0.0)
        {
            difference = -difference;
        }
        if (difference <= tolerance)
        {
            return decimals;
        }
        scale *= 10.0;
    }
    return MENU_FLOAT_DISPLAY_DECIMALS_MAX;
}

static uint8_t menuFloatDisplayDecimalsForValueAndStep(double value, float step)
{
    uint8_t stepDecimals = menuFloatDisplayDecimalsForStep(step);
    uint8_t valueDecimals = menuFloatDisplayDecimalsForValue(value);

    return (stepDecimals > valueDecimals) ? stepDecimals : valueDecimals;
}

static void menuFloatDisplayShow(uint16_t x,
    uint16_t y,
    double value,
    uint8_t requestedDecimals)
{
    static const uint64_t scaleTable[MENU_FLOAT_DISPLAY_DECIMALS_MAX + 1u] =
    {
        1u, 10u, 100u, 1000u, 10000u,
        100000u, 1000000u, 10000000u, 100000000u
    };
    char buf[MENU_FLOAT_DISPLAY_CHARS + 1u];
    uint8_t decimals;
    uint8_t selectedDecimals = 0xFFu;
    uint8_t negative = 0u;
    uint8_t pos;
    uint8_t i;
    uint64_t scale = 1u;
    uint64_t scaled = 0u;
    uint64_t intPart;
    uint64_t fracPart;

    if (value != value)
    {
        menuFloatDisplayShowLiteral(x, y, "NAN");
        return;
    }
    if (value < 0.0)
    {
        negative = 1u;
        value = -value;
    }

    decimals = (requestedDecimals <= MENU_FLOAT_DISPLAY_DECIMALS_MAX)
        ? requestedDecimals
        : MENU_FLOAT_DISPLAY_DECIMALS_MAX;
    for (;; decimals--)
    {
        double scaledDouble;
        double roundedDouble;
        uint8_t required;

        scale = scaleTable[decimals];
        scaledDouble = value * (double) scale;
        roundedDouble = scaledDouble + 0.5;
        if ((scaledDouble < (double) UINT64_MAX) &&
            (roundedDouble < (double) UINT64_MAX))
        {
            scaled = (uint64_t) roundedDouble;
            intPart = scaled / scale;
            required = (uint8_t) (negative + menuFloatDisplayDigitsU64(intPart));
            if (decimals != 0u)
            {
                required = (uint8_t) (required + 1u + decimals);
            }
            if (required <= MENU_FLOAT_DISPLAY_CHARS)
            {
                selectedDecimals = decimals;
                break;
            }
        }
        if (decimals == 0u)
        {
            break;
        }
    }
    if (selectedDecimals == 0xFFu)
    {
        menuFloatDisplayShowLiteral(x, y, "OVERFLOW");
        return;
    }

    for (i = 0u; i < MENU_FLOAT_DISPLAY_CHARS; i++)
    {
        buf[i] = ' ';
    }
    buf[MENU_FLOAT_DISPLAY_CHARS] = '\0';
    intPart = scaled / scale;
    fracPart = scaled % scale;
    pos = MENU_FLOAT_DISPLAY_CHARS;
    for (i = 0u; i < selectedDecimals; i++)
    {
        buf[--pos] = (char) ('0' + (fracPart % 10u));
        fracPart /= 10u;
    }
    if (selectedDecimals != 0u)
    {
        buf[--pos] = '.';
    }
    do
    {
        buf[--pos] = (char) ('0' + (intPart % 10u));
        intPart /= 10u;
    } while ((intPart != 0u) && (pos > 0u));
    if ((negative != 0u) && (pos > 0u))
    {
        buf[--pos] = '-';
    }

    ips114_show_string(x, y, buf);
}

#endif
