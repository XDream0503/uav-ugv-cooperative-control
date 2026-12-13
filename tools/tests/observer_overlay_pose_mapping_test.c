#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "observerOverlayPoseMapping.h"

static void assertMapped(float rawX, float rawY, float offsetX, float offsetY,
    uint16_t expectedX, uint16_t expectedY)
{
    observerOverlayPoseMapping mapping;
    observerOverlayPoseMap(rawX, rawY, offsetX, offsetY, 1u,
        0.0f, 1u, &mapping);
    assert(mapping.poseMapped != 0u);
    assert(mapping.x == expectedX && mapping.y == expectedY);
}

static void assertHidden(float rawX, float rawY, float offsetX, float offsetY)
{
    observerOverlayPoseMapping mapping;
    observerOverlayPoseMap(rawX, rawY, offsetX, offsetY, 1u,
        0.0f, 1u, &mapping);
    assert(mapping.poseMapped == 0u && mapping.headingMapped == 0u);
}

static void testCore3Core4Bounds(void)
{
    assertMapped(0.0f, 115.0f, 43.0f, -115.0f, 43u, 0u);
    assertMapped(144.0f, 119.0f, 43.0f, -115.0f, 187u, 4u);
    assertHidden(144.01f, 115.0f, 43.0f, -115.0f);
    assertHidden(0.0f, 114.99f, 43.0f, -115.0f);
    assertMapped(144.0f, 115.0f, 43.0f, -115.0f, 187u, 0u);

    assertMapped(0.0f, 0.0f, 0.0f, 100.0f, 0u, 100u);
    assertMapped(187.0f, 19.0f, 0.0f, 100.0f, 187u, 119u);
    assertHidden(187.01f, 0.0f, 0.0f, 100.0f);
    assertHidden(0.0f, 19.01f, 0.0f, 100.0f);
    assertMapped(187.0f, 0.0f, 0.0f, 100.0f, 187u, 100u);
}

static void testRawHeadingAndValidity(void)
{
    static const float headings[] = {
        0.0f, 1.5707963f, -1.5707963f, 3.1415926f
    };
    static const int16_t expectedQ8[] = {0, 402, -402, 804};
    observerOverlayPoseMapping mapping;
    uint32_t index;

    for (index = 0u; index < sizeof(headings) / sizeof(headings[0]); ++index)
    {
        observerOverlayPoseMap(0.0f, 0.0f, 0.0f, 100.0f, 1u,
            headings[index], 1u, &mapping);
        assert(mapping.poseMapped != 0u && mapping.headingMapped != 0u);
        assert(mapping.headingQ8 == expectedQ8[index]);
    }
    observerOverlayPoseMap(0.0f, 0.0f, 0.0f, 100.0f, 1u,
        1.0f, 0u, &mapping);
    assert(mapping.poseMapped != 0u && mapping.headingMapped == 0u);
    observerOverlayPoseMap(0.0f, 0.0f, 0.0f, 100.0f, 0u,
        1.0f, 1u, &mapping);
    assert(mapping.poseMapped == 0u && mapping.headingMapped == 0u);
}

int main(void)
{
    testCore3Core4Bounds();
    testRawHeadingAndValidity();
    puts("observer overlay pose mapping tests passed");
    return 0;
}
