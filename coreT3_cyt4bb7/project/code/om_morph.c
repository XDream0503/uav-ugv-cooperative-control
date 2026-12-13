/*
 * om_morph.c - [1] 形态学运算
 *
 * 腐蚀 / 膨胀 / 开运算 / 闭运算
 */

#include "om_internal.h"

// ---- typedef ----

typedef struct
{
    uint8_t background;
} morphConfigStruct;

// ---- 内部变量 ----

static morphConfigStruct morphConfig;
static uint8_t g_morphBuffer[UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE];

// ---- 外部函数实现 ----

void morphInit(uint8_t background)
{
    morphConfig.background = background;
}

inline void morphErode(const u8Image* src, const u8Image* kernel, u8Image* dst)
{
    for (uint16_t i = 0; i < src->size; i++)
    {
        uint16_t y = i / src->xLen;
        uint16_t x = i % src->xLen;

        uint8_t result = cReverse(morphConfig.background);

        // 遍历内核，但减少不必要的计算
        for (uint16_t j = 0; j < kernel->size && result == cReverse(morphConfig.background); j++)
        {
            if (kernel->ptr[j] == cReverse(morphConfig.background))
            {
                uint16_t kx = j % kernel->xLen;
                uint16_t ky = j / kernel->xLen;

                int32_t px = (int32_t) x + (int32_t) kx - (int32_t) (kernel->xLen >> 1);
                int32_t py = (int32_t) y + (int32_t) ky - (int32_t) (kernel->yLen >> 1);

                result = (px < 0 || px >= src->xLen || py < 0 || py >= src->yLen) ? morphConfig.background : (src->ptr[py * src->xLen + px] == morphConfig.background ? morphConfig.background : result);
            }
        }

        dst->ptr[i] = result;
    }
}

inline void morphDilate(const u8Image* src, const u8Image* kernel, u8Image* dst)
{
    for (uint16_t i = 0; i < src->size; i++)
    {
        uint16_t y = i / src->xLen;
        uint16_t x = i % src->xLen;

        uint8_t result = morphConfig.background;

        // 遍历内核，但减少不必要的计算
        for (uint16_t j = 0; j < kernel->size && result == morphConfig.background; j++)
        {
            if (kernel->ptr[j] == cReverse(morphConfig.background))
            {
                uint16_t kx = j % kernel->xLen;
                uint16_t ky = j / kernel->xLen;

                int32_t px = (int32_t) x + (int32_t) kx - (int32_t) (kernel->xLen >> 1);
                int32_t py = (int32_t) y + (int32_t) ky - (int32_t) (kernel->yLen >> 1);

                result = (px < 0 || px >= src->xLen || py < 0 || py >= src->yLen) ? morphConfig.background : (src->ptr[py * src->xLen + px] == morphConfig.background ? result : cReverse(morphConfig.background));
            }
        }

        dst->ptr[i] = result;
    }
}

inline void morphOpen(const u8Image* src, const u8Image* kernel, u8Image* dst)
{
    if (src->xLen * src->yLen > UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE) return;

    // 使用全局缓冲区，避免栈分配
    memset(g_morphBuffer, 0, src->xLen * src->yLen * sizeof(uint8_t));
    u8Image tempImg = {g_morphBuffer, src->xLen, src->yLen, src->xLen * src->yLen};

    morphErode(src, kernel, &tempImg);
    morphDilate(&tempImg, kernel, dst);
}

inline void morphClose(const u8Image* src, const u8Image* kernel, u8Image* dst)
{
    if (src->xLen * src->yLen > UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE) return;

    // 使用全局缓冲区，避免栈分配
    memset(g_morphBuffer, 0, src->xLen * src->yLen * sizeof(uint8_t));
    u8Image tempImg = {g_morphBuffer, src->xLen, src->yLen, src->xLen * src->yLen};

    morphDilate(src, kernel, &tempImg);
    morphErode(&tempImg, kernel, dst);
}
