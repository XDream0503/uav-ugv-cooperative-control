/*
 * om_canny.c - [4] 高斯模糊及Canny边缘检测
 *
 * 3x3定点高斯核 / 逐行流水线 Sobel+NMS+滞后门限 边缘检测
 */

#include "om_internal.h"

// ---- define ----

#define CANNY_RING_WIDTH (OM_CANNY_RING_WIDTH)

// ---- typedef ----

typedef struct
{
    uint32_t width;
    uint32_t height;
    uint32_t pixelCount;
    uint32_t cropStartX;
    uint32_t cropStartY;
    uint32_t cropEndX;
    uint32_t cropEndY;
    uint32_t blurStartX;
    uint32_t blurStartY;
    uint32_t blurEndX;
    uint32_t blurEndY;
} gaussConfigStruct;

typedef struct
{
    uint32_t width;
    uint32_t height;
    uint32_t pixelCount;
    uint32_t sobelStartX;
    uint32_t sobelStartY;
    uint32_t sobelEndX;
    uint32_t sobelEndY;
    uint32_t nmsStartX;
    uint32_t nmsStartY;
    uint32_t nmsEndX;
    uint32_t nmsEndY;
    uint16_t thresholdLow;
    uint16_t thresholdHigh;
    uint32_t thresholdLowSq;
    uint32_t thresholdHighSq;
    int32_t trackOffsets[8];
} cannyConfigStruct;

// ---- 内部变量 ----

static uint16_t gaussKernelPreValueInt0[256];
static uint16_t gaussKernelPreValueInt1[256];
static uint16_t gaussKernelPreValueInt2[256];
static gaussConfigStruct gaussConfig = {0u};
static cannyConfigStruct cannyConfig = {0u};
static uint32_t sobelMapRing[3][CANNY_RING_WIDTH] = {0};
static uint8_t sobelDirMapRing[3][CANNY_RING_WIDTH] = {0};
static uint16_t cannyEdgeQueue[UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE] = {0};

// ---- 外部函数实现 ----

// kernelSize = 3u;
void gaussianInit(const u8Image* src, float sigma, uint32_t startX, uint32_t startY, uint32_t endX, uint32_t endY)
{
    // gaussianKernelTemp[0] : 四个角点对应的核值
    // gaussianKernelTemp[1] : 四个边点对应的核值
    // gaussianKernelTemp[2] : 中心点对应的核值
    float gaussianKernelTemp[3] = {0.0f, 0.0f, 0.0f};

    memset(&gaussConfig, 0, sizeof(gaussConfig));

    if ((NULL == src) || (NULL == src->ptr) || (0u == src->xLen) || (0u == src->yLen) ||
        (src->xLen > CANNY_RING_WIDTH) || ((src->xLen * src->yLen) > UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE))
    {
        memset(gaussKernelPreValueInt0, 0, sizeof(gaussKernelPreValueInt0));
        memset(gaussKernelPreValueInt1, 0, sizeof(gaussKernelPreValueInt1));
        memset(gaussKernelPreValueInt2, 0, sizeof(gaussKernelPreValueInt2));
        return;
    }

    gaussConfig.width = src->xLen;
    gaussConfig.height = src->yLen;
    gaussConfig.pixelCount = src->xLen * src->yLen;

    if (startX > endX)
    {
        uint32_t temp = startX;
        startX = endX;
        endX = temp;
    }
    if (startY > endY)
    {
        uint32_t temp = startY;
        startY = endY;
        endY = temp;
    }

    gaussConfig.cropStartX = unsignRange(startX, gaussConfig.width - 1u);
    gaussConfig.cropStartY = unsignRange(startY, gaussConfig.height - 1u);
    gaussConfig.cropEndX = range(endX, gaussConfig.cropStartX, gaussConfig.width - 1u);
    gaussConfig.cropEndY = range(endY, gaussConfig.cropStartY, gaussConfig.height - 1u);

    gaussConfig.blurStartX = 1u;
    gaussConfig.blurStartY = 1u;
    gaussConfig.blurEndX = 0u;
    gaussConfig.blurEndY = 0u;

    if ((gaussConfig.width >= 3u) && (gaussConfig.height >= 3u) &&
        ((gaussConfig.cropEndX - gaussConfig.cropStartX) >= 2u) &&
        ((gaussConfig.cropEndY - gaussConfig.cropStartY) >= 2u))
    {
        gaussConfig.blurStartX = (0u == gaussConfig.cropStartX) ? 1u : (gaussConfig.cropStartX + 1u);
        gaussConfig.blurStartY = (0u == gaussConfig.cropStartY) ? 1u : (gaussConfig.cropStartY + 1u);
        gaussConfig.blurEndX = (gaussConfig.cropEndX >= (gaussConfig.width - 1u)) ? (gaussConfig.width - 2u) : (gaussConfig.cropEndX - 1u);
        gaussConfig.blurEndY = (gaussConfig.cropEndY >= (gaussConfig.height - 1u)) ? (gaussConfig.height - 2u) : (gaussConfig.cropEndY - 1u);
    }

    if (sigma <= 0.0f)
    {
        memset(gaussKernelPreValueInt0, 0, sizeof(gaussKernelPreValueInt0));
        memset(gaussKernelPreValueInt1, 0, sizeof(gaussKernelPreValueInt1));
        memset(gaussKernelPreValueInt2, 0, sizeof(gaussKernelPreValueInt2));
        return;
    }

    float sigma2 = sigma * sigma;
    float coeff = 1.0f / (TWO_PI * sigma2);
    float sum = 0.0f;

    // 生成 3x3 高斯核，并提取 3 个唯一值（角点/边点/中心）
    for (uint8_t y = 0u; y < 3; y++)
    {
        for (uint8_t x = 0u; x < 3; x++)
        {
            int16_t dx = (int16_t) x - 1;
            int16_t dy = (int16_t) y - 1;
            float exponent = -((float) (dx * dx + dy * dy)) / (2.0f * sigma2);
            float value = (float) exp((double) exponent) * coeff;

            if (0 == dx && 0 == dy) gaussianKernelTemp[2] = value;
            else if (0 == dx || 0 == dy) gaussianKernelTemp[1] = value;
            else gaussianKernelTemp[0] = value;

            sum += value;
        }
    }

    if (sum <= 0.0f)
    {
        memset(gaussKernelPreValueInt0, 0, sizeof(gaussKernelPreValueInt0));
        memset(gaussKernelPreValueInt1, 0, sizeof(gaussKernelPreValueInt1));
        memset(gaussKernelPreValueInt2, 0, sizeof(gaussKernelPreValueInt2));
        return;
    }

    // 归一化 3 个唯一核值
    gaussianKernelTemp[0] /= sum;
    gaussianKernelTemp[1] /= sum;
    gaussianKernelTemp[2] /= sum;

    // 预计算核值与 8bit 灰度值相乘的 定点数 (放缩256倍)，消除内层浮点开销
    for (uint16_t gray = 0u; gray < 256; gray++)
    {
        gaussKernelPreValueInt0[gray] = (uint16_t) (gaussianKernelTemp[0] * (float) gray * 256.0f);
        gaussKernelPreValueInt1[gray] = (uint16_t) (gaussianKernelTemp[1] * (float) gray * 256.0f);
        gaussKernelPreValueInt2[gray] = (uint16_t) (gaussianKernelTemp[2] * (float) gray * 256.0f);
    }
}

void gaussianBlur(const u8Image* src, u8Image* dst)
{
    if (NULL == src || NULL == src->ptr || NULL == dst || NULL == dst->ptr) return;
    if (0u == gaussConfig.width || gaussConfig.blurStartX > gaussConfig.blurEndX) return;

    for (uint32_t y = gaussConfig.blurStartY; y <= gaussConfig.blurEndY; y++)
    {
        const uint8_t* row0 = src->ptr + (y - 1u) * gaussConfig.width;
        const uint8_t* row1 = src->ptr + y * gaussConfig.width;
        const uint8_t* row2 = src->ptr + (y + 1u) * gaussConfig.width;
        uint8_t* dstRow = dst->ptr + y * gaussConfig.width;

        for (uint32_t x = gaussConfig.blurStartX; x <= gaussConfig.blurEndX; x++)
        {
            uint32_t result = gaussKernelPreValueInt0[row0[x - 1u]] + gaussKernelPreValueInt1[row0[x]] + gaussKernelPreValueInt0[row0[x + 1u]] +
                              gaussKernelPreValueInt1[row1[x - 1u]] + gaussKernelPreValueInt2[row1[x]] + gaussKernelPreValueInt1[row1[x + 1u]] +
                              gaussKernelPreValueInt0[row2[x - 1u]] + gaussKernelPreValueInt1[row2[x]] + gaussKernelPreValueInt0[row2[x + 1u]];

            result = (result + 128) >> 8;
            dstRow[x] = (uint8_t) ((result > 255) ? 255 : result);
        }
    }
}

void cannyInit(const u8Image* src, float sigma, uint32_t startX, uint32_t startY, uint32_t endX, uint32_t endY, uint16_t thresholdLow, uint16_t thresholdHigh)
{
    gaussianInit(src, sigma, startX, startY, endX, endY);

    memset(&cannyConfig, 0, sizeof(cannyConfig));

    if ((NULL == src) || (NULL == src->ptr) || (0u == src->xLen) || (0u == src->yLen) ||
        (src->xLen > CANNY_RING_WIDTH) || ((src->xLen * src->yLen) > UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE)) return;

    cannyConfig.width = src->xLen;
    cannyConfig.height = src->yLen;
    cannyConfig.pixelCount = src->xLen * src->yLen;

    if (thresholdLow > thresholdHigh)
    {
        uint16_t temp = thresholdLow;
        thresholdLow = thresholdHigh;
        thresholdHigh = temp;
    }

    cannyConfig.thresholdLow = thresholdLow;
    cannyConfig.thresholdHigh = thresholdHigh;

    // 提前计算平方
    cannyConfig.thresholdLowSq = (uint32_t) thresholdLow * thresholdLow;
    cannyConfig.thresholdHighSq = (uint32_t) thresholdHigh * thresholdHigh;

    cannyConfig.sobelStartX = 1u;
    cannyConfig.sobelStartY = 1u;
    cannyConfig.sobelEndX = 0u;
    cannyConfig.sobelEndY = 0u;
    cannyConfig.nmsStartX = 1u;
    cannyConfig.nmsStartY = 1u;
    cannyConfig.nmsEndX = 0u;
    cannyConfig.nmsEndY = 0u;

    if ((gaussConfig.blurEndX > (gaussConfig.blurStartX + 1u)) &&
        (gaussConfig.blurEndY > (gaussConfig.blurStartY + 1u)))
    {
        cannyConfig.sobelStartX = gaussConfig.blurStartX + 1u;
        cannyConfig.sobelStartY = gaussConfig.blurStartY + 1u;
        cannyConfig.sobelEndX = gaussConfig.blurEndX - 1u;
        cannyConfig.sobelEndY = gaussConfig.blurEndY - 1u;
    }

    if ((cannyConfig.sobelEndX > (cannyConfig.sobelStartX + 1u)) &&
        (cannyConfig.sobelEndY > (cannyConfig.sobelStartY + 1u)))
    {
        cannyConfig.nmsStartX = cannyConfig.sobelStartX + 1u;
        cannyConfig.nmsStartY = cannyConfig.sobelStartY + 1u;
        cannyConfig.nmsEndX = cannyConfig.sobelEndX - 1u;
        cannyConfig.nmsEndY = cannyConfig.sobelEndY - 1u;
    }

    // 预先计算滞后门限追踪(连边)阶段需要的直接邻信偏移
    cannyConfig.trackOffsets[0] = -(int32_t) gaussConfig.width - 1;
    cannyConfig.trackOffsets[1] = -(int32_t) gaussConfig.width;
    cannyConfig.trackOffsets[2] = -(int32_t) gaussConfig.width + 1;
    cannyConfig.trackOffsets[3] = -1;
    cannyConfig.trackOffsets[4] = 1;
    cannyConfig.trackOffsets[5] = (int32_t) gaussConfig.width - 1;
    cannyConfig.trackOffsets[6] = (int32_t) gaussConfig.width;
    cannyConfig.trackOffsets[7] = (int32_t) gaussConfig.width + 1;
}

/* 运行时仅更新 Canny 双阈值，不重算高斯核与 ROI，便于按键调参 */
void cannySetThreshold(uint16_t thresholdLow, uint16_t thresholdHigh)
{
    if (thresholdLow > thresholdHigh)
    {
        uint16_t temp = thresholdLow;
        thresholdLow = thresholdHigh;
        thresholdHigh = temp;
    }

    cannyConfig.thresholdLow = thresholdLow;
    cannyConfig.thresholdHigh = thresholdHigh;
    cannyConfig.thresholdLowSq = (uint32_t) thresholdLow * thresholdLow;
    cannyConfig.thresholdHighSq = (uint32_t) thresholdHigh * thresholdHigh;
}

void cannyEdgeDetection(const u8Image* src, u8Image* dstGaussBlur, u8Image* dst)
{
    if (NULL == src || NULL == src->ptr || NULL == dstGaussBlur || NULL == dstGaussBlur->ptr ||
        NULL == dst || NULL == dst->ptr) return;
    if (0u == cannyConfig.pixelCount || 0u == gaussConfig.width) return;

    uint32_t queueHead = 0u;
    uint32_t queueTail = 0u;

    // 清零目标画布、ring buffer 残留、高斯模糊边界脏值
    memset(dst->ptr, BLACK, gaussConfig.width * gaussConfig.height);
    memset(dstGaussBlur->ptr, 0, gaussConfig.width * gaussConfig.height);
    memset(sobelMapRing, 0, sizeof(sobelMapRing));
    memset(sobelDirMapRing, 0, sizeof(sobelDirMapRing));

    for (uint32_t y = gaussConfig.blurStartY; y <= gaussConfig.blurEndY; y++)
    {
        // ================== 第1阶段: 高斯模糊 ==================
        const uint8_t* row0 = src->ptr + (y - 1u) * gaussConfig.width;
        const uint8_t* row1 = src->ptr + y * gaussConfig.width;
        const uint8_t* row2 = src->ptr + (y + 1u) * gaussConfig.width;
        uint8_t* dstRow = dstGaussBlur->ptr + y * gaussConfig.width;

        for (uint32_t x = gaussConfig.blurStartX; x <= gaussConfig.blurEndX; x++)
        {
            uint32_t result = gaussKernelPreValueInt0[row0[x - 1u]] + gaussKernelPreValueInt1[row0[x]] + gaussKernelPreValueInt0[row0[x + 1u]] +
                              gaussKernelPreValueInt1[row1[x - 1u]] + gaussKernelPreValueInt2[row1[x]] + gaussKernelPreValueInt1[row1[x + 1u]] +
                              gaussKernelPreValueInt0[row2[x - 1u]] + gaussKernelPreValueInt1[row2[x]] + gaussKernelPreValueInt0[row2[x + 1u]];

            result = (result + 128) >> 8;
            dstRow[x] = (uint8_t) ((result > 255) ? 255 : result);
        }

        // ================== 第2阶段: Sobel计算 ==================
        if ((cannyConfig.sobelStartX <= cannyConfig.sobelEndX) &&
            (cannyConfig.sobelStartY <= cannyConfig.sobelEndY) &&
            (y >= (cannyConfig.sobelStartY + 1u)) &&
            ((y - 1u) <= cannyConfig.sobelEndY))
        {
            const uint8_t* s_row0 = dstGaussBlur->ptr + (y - 2u) * gaussConfig.width;
            const uint8_t* s_row1 = dstGaussBlur->ptr + (y - 1u) * gaussConfig.width;
            const uint8_t* s_row2 = dstGaussBlur->ptr + y * gaussConfig.width;

            uint32_t* sobelRow = sobelMapRing[(y - 1u) % 3];
            uint8_t* dirRow = sobelDirMapRing[(y - 1u) % 3];

            for (uint32_t x = cannyConfig.sobelStartX; x <= cannyConfig.sobelEndX; x++)
            {
                int32_t gx = (int32_t) s_row0[x + 1u] + ((int32_t) s_row1[x + 1u] << 1) + (int32_t) s_row2[x + 1u] - (int32_t) s_row0[x - 1u] - ((int32_t) s_row1[x - 1u] << 1) - (int32_t) s_row2[x - 1u];
                int32_t gy = (int32_t) s_row0[x - 1u] + ((int32_t) s_row0[x] << 1) + (int32_t) s_row0[x + 1u] - (int32_t) s_row2[x - 1u] - ((int32_t) s_row2[x] << 1) - (int32_t) s_row2[x + 1u];

                // 去除掉极其耗时的 sqrtf 运算
                uint32_t mag_sq = (uint32_t) (gx * gx) + (uint32_t) (gy * gy);
                sobelRow[x] = mag_sq;

                // 完全消除浮点除法，只用整数比较判定4大区面方向
                int32_t ax = (gx >= 0) ? gx : -gx;
                int32_t ay = (gy >= 0) ? gy : -gy;
                int32_t ay256 = ay << 8;

                if (ay256 <= ax * 106)
                {
                    dirRow[x] = 0;  // 水平梯度主导（纵向边缘），沿水平方向抑制
                }
                else if (ay256 >= ax * 618)
                {
                    dirRow[x] = 2;  // 垂直梯度主导（横向边缘），沿垂直方向抑制
                }
                else if ((gx ^ gy) >= 0)
                {
                    dirRow[x] = 1;  // 45度梯度
                }
                else
                {
                    dirRow[x] = 3;  // 135度梯度
                }
            }
        }

        // ================== 第3阶段: 非极大值抑制 ==================
        if ((cannyConfig.nmsStartX <= cannyConfig.nmsEndX) &&
            (cannyConfig.nmsStartY <= cannyConfig.nmsEndY) &&
            (y >= (cannyConfig.nmsStartY + 2u)) &&
            ((y - 2u) <= cannyConfig.nmsEndY))
        {
            const uint32_t* n_row0 = sobelMapRing[(y - 3u) % 3];
            const uint32_t* n_row1 = sobelMapRing[(y - 2u) % 3];
            const uint32_t* n_row2 = sobelMapRing[(y - 1u) % 3];
            const uint8_t* dirRow = sobelDirMapRing[(y - 2u) % 3];

            uint8_t* final_dstRow = dst->ptr + (y - 2u) * gaussConfig.width + cannyConfig.nmsStartX;

            for (uint32_t x = cannyConfig.nmsStartX; x <= cannyConfig.nmsEndX; x++)
            {
                uint32_t edge0, edge1;
                uint32_t magnitude = n_row1[x];
                uint8_t dir = dirRow[x];

                if (dir == 0)
                {
                    edge0 = n_row1[x - 1u];
                    edge1 = n_row1[x + 1u];
                }
                else if (dir == 2)
                {
                    edge0 = n_row0[x];
                    edge1 = n_row2[x];
                }
                else if (dir == 1)
                {
                    // gx, gy 同号 → 梯度方向 ↗ (亮度梯度指向右上) → NMS 比较 ↗ 与 ↙
                    edge0 = n_row0[x + 1u];
                    edge1 = n_row2[x - 1u];
                }
                else
                {
                    // gx, gy 异号 → 梯度方向 ↘ (亮度梯度指向右下) → NMS 比较 ↘ 与 ↖
                    edge0 = n_row0[x - 1u];
                    edge1 = n_row2[x + 1u];
                }

                if ((magnitude > edge0) && (magnitude >= edge1))
                {
                    if (magnitude >= cannyConfig.thresholdHighSq)
                    {
                        *final_dstRow = WHITE;  // 确信强边缘
                        if (queueTail < UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE)
                        {
                            cannyEdgeQueue[queueTail++] = (uint16_t) ((y - 2u) * gaussConfig.width + x);
                        }
                    }
                    else if (magnitude >= cannyConfig.thresholdLowSq)
                    {
                        *final_dstRow = 127;  // 先标记为弱边缘，用于第四阶段追踪，避免大数组分配
                    }
                }

                final_dstRow++;
            }
        }
    }

    // ================== 第4阶段: 滞后门限追踪(连边) ==================
    while (queueHead < queueTail)
    {
        uint32_t index = cannyEdgeQueue[queueHead++];

        for (uint8_t i = 0; i < 8; i++)
        {
            int32_t trackIndex = (int32_t) index + cannyConfig.trackOffsets[i];

            if (trackIndex >= 0 && trackIndex < (int32_t) cannyConfig.pixelCount)
            {
                if (dst->ptr[trackIndex] == 127)
                {
                    dst->ptr[trackIndex] = WHITE;  // 连通升级为强边缘

                    // 防溢出保护
                    if (queueTail < UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE)
                    {
                        cannyEdgeQueue[queueTail++] = (uint16_t) trackIndex;
                    }
                }
            }
        }
    }

    // ================== 收尾: 清理死路 ==================
    uint32_t totalPixels = gaussConfig.width * gaussConfig.height;
    for (uint32_t i = 0; i < totalPixels; i++)
    {
        if (dst->ptr[i] == 127) dst->ptr[i] = BLACK;  // 无法与强边缘连通被消除
    }
}
