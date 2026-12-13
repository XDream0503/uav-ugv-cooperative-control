/*
 * om_beacon.c - [6] 信标检测 (Beacon Detection)
 *
 * 基于Canny边缘 + 简化BFS, 检测多个红外信标 (闭合椭圆/圆形轮廓)
 * 判据: 闭合性 + 尺寸 + 偏心率上限 + 内部亮度
 * 本文件拥有 legacy/CC 信标检测共用的 BFS 缓冲，旧 Contour 跟踪器已删除。
 */

#include "om_internal.h"

uint32_t inContourMap[UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE];
uint16_t contourGeneration = 0u;
const int8_t contourDx[8] = {0, 1, 1, 1, 0, -1, -1, -1};
const int8_t contourDy[8] = {-1, -1, 0, 1, 1, 1, 0, -1};
uint32_t contourQueue[UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE];

// ---- typedef ----

typedef struct
{
    uint16_t sizeMax;
    uint16_t sizeMin;
    float eccMaxRatioK;     // 预计算: ((eccMax-1)/(eccMax+1))^2, 用于无sqrt偏心率比较
    uint8_t brightnessMin;  // 内部亮度下限
    uint16_t maxEndpoints;  // 允许的最大端点数 (信标边缘常有断裂)
} BEACON_DATA_CONFIG;

// ---- 内部变量 ----

static BEACON_DATA_CONFIG beaconDataConfig;

// ---- 内部函数声明 ----

static inline uint16_t beaconBFS(const u8Image* edgeSrc, uint16_t startX, uint16_t startY, uint32_t genTag, BEACON_DATA_STRUCT* beacon, float* outMxx, float* outMyy, float* outMxy);

// ---- 外部函数实现 ----

void beaconDetectInit(uint16_t sizeMin, uint16_t sizeMax, float eccMax, uint8_t brightnessMin, uint16_t maxEndpoints)
{
    beaconDataConfig.sizeMin = sizeMin;
    beaconDataConfig.sizeMax = sizeMax;
    // 预计算偏心率阈值的平方比值, 运行时只需一次乘法+比较
    float k = (eccMax - 1.0f) / (eccMax + 1.0f);
    beaconDataConfig.eccMaxRatioK = k * k;
    beaconDataConfig.brightnessMin = brightnessMin;
    beaconDataConfig.maxEndpoints = maxEndpoints;
}

uint16_t beaconDetect(const u8Image* edgeSrc, const u8Image* graySrc, BEACON_DETECTOR_STRUCT* obj)
{
    if (edgeSrc->size > UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE) return 0;

    // generation 替代 memset (与 contourDetect 共享基础设施)
    contourGeneration++;
    if (contourGeneration == 0)
    {
        memset(inContourMap, 0, sizeof(inContourMap));
        contourGeneration = 1;
    }
    uint32_t genBase = (uint32_t) contourGeneration << 16;

    uint16_t beaconCount = 0;
    uint32_t tagCounter = 0;

    for (uint32_t y = 0; y < edgeSrc->yLen && beaconCount < (OM_MAX_OBJECTS - 1u); y++)
    {
        uint32_t rowOff = y * edgeSrc->xLen;
        for (uint32_t x = 0; x < edgeSrc->xLen && beaconCount < 100; x++)
        {
            uint32_t i = rowOff + x;
            if (edgeSrc->ptr[i] != WHITE || (inContourMap[i] >> 16) == contourGeneration) continue;

            tagCounter++;
            if (tagCounter > 0xFFFFu) goto beaconDone;

            uint32_t genTag = genBase | (uint32_t) tagCounter;

            float curMxx, curMyy, curMxy;
            uint16_t ep = beaconBFS(edgeSrc, (uint16_t) x, (uint16_t) y, genTag,
                                    &obj->beaconData[beaconCount], &curMxx, &curMyy, &curMxy);

            // 闭合轮廓过滤 (信标边缘断裂容忍)
            if (ep > beaconDataConfig.maxEndpoints) continue;

            // 尺寸过滤
            uint16_t sz = obj->beaconData[beaconCount].contourSize;
            if (sz < beaconDataConfig.sizeMin || sz > beaconDataConfig.sizeMax) continue;

            // 偏心率上限过滤: 拒绝过度拉伸的非信标轮廓
            // eigMax/eigMin > eccMax  <=>  diff^2 > sum^2 * ((eccMax-1)/(eccMax+1))^2
            float eigSum = curMxx + curMyy;
            float eigDiff2 = (curMxx - curMyy) * (curMxx - curMyy) + 4.0f * curMxy * curMxy;
            if (eigSum > 0.0f)
            {
                float bound = eigSum * eigSum * beaconDataConfig.eccMaxRatioK;
                if (eigDiff2 > bound) continue;
            }

            // 质心亮度检查: 填充椭圆的质心必在填充区域内, 单像素即可判定
            uint16_t cx = obj->beaconData[beaconCount].centerX;
            uint16_t cy = obj->beaconData[beaconCount].centerY;
            uint8_t centroidBrightness = graySrc->ptr[(uint32_t) cy * graySrc->xLen + (uint32_t) cx];
            obj->beaconData[beaconCount].brightness = centroidBrightness;
            if (centroidBrightness < beaconDataConfig.brightnessMin) continue;

            beaconCount++;
        }
    }

beaconDone:
    obj->beaconCount = beaconCount;
    for (uint16_t i = beaconCount; i < OM_MAX_OBJECTS; i++) obj->beaconData[i].contourSize = 0;
    return beaconCount;
}

// ---- 内部函数实现 ----

// 简化BFS: 仅计算二阶矩 (无三阶矩/朝向), 返回端点数
static inline uint16_t beaconBFS(const u8Image* obj, uint16_t startX, uint16_t startY, uint32_t genTag, BEACON_DATA_STRUCT* beacon, float* outMxx, float* outMyy, float* outMxy)
{
    uint32_t width = obj->xLen;
    uint32_t height = obj->yLen;

    beacon->contourSize = 0;
    beacon->centerX = 0;
    beacon->centerY = 0;
    beacon->brightness = 0;

    uint16_t head = 0;
    uint16_t tail = 0;

    inContourMap[startY * width + startX] = genTag;
    contourQueue[tail++] = ((uint32_t) startY << 16) | (uint32_t) startX;

    uint32_t sumX = 0;
    uint32_t sumY = 0;
    uint32_t sumXX = 0;
    uint32_t sumYY = 0;
    uint32_t sumXY = 0;
    uint16_t totalCount = 0;
    uint16_t endpointCount = 0;
    uint8_t abandon = 0;

    while (head < tail)
    {
        uint16_t cx = (uint16_t) (contourQueue[head] & 0xFFFFu);
        uint16_t cy = (uint16_t) (contourQueue[head] >> 16);
        head++;

        totalCount++;

        if (!abandon)
        {
            sumX += cx;
            sumY += cy;
            sumXX += (uint32_t) cx * cx;
            sumYY += (uint32_t) cy * cy;
            sumXY += (uint32_t) cx * cy;
        }

        uint8_t whiteNeighborCount = 0;

        for (uint8_t i = 0; i < 8; i++)
        {
            int32_t nx = (int32_t) cx + contourDx[i];
            int32_t ny = (int32_t) cy + contourDy[i];

            if (nx < 0 || (uint32_t) nx >= width || ny < 0 || (uint32_t) ny >= height) continue;

            uint16_t nIdx = (uint16_t) ((uint32_t) ny * width + (uint32_t) nx);

            if (obj->ptr[nIdx] == WHITE)
            {
                whiteNeighborCount++;

                if ((inContourMap[nIdx] >> 16) != contourGeneration)
                {
                    inContourMap[nIdx] = genTag;
                    if (tail < UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE)
                        contourQueue[tail++] = ((uint32_t) ny << 16) | (uint32_t) nx;
                }
            }
        }

        if (!abandon && whiteNeighborCount < 2) endpointCount++;

        if (!abandon && (totalCount > beaconDataConfig.sizeMax || endpointCount > beaconDataConfig.maxEndpoints)) abandon = 1;
    }

    /* abandon 时置 0：让调用方尺寸过滤 (sz < sizeMin) 直接拒绝本应丢弃的轮廓 */
    beacon->contourSize = abandon ? 0u : totalCount;

    if (totalCount > 0 && !abandon)
    {
        float fN = (float) totalCount;
        float meanX = (float) sumX / fN;
        float meanY = (float) sumY / fN;
        beacon->centerX = (uint16_t) (sumX / totalCount);
        beacon->centerY = (uint16_t) (sumY / totalCount);

        *outMxx = (float) sumXX / fN - meanX * meanX;
        *outMyy = (float) sumYY / fN - meanY * meanY;
        *outMxy = (float) sumXY / fN - meanX * meanY;
    }
    else
    {
        *outMxx = 0.0f;
        *outMyy = 0.0f;
        *outMxy = 0.0f;
    }

    return endpointCount;
}
