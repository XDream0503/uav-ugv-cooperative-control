/*
 * om_connected.c - [3] 连通域检测
 *
 * 四邻域 / 八邻域 Two-Pass 连通域标记
 */

#include "om_internal.h"

// ---- typedef ----

typedef struct
{
    uint8_t background;
    u8Image* data;
    u8Image* show;
    float areaTopMin;
    float areaTopMax;
    float kMin;
    float kMax;
    uint16_t xRange[2];
    uint16_t yRange[2];
} connectedAreaConfigStruct;

// ---- 内部变量 ----

static connectedAreaConfigStruct connectedAreaConfig;
static uint16_t g_labMap[UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE];
static uint16_t g_labelEquivalence[UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE];
static SBEA g_tempBea[OM_MAX_OBJECTS];

// ---- 外部函数实现 ----

void twoPassConnectedAreaInit(uint8_t background, u8Image* src, u8Image* sho, float areaMinLow, float areaMaxLow, float areaMinHigh, float areaMaxHigh, float leftDeadZone, float rightDeadZone, float topDeadZone, float bottomDeadZone)
{
    connectedAreaConfig.background = background;
    connectedAreaConfig.data = src;
    connectedAreaConfig.show = sho;
    connectedAreaConfig.areaTopMax = areaMaxHigh;
    connectedAreaConfig.areaTopMin = areaMinHigh;
    connectedAreaConfig.xRange[0] = (uint16_t) (leftDeadZone * src->xLen);
    connectedAreaConfig.xRange[1] = (uint16_t) ((1.0f - rightDeadZone) * src->xLen);
    connectedAreaConfig.yRange[0] = (uint16_t) (topDeadZone * src->yLen);
    connectedAreaConfig.yRange[1] = (uint16_t) ((1.0f - bottomDeadZone) * src->yLen);
    connectedAreaConfig.kMin = (areaMinLow - areaMinHigh) / ((float) connectedAreaConfig.yRange[1] - (float) connectedAreaConfig.yRange[0]);
    connectedAreaConfig.kMax = (areaMaxLow - areaMaxHigh) / ((float) connectedAreaConfig.yRange[1] - (float) connectedAreaConfig.yRange[0]);
}

inline void twoPassFourConnectedAreaProcess(BEAINF* obj)
{
    // first pass
    if (connectedAreaConfig.data->size > UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE) return;
    uint16_t lab = 0;

    // 清零全局数组
    memset(g_labMap, 0, connectedAreaConfig.data->size * sizeof(uint16_t));
    memset(g_labelEquivalence, 0, UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE * sizeof(uint16_t));

    for (uint16_t i = 0; i < connectedAreaConfig.data->size; i++)
    {
        if (lab >= UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE) continue;

        if (connectedAreaConfig.data->ptr[i] == connectedAreaConfig.background)
        {
            g_labMap[i] = 0;  // 背景像素标记为0
            continue;
        }

        uint16_t left = (i % connectedAreaConfig.data->xLen == 0) ? 0 : g_labMap[i - 1];
        uint16_t up = (i < connectedAreaConfig.data->xLen) ? 0 : g_labMap[i - connectedAreaConfig.data->xLen];

        if (!left && !up)
        {
            g_labMap[i] = ++lab;  // 新标签
            g_labelEquivalence[lab] = lab;
        }
        else if (left && !up) g_labMap[i] = left;  // 使用左边标签
        else if (!left && up) g_labMap[i] = up;    // 使用上边标签
        else
        {
            // 两个标签合并
            uint16_t minLabel = (left < up) ? left : up;
            uint16_t maxLabel = (left < up) ? up : left;
            g_labMap[i] = minLabel;
            if (minLabel < g_labelEquivalence[maxLabel]) g_labelEquivalence[maxLabel] = minLabel;
        }
    }

    // second pass
    // 清零全局临时BEA数组
    memset(g_tempBea, 0, 101 * sizeof(SBEA));
    uint16_t tempBeaCount = 0;

    // 路径压缩优化标签等价表
    for (uint16_t i = 1; i <= lab; i++)
    {
        uint16_t root = i;
        while (root != g_labelEquivalence[root]) root = g_labelEquivalence[root];
        g_labelEquivalence[i] = root;
    }

    for (uint16_t i = 0; i < connectedAreaConfig.data->size; i++)
    {
        uint16_t curr_label = g_labMap[i];

        if (!curr_label) continue;

        // 使用优化后的等价表直接查找
        curr_label = g_labelEquivalence[curr_label];

        if (curr_label > 100) continue;  // 防止数组越界

        tempBeaCount = (curr_label > tempBeaCount) ? curr_label : tempBeaCount;

        g_tempBea[curr_label - 1].beaX += (i % connectedAreaConfig.data->xLen);
        g_tempBea[curr_label - 1].beaY += (i / connectedAreaConfig.data->xLen);
        g_tempBea[curr_label - 1].beaArea++;
    }

    // filter pass
    memcpy(connectedAreaConfig.show->ptr, connectedAreaConfig.data->ptr, connectedAreaConfig.data->size * sizeof(uint8_t));
    obj->beaCount = 0;          // 重置计数器
    obj->selectedIndex = 100;   // 100表示未选中任何区域
    float minDistance = -1.0f;  // 使用-1表示未初始化

    for (uint16_t i = 0; i < tempBeaCount; i++)
    {
        // 跳过空区域
        if (g_tempBea[i].beaArea == 0 || obj->beaCount >= 100) continue;

        // 计算质心
        g_tempBea[i].beaX = (uint32_t) ((float) g_tempBea[i].beaX / (float) g_tempBea[i].beaArea);
        g_tempBea[i].beaY = (uint32_t) ((float) g_tempBea[i].beaY / (float) g_tempBea[i].beaArea);

        // 检查面积和位置约束
        if (g_tempBea[i].beaX < connectedAreaConfig.xRange[0] || g_tempBea[i].beaX >= connectedAreaConfig.xRange[1] ||
            g_tempBea[i].beaY < connectedAreaConfig.yRange[0] || g_tempBea[i].beaY >= connectedAreaConfig.yRange[1] ||
            g_tempBea[i].beaArea > (uint16_t) (connectedAreaConfig.areaTopMax + connectedAreaConfig.kMax * (float) (g_tempBea[i].beaY - connectedAreaConfig.yRange[0])) || g_tempBea[i].beaArea < (uint16_t) (connectedAreaConfig.areaTopMin + connectedAreaConfig.kMin * (float) (g_tempBea[i].beaY - connectedAreaConfig.yRange[0])))
            continue;

        // 将有效信标添加到结果数组
        obj->sbea[obj->beaCount].beaX = g_tempBea[i].beaX;
        obj->sbea[obj->beaCount].beaY = g_tempBea[i].beaY;
        obj->sbea[obj->beaCount].beaArea = g_tempBea[i].beaArea;

        // 选择逻辑：分两种情况处理
        if (obj->lastFrameBeaExist)
        {
            // 上帧有灯：选择距离上帧选中的灯距离最近的信标
            float distance = sqrtf(powf((float) obj->sbea[obj->beaCount].beaX - (float) obj->lastFrameSelectedBeaXY[0], 2) +
                                   powf((float) obj->sbea[obj->beaCount].beaY - (float) obj->lastFrameSelectedBeaXY[1], 2));

            if (minDistance < 0.0f || distance < minDistance)
            {
                obj->selectedIndex = obj->beaCount;
                minDistance = distance;
            }
        }
        // 上帧无灯：选择面积最大的信标
        else if (obj->selectedIndex == 100 || obj->sbea[obj->beaCount].beaArea > obj->sbea[obj->selectedIndex].beaArea) obj->selectedIndex = obj->beaCount;

        // 标记水平线
        for (uint16_t x = 0; x < connectedAreaConfig.data->xLen; x++) connectedAreaConfig.show->ptr[obj->sbea[obj->beaCount].beaY * connectedAreaConfig.data->xLen + x] = cReverse(connectedAreaConfig.background);

        // 标记垂直线
        for (uint16_t y = 0; y < connectedAreaConfig.data->yLen; y++) connectedAreaConfig.show->ptr[y * connectedAreaConfig.data->xLen + obj->sbea[obj->beaCount].beaX] = cReverse(connectedAreaConfig.background);

        obj->beaCount++;
    }

    if (obj->beaCount)
    {
        obj->lastFrameBeaExist = 1;  // 标记当前帧有有效区域
        obj->lastFrameSelectedBeaXY[0] = obj->sbea[obj->selectedIndex].beaX;
        obj->lastFrameSelectedBeaXY[1] = obj->sbea[obj->selectedIndex].beaY;
    }
    else obj->lastFrameBeaExist = 0;
}

inline void twoPassEightConnectedAreaProcess(BEAINF* obj)
{
    // first pass
    if (connectedAreaConfig.data->size > UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE) return;
    uint16_t lab = 0;

    // 清零全局数组
    memset(g_labMap, 0, connectedAreaConfig.data->size * sizeof(uint16_t));
    memset(g_labelEquivalence, 0, UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE * sizeof(uint16_t));
    for (uint16_t i = 0; i < connectedAreaConfig.data->size; i++)
    {
        if (lab >= UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE) continue;

        if (connectedAreaConfig.data->ptr[i] == connectedAreaConfig.background)
        {
            g_labMap[i] = 0;  // 背景像素标记为0
            continue;
        }

        // 收集所有标签
        uint16_t labels[4];
        labels[0] = (i % connectedAreaConfig.data->xLen == 0) ? 0 : g_labMap[i - 1];
        labels[1] = (i % connectedAreaConfig.data->xLen == 0 || i < connectedAreaConfig.data->xLen) ? 0 : g_labMap[i - connectedAreaConfig.data->xLen - 1];
        labels[2] = (i < connectedAreaConfig.data->xLen) ? 0 : g_labMap[i - connectedAreaConfig.data->xLen];
        labels[3] = (i % connectedAreaConfig.data->xLen == connectedAreaConfig.data->xLen - 1 || i < connectedAreaConfig.data->xLen) ? 0 : g_labMap[i - connectedAreaConfig.data->xLen + 1];
        uint16_t validLabels[4] = {0};
        uint8_t validCount = 0;

        for (uint16_t k = 0; k < 4; k++)
            if (labels[k] != 0) validLabels[validCount++] = labels[k];

        if (!validCount)
        {
            g_labMap[i] = ++lab;  // 新标签
            g_labelEquivalence[lab] = lab;
        }
        else if (validCount == 1) g_labMap[i] = validLabels[0];
        else
        {
            // 找到最小标签
            uint16_t minLabel = validLabels[0];
            for (uint16_t k = 1; k < validCount; k++) minLabel = (validLabels[k] < minLabel) ? validLabels[k] : minLabel;

            // 使用最小标签
            g_labMap[i] = minLabel;

            // 将所有其他标签指向最小标签
            for (uint16_t k = 0; k < validCount; k++)
                if (minLabel < g_labelEquivalence[validLabels[k]]) g_labelEquivalence[validLabels[k]] = minLabel;
        }
    }

    // second pass
    // 清零全局临时BEA数组（复用同一个全局数组）
    memset(g_tempBea, 0, 101 * sizeof(SBEA));
    uint16_t tempBeaCount = 0;

    // 路径压缩优化标签等价表
    for (uint16_t i = 1; i <= lab; i++)
    {
        uint16_t root = i;
        while (root != g_labelEquivalence[root]) root = g_labelEquivalence[root];
        g_labelEquivalence[i] = root;
    }

    for (uint16_t i = 0; i < connectedAreaConfig.data->size; i++)
    {
        uint16_t curr_label = g_labMap[i];

        if (!curr_label) continue;

        // 使用优化后的等价表直接查找
        curr_label = g_labelEquivalence[curr_label];

        if (curr_label > 100) continue;  // 防止数组越界

        tempBeaCount = (curr_label > tempBeaCount) ? curr_label : tempBeaCount;

        g_tempBea[curr_label - 1].beaX += (i % connectedAreaConfig.data->xLen);
        g_tempBea[curr_label - 1].beaY += (i / connectedAreaConfig.data->xLen);
        g_tempBea[curr_label - 1].beaArea++;
    }

    //  filter pass
    memcpy(connectedAreaConfig.show->ptr, connectedAreaConfig.data->ptr, connectedAreaConfig.data->size * sizeof(uint8_t));
    obj->beaCount = 0;          // 重置计数器
    obj->selectedIndex = 100;   // 100表示未选中任何区域
    float minDistance = -1.0f;  // 使用-1表示未初始化

    for (uint16_t i = 0; i < tempBeaCount; i++)
    {
        // 跳过空区域
        if (g_tempBea[i].beaArea == 0 || obj->beaCount >= 100) continue;

        // 计算质心
        g_tempBea[i].beaX = (uint32_t) ((float) g_tempBea[i].beaX / (float) g_tempBea[i].beaArea);
        g_tempBea[i].beaY = (uint32_t) ((float) g_tempBea[i].beaY / (float) g_tempBea[i].beaArea);

        // 检查面积和位置约束
        if (g_tempBea[i].beaX < connectedAreaConfig.xRange[0] || g_tempBea[i].beaX >= connectedAreaConfig.xRange[1] ||
            g_tempBea[i].beaY < connectedAreaConfig.yRange[0] || g_tempBea[i].beaY >= connectedAreaConfig.yRange[1] ||
            g_tempBea[i].beaArea > (uint16_t) (connectedAreaConfig.areaTopMax + connectedAreaConfig.kMax * (float) (g_tempBea[i].beaY - connectedAreaConfig.yRange[0])) || g_tempBea[i].beaArea < (uint16_t) (connectedAreaConfig.areaTopMin + connectedAreaConfig.kMin * (float) (g_tempBea[i].beaY - connectedAreaConfig.yRange[0])))
            continue;

        // 将有效信标添加到结果数组
        obj->sbea[obj->beaCount].beaX = g_tempBea[i].beaX;
        obj->sbea[obj->beaCount].beaY = g_tempBea[i].beaY;
        obj->sbea[obj->beaCount].beaArea = g_tempBea[i].beaArea;

        // 选择逻辑：分两种情况处理
        if (obj->lastFrameBeaExist)
        {
            // 上帧有灯：选择距离上帧选中的灯距离最近的信标
            float distance = sqrtf(powf((float) obj->sbea[obj->beaCount].beaX - (float) obj->lastFrameSelectedBeaXY[0], 2) +
                                   powf((float) obj->sbea[obj->beaCount].beaY - (float) obj->lastFrameSelectedBeaXY[1], 2));

            if (minDistance < 0.0f || distance < minDistance)
            {
                obj->selectedIndex = obj->beaCount;
                minDistance = distance;
            }
        }
        // 上帧无灯：选择面积最大的信标
        else if (obj->selectedIndex == 100 || obj->sbea[obj->beaCount].beaArea > obj->sbea[obj->selectedIndex].beaArea) obj->selectedIndex = obj->beaCount;

        // 标记水平线
        for (uint16_t x = 0; x < connectedAreaConfig.data->xLen; x++) connectedAreaConfig.show->ptr[obj->sbea[obj->beaCount].beaY * connectedAreaConfig.data->xLen + x] = cReverse(connectedAreaConfig.background);

        // 标记垂直线
        for (uint16_t y = 0; y < connectedAreaConfig.data->yLen; y++) connectedAreaConfig.show->ptr[y * connectedAreaConfig.data->xLen + obj->sbea[obj->beaCount].beaX] = cReverse(connectedAreaConfig.background);

        obj->beaCount++;
    }

    if (obj->beaCount)
    {
        obj->lastFrameBeaExist = 1;  // 标记当前帧有有效区域
        obj->lastFrameSelectedBeaXY[0] = obj->sbea[obj->selectedIndex].beaX;
        obj->lastFrameSelectedBeaXY[1] = obj->sbea[obj->selectedIndex].beaY;
    }
    else obj->lastFrameBeaExist = 0;
}
