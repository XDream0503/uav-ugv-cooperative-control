/*
 * om_contour.c - [5] 轮廓提取
 *
 * 8邻域BFS闭合轮廓检测、Hu矩特征匹配与几何特征
 * 本文件同时对外暴露 om_beacon.c 共用的BFS基础设施 (inContourMap 等)
 */

#include "om_internal.h"

// ---- define ----

#define CONTOUR_ECC_MIN      (1.5f)
#define CONTOUR_ECC_MAX      (6.0f) /* 偏心率上限: ^ 笔画粗 ecc<=4, 细长开放曲线 ecc>=20 */
/* CONTOUR_HU_TOPK 已废弃: 现对所有候选全量计算 Hu, 不做 Top-K 预筛 */
#define CONTOUR_USE_FAST_LOG (1u)

// ---- typedef ----

typedef struct
{
    uint16_t sizeMax;
    uint16_t sizeMin;

    uint16_t visionCenterX;  // 视觉中心 X
    uint16_t visionCenterY;  // 视觉中心 Y

    uint16_t roiRadius;        // ROI 检测半径 (0=全图)
    uint16_t earlyStopRadius;  // 质心距视觉中心 <= 此值时立即停止
    uint32_t earlyStopRadiusSq;

    uint8_t centroidFeature;  // 0: 质心在内 1: 质心在外

    uint8_t huTemplateReady;  // Hu模板是否有效: 1=已设置, 0=未设置

    float huTemplate[7];    // 目标形状Hu矩模板
    float shapeWeight;      // 形状匹配权重 (0=纯距离, >0启用Hu矩匹配)
    float huLostThreshold;  // 目标丢失Hu距离阈值 (选中轮廓Hu距离>阈值 → targetLost)
    uint8_t brightnessMax;  // 质心亮度允许上限 (255=禁用, ^笔画位于暗背景上)
} CONTOUR_DATA_CONFIG;

// ============================================================================
//  共用 BFS 基础设施 (om_beacon.c 通过 extern 复用)
// ============================================================================

uint32_t inContourMap[UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE];
uint16_t contourGeneration = 0;
const int8_t contourDx[8] = {0, 1, 1, 1, 0, -1, -1, -1};
const int8_t contourDy[8] = {-1, -1, 0, 1, 1, 1, 0, -1};
uint32_t contourQueue[UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE];

// ---- 内部数据 ----

static CONTOUR_DATA_CONFIG contourDataConfig;

// ---- 轮廓选择缓冲区 (内存换性能: 全帧候选对应Hu特征) ----
static float contourHuBuf[OM_MAX_OBJECTS];         // 每条轮廓的Hu加权匹配距离
static uint32_t contourDistSqBuf[OM_MAX_OBJECTS];  // 每条轮廓质心距视觉中心的距离平方
static float contourMomBuf[OM_MAX_OBJECTS * 7];    // 每条轮廓的中心矩 [mxx,myy,mxy,m30,m03,m21,m12]
static float contourOrientBuf[OM_MAX_OBJECTS];     /* 朝向: 主轴方向 + 三阶矩符号定向 (-PI ~ PI) */
static float contourM3ConfBuf[OM_MAX_OBJECTS];     /* 三阶矩定向置信度 */

/* Hu 选择策略: candidate 与最佳 Hu 距离差 < CONTOUR_HU_TIE_THRESHOLD 时
 * 使用位置距离 tiebreak; 收紧则更依赖 Hu */
#define CONTOUR_HU_TIE_THRESHOLD 1.0f

// ---- 内部函数声明 ----

static inline uint16_t eightNeighborhoodIterativeCall(const u8Image* obj, uint16_t startX, uint16_t startY, uint32_t genTag, CONTOUR_DATA_STRUCT* contour, float* outMxx, float* outMyy, float* outMxy, float* outM30, float* outM03, float* outM21, float* outM12, float* outOrientation, float* outM3Confidence);
static void computeHuMoments(float mxx, float myy, float mxy, float m30, float m03, float m21, float m12, uint16_t n, float hu[7]);
static float contourHuDistanceByIndex(const CONTOUR_DETECTOR_STRUCT* obj, uint16_t contourIdx);
static float huMatchDistance(const float huA[7], const float huB[7]);
static inline float fastLogPositive(float x);

/* ---- 跟踪滤波: 复用通用 lowPassFilter 模块, 系数由 OM_*_ALPHA 宏调节 ---- */

// 标量一阶低通 (位置): 每拍刷新 alpha 后喂给通用 IIR
static void contourLowPass(LowPassFilterData* f, float sample, float alpha)
{
    f->alpha = alpha;
    lowPassFilter(f, sample);
}

// 角度域一阶低通 (朝向): 解卷绕喂给通用 IIR, 再卷绕回 [-PI, PI]
static void contourAngleLowPass(LowPassFilterData* f, float sample, float alpha)
{
    f->alpha = alpha;
    if (f->firstFlag == 1u)
    {
        lowPassFilterReset(f, sample);
        return;
    }
    float diff = sample - f->lastOutput;
    while (diff > PI) diff -= TWO_PI;
    while (diff < -PI) diff += TWO_PI;
    lowPassFilter(f, f->lastOutput + diff);
    float out = f->filteredValue;
    while (out > PI) out -= TWO_PI;
    while (out < -PI) out += TWO_PI;
    f->filteredValue = out;
    f->lastOutput = out;
}

// ---- 外部函数实现 ----

void contourDetectInit(uint16_t sizeMin, uint16_t sizeMax, uint8_t centroidFeature, uint16_t visionCenterX, uint16_t visionCenterY, uint16_t roiRadius, uint16_t earlyStopRadius, uint8_t brightnessMax)
{
    contourDataConfig.sizeMin = sizeMin;
    contourDataConfig.sizeMax = sizeMax;
    contourDataConfig.centroidFeature = centroidFeature;
    contourDataConfig.visionCenterX = visionCenterX;
    contourDataConfig.visionCenterY = visionCenterY;
    contourDataConfig.roiRadius = roiRadius;
    contourDataConfig.earlyStopRadius = earlyStopRadius;
    contourDataConfig.brightnessMax = brightnessMax;
    contourDataConfig.earlyStopRadiusSq = (uint32_t) earlyStopRadius * earlyStopRadius;
    contourDataConfig.huTemplateReady = 0u;
    contourDataConfig.shapeWeight = 0.0f;
    contourDataConfig.huLostThreshold = 0.0f;
}

void contourDetectSetSizeRange(uint16_t sizeMin, uint16_t sizeMax)
{
    contourDataConfig.sizeMin = sizeMin;
    contourDataConfig.sizeMax = sizeMax;
}

void contourDetectSetTemplate(const float* huMoments, float shapeWeight, float huLostThreshold)
{
    if (NULL == huMoments)
    {
        for (uint8_t i = 0; i < 7; i++) contourDataConfig.huTemplate[i] = 0.0f;
        contourDataConfig.huTemplateReady = 0u;
    }
    else
    {
        for (uint8_t i = 0; i < 7; i++) contourDataConfig.huTemplate[i] = huMoments[i];
        contourDataConfig.huTemplateReady = 1u;
    }
    contourDataConfig.shapeWeight = shapeWeight;
    contourDataConfig.huLostThreshold = huLostThreshold;
}

uint16_t contourDetect(const u8Image* src, const u8Image* graySrc, CONTOUR_DETECTOR_STRUCT* obj)
{
    if (src->size > UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE)
    {
        obj->contourCount = 0;
        obj->selectedIndex = 0;
        obj->targetLost = 1;
        obj->orientation = 0.0f;
        return 0;
    }

    // generation 替代 memset: 每帧自增, 匹配当前 generation 才视为已访问
    contourGeneration++;
    if (contourGeneration == 0)
    {
        memset(inContourMap, 0, sizeof(inContourMap));
        contourGeneration = 1;
    }
    uint32_t genBase = (uint32_t) contourGeneration << 16;

    uint16_t contourCount = 0;
    uint32_t tagCounter = 0;
    obj->selectedIndex = 0;
    obj->orientation = 0.0f;
    obj->targetLost = 1;

    /* huEnabled 仅以模板是否就绪为准 (shapeWeight 保留作为变量, 但不再参与打分) */
    uint8_t huEnabled = (contourDataConfig.huTemplateReady) ? 1u : 0u;

    // ROI 边界
    uint32_t roiStartX = 0, roiStartY = 0;
    uint32_t roiEndX = src->xLen - 1, roiEndY = src->yLen - 1;
    if (contourDataConfig.roiRadius > 0)
    {
        int32_t rs = (int32_t) contourDataConfig.visionCenterX - (int32_t) contourDataConfig.roiRadius;
        int32_t re = (int32_t) contourDataConfig.visionCenterX + (int32_t) contourDataConfig.roiRadius;
        int32_t ts = (int32_t) contourDataConfig.visionCenterY - (int32_t) contourDataConfig.roiRadius;
        int32_t te = (int32_t) contourDataConfig.visionCenterY + (int32_t) contourDataConfig.roiRadius;
        roiStartX = (rs < 0) ? 0 : (uint32_t) rs;
        roiStartY = (ts < 0) ? 0 : (uint32_t) ts;
        roiEndX = ((uint32_t) re >= src->xLen) ? src->xLen - 1 : (uint32_t) re;
        roiEndY = ((uint32_t) te >= src->yLen) ? src->yLen - 1 : (uint32_t) te;
    }

    // ========== 第一阶段: 扫描全部轮廓并收集特征 ==========
    for (uint32_t y = roiStartY; y <= roiEndY && contourCount < OM_MAX_OBJECTS - 1; y++)
    {
        uint32_t rowOff = y * src->xLen;
        for (uint32_t x = roiStartX; x <= roiEndX && contourCount < OM_MAX_OBJECTS - 1; x++)
        {
            uint32_t i = rowOff + x;
            if (src->ptr[i] != WHITE || (inContourMap[i] >> 16) == contourGeneration) continue;

            tagCounter++;
            if (tagCounter > 0xFFFFu) goto phaseTwoSelect;

            uint32_t genTag = genBase | (uint32_t) tagCounter;

            float curMxx = 0.0f, curMyy = 0.0f, curMxy = 0.0f;
            float curM30 = 0.0f, curM03 = 0.0f, curM21 = 0.0f, curM12 = 0.0f;
            uint16_t endpointCount = eightNeighborhoodIterativeCall(src, (uint16_t) x, (uint16_t) y, genTag, &obj->contourData[contourCount], &curMxx, &curMyy, &curMxy, &curM30, &curM03, &curM21, &curM12, &contourOrientBuf[contourCount], &contourM3ConfBuf[contourCount]);

            /* 闭合判定收紧: 真闭环=0 端点, ^=2 端点; 其余开放噪声曲线一律弃 */
            if (endpointCount != 0u && endpointCount != 2u) continue;

            /* BFS 内 abandon (触边/超尺寸/超端点) 时 contourSize 已被置 0, 下方 sizeMin 检查会拒绝 */

            // 尺寸过滤
            uint16_t sz = obj->contourData[contourCount].contourSize;
            if (sz < contourDataConfig.sizeMin || sz > contourDataConfig.sizeMax) continue;

            // ^形状几何预筛: 偏心率检查 (^主轴比/次轴比 在[1.5, 6])
            float eigSum = curMxx + curMyy;
            float eigDiff2 = (curMxx - curMyy) * (curMxx - curMyy) + 4.0f * curMxy * curMxy;
            if (eigSum > 0.0f && eigDiff2 > 0.0f)
            {
                // 免sqrt偏心率判定:
                // eigMax/eigMin < r  <=>  diff^2 < sum^2 * ((r-1)/(r+1))^2
                // eigMax/eigMin > r  <=>  diff^2 > sum^2 * ((r-1)/(r+1))^2
                const float ratioKMin = (CONTOUR_ECC_MIN - 1.0f) / (CONTOUR_ECC_MIN + 1.0f);
                const float ratioKMax = (CONTOUR_ECC_MAX - 1.0f) / (CONTOUR_ECC_MAX + 1.0f);
                float boundMin = eigSum * ratioKMin;
                float boundMax = eigSum * ratioKMax;
                if (eigDiff2 < boundMin * boundMin) continue;
                if (eigDiff2 > boundMax * boundMax) continue;
            }

            // 质心亮度上限过滤: ^笔画必处于暗背景上, 中心过亮必非^
            if (contourDataConfig.brightnessMax < 255)
            {
                uint16_t ccx = obj->contourData[contourCount].centerX;
                uint16_t ccy = obj->contourData[contourCount].centerY;
                uint8_t centroidBright = graySrc->ptr[(uint32_t) ccy * graySrc->xLen + (uint32_t) ccx];
                if (centroidBright > contourDataConfig.brightnessMax) continue;
            }

            // 质心内外特征 (射线法: 由质心向右发射水平射线, 统计与本轮廓边缘的交点奇偶)
            if (contourDataConfig.centroidFeature <= 1)
            {
                uint16_t crossings = 0;
                uint8_t prevEdge = 0;
                for (uint16_t cx = obj->contourData[contourCount].centerX + 1; cx < src->xLen; cx++)
                {
                    uint16_t idx = (uint16_t) (obj->contourData[contourCount].centerY * src->xLen + cx);
                    uint8_t isEdge = ((inContourMap[idx] & 0xFFFFu) == tagCounter && (inContourMap[idx] >> 16) == contourGeneration) ? 1u : 0u;
                    if (isEdge && !prevEdge) crossings++;
                    prevEdge = isEdge;
                }
                uint8_t centroidInside = crossings & 1u;
                if (contourDataConfig.centroidFeature == 0 && !centroidInside) continue;
                if (contourDataConfig.centroidFeature == 1 && centroidInside) continue;
            }

            // 存储距离平方
            int32_t dx = (int32_t) obj->contourData[contourCount].centerX - (int32_t) contourDataConfig.visionCenterX;
            int32_t dy = (int32_t) obj->contourData[contourCount].centerY - (int32_t) contourDataConfig.visionCenterY;
            contourDistSqBuf[contourCount] = (uint32_t) (dx * dx + dy * dy);

            // 存储中心矩 (第二阶段成败选择需要)
            uint32_t mBase = (uint32_t) contourCount * 7u;
            contourMomBuf[mBase] = curMxx;
            contourMomBuf[mBase + 1] = curMyy;
            contourMomBuf[mBase + 2] = curMxy;
            contourMomBuf[mBase + 3] = curM30;
            contourMomBuf[mBase + 4] = curM03;
            contourMomBuf[mBase + 5] = curM21;
            contourMomBuf[mBase + 6] = curM12;

            // Hu距离在第二阶段进入Top-K候选后才算, 第一阶段仅收集几何特征
            obj->contourData[contourCount].huDistance = 0.0f;

            contourCount++;

            // 非Hu模式下 earlyStop (Hu模式需收集全部轮廓, 不能早停)
            if (!huEnabled && contourDataConfig.earlyStopRadius > 0 && contourDistSqBuf[contourCount - 1] <= contourDataConfig.earlyStopRadiusSq)
                goto phaseTwoSelect;
        }
    }

phaseTwoSelect:
    obj->contourCount = contourCount;

    // ========== 第二阶段: 在已收集轮廓中选出最佳轮廓 ==========
    if (contourCount > 0)
    {
        if (huEnabled && contourCount > 1)
        {
            // Hu-first: 对所有候选计算 Hu 距离, 不做 Top-K 预筛
            float huMin = 3.402823466e+38f;
            for (uint16_t k = 0; k < contourCount; k++)
            {
                float dHu = contourHuDistanceByIndex(obj, k);
                contourHuBuf[k] = dHu;
                obj->contourData[k].huDistance = dHu;
                if (dHu < huMin) huMin = dHu;
            }

            /* Hu 优先选择: 最小 Hu; 同 Hu 带内 (差 < TIE_THRESHOLD) 按位置 tiebreak */
            uint32_t bestTieDist = 0xFFFFFFFFu;
            for (uint16_t k = 0; k < contourCount; k++)
            {
                if ((contourHuBuf[k] - huMin) < CONTOUR_HU_TIE_THRESHOLD)
                {
                    if (contourDistSqBuf[k] < bestTieDist)
                    {
                        bestTieDist = contourDistSqBuf[k];
                        obj->selectedIndex = (uint8_t) k;
                    }
                }
            }
        }
        else if (!huEnabled)
        {
            // 纯距离选择
            uint32_t bestDist = contourDistSqBuf[0];
            obj->selectedIndex = 0;
            for (uint16_t k = 1; k < contourCount; k++)
            {
                if (contourDistSqBuf[k] < bestDist)
                {
                    bestDist = contourDistSqBuf[k];
                    obj->selectedIndex = (uint8_t) k;
                }
            }
        }
        // contourCount==1 时 selectedIndex 已为 0

        // 目标丢失判定: Hu距离超阈值 → 形状不匹配模板
        if (huEnabled && contourDataConfig.huLostThreshold > 0.0f)
        {
            float selHu = contourHuDistanceByIndex(obj, obj->selectedIndex);
            contourHuBuf[obj->selectedIndex] = selHu;
            obj->contourData[obj->selectedIndex].huDistance = selHu;
            obj->targetLost = (selHu > contourDataConfig.huLostThreshold) ? 1u : 0u;
        }
        else
        {
            obj->targetLost = 0;
        }

        /* 选中轮廓朝向: BFS 末尾用三阶矩符号定向, 无跨帧状态 */
        obj->orientation = contourOrientBuf[obj->selectedIndex];
    }

    // 清空后段未使用位置
    for (uint16_t i = contourCount; i < OM_MAX_OBJECTS; i++) obj->contourData[i].contourSize = 0;

    // ========== 跟踪状态机 ==========
    {
        uint8_t detected = (obj->targetLost == 0u && contourCount > 0u) ? 1u : 0u;
        uint16_t selCx = obj->contourData[obj->selectedIndex].centerX;
        uint16_t selCy = obj->contourData[obj->selectedIndex].centerY;
        float selOrient = contourOrientBuf[obj->selectedIndex];
        float selM3Conf = contourM3ConfBuf[obj->selectedIndex];
        uint16_t selSize = obj->contourData[obj->selectedIndex].contourSize;

        // 画幅边缘接触检测: 质心过于靠近边缘视为丢失
        if (detected)
        {
            if (selCx <= OM_BORDER_MARGIN || selCx >= (src->xLen - 1u - OM_BORDER_MARGIN) ||
                selCy <= OM_BORDER_MARGIN || selCy >= (src->yLen - 1u - OM_BORDER_MARGIN))
            {
                detected = 0u;
                obj->targetLost = 1u;
            }
        }

        // 写入当前帧 m3Confidence
        obj->m3Confidence = detected ? selM3Conf : 0.0f;

        if (detected)
        {
            obj->lostFrameCount = 0u;
            obj->lockFrameCount = (obj->lockFrameCount < 255u) ? obj->lockFrameCount + 1u : 255u;

            switch (obj->trackingState)
            {
                case OM_TRACK_SEARCHING:
                    if (obj->lockFrameCount >= OM_LOCK_THRESHOLD)
                        obj->trackingState = OM_TRACK_ACQUIRING;
                    break;
                case OM_TRACK_ACQUIRING:
                    if (obj->lockFrameCount >= (OM_LOCK_THRESHOLD + OM_LOCK_CONFIRM))
                        obj->trackingState = OM_TRACK_LOCKED;
                    break;
                case OM_TRACK_LOCKED:
                    break;
                case OM_TRACK_LOST_HOLDING:
                    obj->trackingState = OM_TRACK_LOCKED;
                    break;
                default:
                    obj->trackingState = OM_TRACK_SEARCHING;
                    break;
            }

            // 朝向鲁棒性: 主轴方向(PCA, 二阶矩决定)始终实时跟随; 三阶矩符号弱(尖端
            // 不可信)时仅把尖端对齐上一帧消除 180 度乱跳, 不冻结主轴角。
            // 旧实现低置信度时整体沿用 lastValidOrientation, 而实测 m3Conf<=0.001 恒
            // 低于阈值 -> 每帧冻结 + 回写自锁, 导致旋转时朝向锁死在首帧。
            float finalOrient = selOrient;
            if (obj->trackingState >= OM_TRACK_ACQUIRING && obj->lastValidSize > 0u)
            {
                if (selSize < OM_ORIENTATION_MIN_SIZE || selM3Conf < OM_M3_CONFIDENCE_MIN)
                {
                    float diff = selOrient - obj->lastValidOrientation;
                    while (diff > PI) diff -= TWO_PI;
                    while (diff < -PI) diff += TWO_PI;
                    // selOrient 与上一帧反向(尖端选反) -> 翻转 180 度对齐, 主轴角仍随实时
                    if (diff > HALF_PI)
                        finalOrient = selOrient - PI;
                    else if (diff < -HALF_PI)
                        finalOrient = selOrient + PI;
                    while (finalOrient > PI) finalOrient -= TWO_PI;
                    while (finalOrient < -PI) finalOrient += TWO_PI;
                }
                // selM3Conf 足够: 信任 selOrient (含实时尖端定向), 不干预
            }

            // 更新 lastValid
            obj->lastValidCenterX = selCx;
            obj->lastValidCenterY = selCy;
            obj->lastValidOrientation = finalOrient;
            obj->lastValidHuDistance = obj->contourData[obj->selectedIndex].huDistance;
            obj->lastValidSize = selSize;

            // 低通滤波 (仅 LOCKED 态), 系数由 OM_*_ALPHA 宏调节
            if (obj->trackingState == OM_TRACK_LOCKED)
            {
                contourLowPass(&obj->centerXFilter, (float)selCx, OM_POSITION_ALPHA);
                contourLowPass(&obj->centerYFilter, (float)selCy, OM_POSITION_ALPHA);
                contourAngleLowPass(&obj->orientFilter, finalOrient, OM_ORIENTATION_ALPHA);
            }
            else
            {
                // 非 LOCKED 态直接跟随, 锚定滤波器状态防止入锁瞬间突跳
                lowPassFilterReset(&obj->centerXFilter, (float)selCx);
                lowPassFilterReset(&obj->centerYFilter, (float)selCy);
                lowPassFilterReset(&obj->orientFilter, finalOrient);
            }

            obj->orientation = obj->orientFilter.filteredValue;
        }
        else
        {
            // 目标丢失
            obj->lockFrameCount = 0u;
            obj->lostFrameCount = (obj->lostFrameCount < 255u) ? obj->lostFrameCount + 1u : 255u;

            switch (obj->trackingState)
            {
                case OM_TRACK_SEARCHING:
                    break;
                case OM_TRACK_ACQUIRING:
                    obj->trackingState = OM_TRACK_SEARCHING;
                    break;
                case OM_TRACK_LOCKED:
                    if (obj->lostFrameCount >= OM_LOST_THRESHOLD)
                        obj->trackingState = OM_TRACK_LOST_HOLDING;
                    break;
                case OM_TRACK_LOST_HOLDING:
                    if (obj->lostFrameCount >= OM_LOST_TIMEOUT)
                        obj->trackingState = OM_TRACK_SEARCHING;
                    break;
                default:
                    obj->trackingState = OM_TRACK_SEARCHING;
                    break;
            }

            // 保持 lastValid 不覆盖, 输出滤波值不变
            if (obj->lastValidSize > 0u)
                obj->orientation = obj->orientFilter.filteredValue;
            else
                obj->orientation = 0.0f;
        }
    }

    return contourCount;
}

// ---- 提取 Hu 实现 ----

uint8_t contourExtractHuMoments(const CONTOUR_DETECTOR_STRUCT* obj, uint8_t contourIndex, float huOut[7])
{
    if (obj == NULL || huOut == NULL) return 0u;
    if (contourIndex >= obj->contourCount || obj->contourData[contourIndex].contourSize == 0) return 0u;
    uint32_t mBase = (uint32_t) contourIndex * 7u;
    computeHuMoments(contourMomBuf[mBase], contourMomBuf[mBase + 1], contourMomBuf[mBase + 2],
        contourMomBuf[mBase + 3], contourMomBuf[mBase + 4], contourMomBuf[mBase + 5], contourMomBuf[mBase + 6],
        obj->contourData[contourIndex].contourSize, huOut);
    return 1u;
}

// ---- 内部函数实现 ----

// 8邻域BFS: 统计连通区域大小、质心、二阶矩、三阶矩及端点数; 返回端点数
static inline uint16_t eightNeighborhoodIterativeCall(const u8Image* obj, uint16_t startX, uint16_t startY, uint32_t genTag, CONTOUR_DATA_STRUCT* contour, float* outMxx, float* outMyy, float* outMxy, float* outM30, float* outM03, float* outM21, float* outM12, float* outOrientation, float* outM3Confidence)
{
    uint32_t width = obj->xLen;
    uint32_t height = obj->yLen;

    contour->contourSize = 0;
    contour->centerX = 0;
    contour->centerY = 0;

    uint16_t head = 0;
    uint16_t tail = 0;

    // 起点入队并标记 (packed: high16=y, low16=x)
    inContourMap[startY * width + startX] = genTag;
    contourQueue[tail++] = ((uint32_t) startY << 16) | (uint32_t) startX;

    uint32_t sumX = 0;
    uint32_t sumY = 0;
    uint32_t sumXX = 0;
    uint32_t sumYY = 0;
    uint32_t sumXY = 0;
    uint64_t sumXXX = 0;
    uint64_t sumYYY = 0;
    uint64_t sumXXY = 0;
    uint64_t sumXYY = 0;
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
            uint32_t cxx = (uint32_t) cx * cx;
            uint32_t cyy = (uint32_t) cy * cy;
            sumXX += cxx;
            sumYY += cyy;
            sumXY += (uint32_t) cx * cy;
            sumXXX += (uint64_t) cxx * cx;
            sumYYY += (uint64_t) cyy * cy;
            sumXXY += (uint64_t) cxx * cy;
            sumXYY += (uint64_t) cx * cyy;
        }

        // 统计原图中当前像素的白色8邻域数量 (用于端点检测)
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

                // 未访问的白色像素入队
                if ((inContourMap[nIdx] >> 16) != contourGeneration)
                {
                    inContourMap[nIdx] = genTag;
                    if (tail < UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE)
                        contourQueue[tail++] = ((uint32_t) ny << 16) | (uint32_t) nx;
                }
            }
        }

        // Canny后边缘上端点像素白色邻居数 < 2
        if (!abandon && whiteNeighborCount < 2) endpointCount++;

        /* 触图像边界即 abandon: 边缘截断的开放曲线刚好有 2 个端点会冒充闭合 ^ */
        if (!abandon && (cx == 0u || cy == 0u || (uint32_t) cx == width - 1u || (uint32_t) cy == height - 1u)) abandon = 1;

        if (!abandon && (totalCount > contourDataConfig.sizeMax || endpointCount > 2)) abandon = 1;
    }

    /* abandon 时 contourSize 置 0, 让 caller 的 sizeMin 检查直接拒绝该轮廓 */
    contour->contourSize = abandon ? 0u : totalCount;

    if (totalCount > 0 && !abandon)
    {
        float fN = (float) totalCount;
        float meanX = (float) sumX / fN;
        float meanY = (float) sumY / fN;
        contour->centerX = (uint16_t) (sumX / totalCount);
        contour->centerY = (uint16_t) (sumY / totalCount);

        *outMxx = (float) sumXX / fN - meanX * meanX;
        *outMyy = (float) sumYY / fN - meanY * meanY;
        *outMxy = (float) sumXY / fN - meanX * meanY;

        // 计算中心矩
        *outM30 = (float) sumXXX / fN - 3.0f * meanX * (float) sumXX / fN + 2.0f * meanX * meanX * meanX;
        *outM03 = (float) sumYYY / fN - 3.0f * meanY * (float) sumYY / fN + 2.0f * meanY * meanY * meanY;
        *outM21 = (float) sumXXY / fN - 2.0f * meanX * (float) sumXY / fN - meanY * (float) sumXX / fN + 2.0f * meanX * meanX * meanY;
        *outM12 = (float) sumXYY / fN - 2.0f * meanY * (float) sumXY / fN - meanX * (float) sumYY / fN + 2.0f * meanX * meanY * meanY;

        /* ^ 尖端朝向: 主轴方向 + 三阶矩符号定向
         * theta = 0.5*atan2(2*mxy, mxx-myy) 是次轴; 主轴 axis = theta + PI/2
         * 沿主轴投影的三阶矩 m3Axis 符号指向长尾 (^ 尖端)
         * m3Axis = c^3*m30 + 3*c^2*s*m21 + 3*c*s^2*m12 + s^3*m03
         */
        float orientTheta = 0.5f * atan2f(2.0f * (*outMxy), (*outMxx) - (*outMyy));
        float orientAxis = orientTheta + HALF_PI;
        float c = cosf(orientAxis);
        float s = sinf(orientAxis);
        float c2 = c * c;
        float s2 = s * s;
        float m3Axis = c2 * c * (*outM30) + 3.0f * c2 * s * (*outM21) + 3.0f * c * s2 * (*outM12) + s2 * s * (*outM03);
        float eigSumLocal = (*outMxx) + (*outMyy);
        *outM3Confidence = (eigSumLocal > 1e-6f) ? (m3Axis * m3Axis) / (eigSumLocal * eigSumLocal * eigSumLocal + 1e-6f) : 0.0f;
        if (*outM3Confidence < 0.0f) *outM3Confidence = -(*outM3Confidence);
        float result = (m3Axis > 0.0f) ? orientAxis : (orientAxis + PI);
        while (result > PI) result -= TWO_PI;
        while (result < -PI) result += TWO_PI;
        *outOrientation = result;
    }
    else
    {
        *outMxx = 0.0f;
        *outMyy = 0.0f;
        *outMxy = 0.0f;
        *outM30 = 0.0f;
        *outM03 = 0.0f;
        *outM21 = 0.0f;
        *outM12 = 0.0f;
        *outOrientation = 0.0f;
        *outM3Confidence = 0.0f;
    }

    return endpointCount;
}

// 计算7个Hu不变矩 (输入为中心矩, n为像素数)
static void computeHuMoments(float mxx, float myy, float mxy, float m30, float m03, float m21, float m12, uint16_t n, float hu[7])
{
    float fN = (float) n;
    float sqrtN = sqrtf(fN);
    float invN = 1.0f / fN;
    float invN15 = invN / sqrtN;

    // 归一化中心矩
    float eta20 = mxx * invN;
    float eta02 = myy * invN;
    float eta11 = mxy * invN;
    float eta30 = m30 * invN15;
    float eta03 = m03 * invN15;
    float eta21 = m21 * invN15;
    float eta12 = m12 * invN15;

    // 7个Hu不变矩
    hu[0] = eta20 + eta02;
    hu[1] = (eta20 - eta02) * (eta20 - eta02) + 4.0f * eta11 * eta11;

    float t1 = eta30 - 3.0f * eta12;
    float t2 = 3.0f * eta21 - eta03;
    hu[2] = t1 * t1 + t2 * t2;

    float t3 = eta30 + eta12;
    float t4 = eta21 + eta03;
    hu[3] = t3 * t3 + t4 * t4;

    float t3sq = t3 * t3;
    float t4sq = t4 * t4;
    hu[4] = t1 * t3 * (t3sq - 3.0f * t4sq) + t2 * t4 * (3.0f * t3sq - t4sq);
    hu[5] = (eta20 - eta02) * (t3sq - t4sq) + 4.0f * eta11 * t3 * t4;
    hu[6] = t2 * t3 * (t3sq - 3.0f * t4sq) - t1 * t4 * (3.0f * t3sq - t4sq);
}

static float contourHuDistanceByIndex(const CONTOUR_DETECTOR_STRUCT* obj, uint16_t contourIdx)
{
    float hu[7];
    uint32_t mBase = (uint32_t) contourIdx * 7u;
    computeHuMoments(contourMomBuf[mBase], contourMomBuf[mBase + 1], contourMomBuf[mBase + 2],
        contourMomBuf[mBase + 3], contourMomBuf[mBase + 4], contourMomBuf[mBase + 5], contourMomBuf[mBase + 6],
        obj->contourData[contourIdx].contourSize, hu);
    return huMatchDistance(hu, contourDataConfig.huTemplate);
}

static inline float fastLogPositive(float x)
{
#if (CONTOUR_USE_FAST_LOG)
    union
    {
        float f;
        uint32_t u;
    } v;
    v.f = x;

    int32_t exp2 = (int32_t) ((v.u >> 23) & 0xFFu) - 127;
    uint32_t mant = (v.u & 0x7FFFFFu) | 0x3F800000u;  // 1.m
    union
    {
        float f;
        uint32_t u;
    } vm;
    vm.u = mant;
    float m = vm.f;

    float y = m - 1.0f;  // y in [0,1)
    // ln(1+y) 三阶截断
    float ln_m = y - 0.5f * y * y + (1.0f / 3.0f) * y * y * y;
    return ln_m + (float) exp2 * 0.69314718056f;
#else
    return logf(x);
#endif
}

// Hu矩加权匹配距离 (log空间加权L1, 低阶高权重, h6符号无意义)
static float huMatchDistance(const float huA[7], const float huB[7])
{
    float a0 = fabsf(huA[0]);
    if (a0 < 1e-12f) a0 = 1e-12f;
    float b0 = fabsf(huB[0]);
    if (b0 < 1e-12f) b0 = 1e-12f;
    float a1 = fabsf(huA[1]);
    if (a1 < 1e-12f) a1 = 1e-12f;
    float b1 = fabsf(huB[1]);
    if (b1 < 1e-12f) b1 = 1e-12f;
    float a2 = fabsf(huA[2]);
    if (a2 < 1e-12f) a2 = 1e-12f;
    float b2 = fabsf(huB[2]);
    if (b2 < 1e-12f) b2 = 1e-12f;
    float a3 = fabsf(huA[3]);
    if (a3 < 1e-12f) a3 = 1e-12f;
    float b3 = fabsf(huB[3]);
    if (b3 < 1e-12f) b3 = 1e-12f;
    float a4 = fabsf(huA[4]);
    if (a4 < 1e-12f) a4 = 1e-12f;
    float b4 = fabsf(huB[4]);
    if (b4 < 1e-12f) b4 = 1e-12f;
    float a5 = fabsf(huA[5]);
    if (a5 < 1e-12f) a5 = 1e-12f;
    float b5 = fabsf(huB[5]);
    if (b5 < 1e-12f) b5 = 1e-12f;

    float d0 = fastLogPositive(a0) - fastLogPositive(b0);
    float d1 = fastLogPositive(a1) - fastLogPositive(b1);
    float d2 = fastLogPositive(a2) - fastLogPositive(b2);
    float d3 = fastLogPositive(a3) - fastLogPositive(b3);
    float d4 = fastLogPositive(a4) - fastLogPositive(b4);
    float d5 = fastLogPositive(a5) - fastLogPositive(b5);

    float dist = 2.0f * fabsf(d0) + 2.0f * fabsf(d1) + 1.5f * fabsf(d2) + 1.5f * fabsf(d3) + 0.5f * fabsf(d4) + 0.5f * fabsf(d5);
    return dist;
}
