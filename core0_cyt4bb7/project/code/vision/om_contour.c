/*
 * om_contour.c - [5] 轮廓提取
 *
 * 8邻域BFS闭合轮廓检测、Hu矩特征匹配与几何特征
 * 本文件同时对外暴露 om_beacon.c 共用的BFS基础设施 (inContourMap 等)
 */

#include "om_internal.h"
#include "om_tracking_internal.h"

// ---- define ----

#define CONTOUR_ECC_MIN (1.5f)
#define CONTOUR_ECC_MAX (6.0f) /* 偏心率上限: ^ 笔画粗 ecc<=4, 细长开放曲线 ecc>=20 */
/* CONTOUR_HU_TOPK 已废弃: 现对所有候选全量计算 Hu, 不做 Top-K 预筛 */
#define CONTOUR_USE_FAST_LOG (1u)
#define CONTOUR_RAY_FAR_START_RATIO (0.28f)
#define CONTOUR_RAY_FAR_END_RATIO (0.96f)
#define CONTOUR_RAY_CONE_RATIO (0.24f)
#define CONTOUR_RAY_CONE_MIN (1.5f)
#define CONTOUR_RAY_RADIUS_SPLIT (24.0f)
#define CONTOUR_RAY_HIT_WEIGHT (2.0f)
#define CONTOUR_RAY_NEAR_WEIGHT (0.08f)
#define CONTOUR_RAY_OFF_PENALTY (0.05f)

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
static float contourOrientBuf[OM_MAX_OBJECTS];     /* 朝向: ^尖端几何射线定向 (-PI ~ PI) */
static float contourOrientConfBuf[OM_MAX_OBJECTS]; /* ^尖端几何射线定向置信度 */

/* 朝向跳变保护运行时阈值，初值取 openMorph_config.h 宏 */
static float omOrientJumpMax = OM_ORIENTATION_JUMP_MAX;
static float omOrientRecoverRad = OM_ORIENTATION_RECOVER_RAD;
static uint8_t omOrientConfirmFrames = OM_ORIENTATION_CONFIRM_FRAMES;

/* Hu 选择策略: candidate 与最佳 Hu 距离差 < CONTOUR_HU_TIE_THRESHOLD 时
 * 使用位置距离 tiebreak; 收紧则更依赖 Hu */
#define CONTOUR_HU_TIE_THRESHOLD 1.0f

// ---- 内部函数声明 ----

static inline uint16_t eightNeighborhoodIterativeCall(const u8Image* obj, uint16_t startX, uint16_t startY, uint32_t genTag, CONTOUR_DATA_STRUCT* contour, float* outMxx, float* outMyy, float* outMxy, float* outM30, float* outM03, float* outM21, float* outM12, float* outOrientation, float* outOrientConfidence);
static float contourComputeRayBalanceOrientation(const u8Image* obj, uint32_t genTag, const uint32_t* queue, uint16_t count, float meanX, float meanY, float mxx, float myy, float mxy, float* outConfidence);
static float contourRayBalanceSideScore(const u8Image* obj, uint32_t genTag, const uint32_t* queue, uint16_t count, float meanX, float meanY, float axisC, float axisS, uint8_t positiveSide, float extent, float coneWidth, uint8_t rayRadius);
static uint8_t contourRayHasTaggedPixel(const u8Image* obj, uint32_t genTag, int32_t rx, int32_t ry, uint8_t radius);
static int32_t contourRoundToInt(float v);
static void computeHuMoments(float mxx, float myy, float mxy, float m30, float m03, float m21, float m12, uint16_t n, float hu[7]);
static float contourHuDistanceByIndex(const CONTOUR_DETECTOR_STRUCT* obj, uint16_t contourIdx);
static float huMatchDistance(const float huA[7], const float huB[7]);
static inline float fastLogPositive(float x);
static uint32_t contourCandidateReferenceDistSq(const CONTOUR_DETECTOR_STRUCT* obj, uint16_t contourIdx);
static void contourHandleLostSample(CONTOUR_DETECTOR_STRUCT* obj, uint8_t resetOrientProtect);

/* 跟踪建立后优先保持上一目标连续性；搜索态才回退到固定图像中心。 */
static uint32_t contourCandidateReferenceDistSq(const CONTOUR_DETECTOR_STRUCT* obj, uint16_t contourIdx)
{
    if (obj->lastValidSize == 0u || obj->trackingState == OM_TRACK_SEARCHING)
    {
        return contourDistSqBuf[contourIdx];
    }

    int32_t dx = (int32_t) obj->contourData[contourIdx].centerX - (int32_t) obj->lastValidCenterX;
    int32_t dy = (int32_t) obj->contourData[contourIdx].centerY - (int32_t) obj->lastValidCenterY;
    return (uint32_t) (dx * dx + dy * dy);
}

static void contourHandleLostSample(CONTOUR_DETECTOR_STRUCT* obj, uint8_t resetOrientProtect)
{
    obj->lockFrameCount = 0u;
    obj->lostFrameCount = (obj->lostFrameCount < 255u) ? obj->lostFrameCount + 1u : 255u;
    if (resetOrientProtect)
    {
        obj->orientProtectState = OM_ORIENT_NORMAL;
        obj->orientSpikeFrameCount = 0u;
    }
    omTrackingResetVelocity(obj);
    obj->orientAcquireFrameCount = 0u;
    obj->orientRejectFrameCount = (obj->orientRejectFrameCount < 255u) ? obj->orientRejectFrameCount + 1u : 255u;
    if (obj->orientRejectFrameCount >= ((omOrientConfirmFrames == 0u) ? 1u : omOrientConfirmFrames))
    {
        obj->orientBaselineValid = 0u;
    }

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

    obj->orientation = obj->orientBaselineValid ? obj->orientFilter.filteredValue : 0.0f;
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
    contourDataConfig.huLostThreshold = 0.0f;
}

void contourDetectSetSizeRange(uint16_t sizeMin, uint16_t sizeMax)
{
    contourDataConfig.sizeMin = sizeMin;
    contourDataConfig.sizeMax = sizeMax;
}

void contourDetectSetBrightnessMax(uint8_t brightnessMax)
{
    contourDataConfig.brightnessMax = brightnessMax;
}

void contourDetectSetOrientProtect(float jumpMax, float recoverRad, uint8_t confirmFrames)
{
    omOrientJumpMax = jumpMax;
    omOrientRecoverRad = recoverRad;
    omOrientConfirmFrames = confirmFrames;
}

uint8_t contourDetectOrientationJumpAllowed(float deltaRad)
{
    return (deltaRad <= omOrientJumpMax) ? 1u : 0u;
}

void contourDetectSetTemplate(const float* huMoments, float huLostThreshold)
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
    contourDataConfig.huLostThreshold = huLostThreshold;
}

uint16_t contourDetect(const u8Image* src, const u8Image* graySrc, float sampleDtS, CONTOUR_DETECTOR_STRUCT* obj)
{
    if (src->size > UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE)
    {
        obj->contourCount = 0;
        obj->selectedIndex = 0;
        obj->targetLost = 1;
        obj->orientation = 0.0f;
        obj->orientationConfidence = 0.0f;
        omTrackingResetVelocity(obj);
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
    obj->orientationConfidence = 0.0f; /* 每帧起底 0: 无候选/目标本体丢失时保持 0 */
    obj->targetLost = 1;

    /* huEnabled 仅以模板是否就绪为准 */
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
            uint16_t endpointCount = eightNeighborhoodIterativeCall(src, (uint16_t) x, (uint16_t) y, genTag, &obj->contourData[contourCount], &curMxx, &curMyy, &curMxy, &curM30, &curM03, &curM21, &curM12, &contourOrientBuf[contourCount], &contourOrientConfBuf[contourCount]);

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

            // 非 Hu 模式下按当前选择参考 early-stop；跟踪态靠近上一目标，搜索态靠近画面中心。
            if (!huEnabled && contourDataConfig.earlyStopRadius > 0
                && contourCandidateReferenceDistSq(obj, contourCount - 1u) <= contourDataConfig.earlyStopRadiusSq)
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
                    uint32_t referenceDist = contourCandidateReferenceDistSq(obj, k);
                    if (referenceDist < bestTieDist)
                    {
                        bestTieDist = referenceDist;
                        obj->selectedIndex = (uint8_t) k;
                    }
                }
            }
        }
        else if (!huEnabled)
        {
            // 纯距离选择
            uint32_t bestDist = contourCandidateReferenceDistSq(obj, 0u);
            obj->selectedIndex = 0;
            for (uint16_t k = 1; k < contourCount; k++)
            {
                uint32_t referenceDist = contourCandidateReferenceDistSq(obj, k);
                if (referenceDist < bestDist)
                {
                    bestDist = referenceDist;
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

        /* 选中轮廓朝向: BFS 末尾用 ^ 几何特征定向, 无跨帧状态 */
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
        float selOrientConf = contourOrientConfBuf[obj->selectedIndex];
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
        if (detected)
        {
            obj->orientationConfidence = selOrientConf;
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

            // 主轴方向(PCA)实时跟随；低置信只拒绝朝向样本, 不影响目标位置有效性。
            // 小目标仍按上一帧对齐 180 度, 不冻结主轴角。
            float finalOrient = selOrient;
            if (obj->trackingState >= OM_TRACK_ACQUIRING && obj->orientBaselineValid)
            {
                if (selSize < OM_ORIENTATION_MIN_SIZE)
                {
                    float diff = selOrient - obj->lastValidOrientation;
                    diff = wrapToPi(diff);
                    // selOrient 与上一帧反向(尖端选反) -> 翻转 180 度对齐, 主轴角仍随实时
                    if (diff > HALF_PI)
                        finalOrient = selOrient - PI;
                    else if (diff < -HALF_PI)
                        finalOrient = selOrient + PI;
                    finalOrient = wrapToPi(finalOrient);
                }
            }

            // 朝向跳变保护 (逻辑同 ToF 定高跳变保护): 几何对齐后再判定 finalOrient
            // 相对上一基线的圆周跳变。仅 ACQUIRING/LOCKED 且已有可信基线时生效。
            // acceptSample=0 时拒绝当前朝向样本: 位置目标仍有效, 朝向沿用上一滤波值。
            uint8_t acceptSample = 1u;
            uint8_t hasOrientBaseline = obj->orientBaselineValid ? 1u : 0u;
            if (selOrientConf < OM_RAY_BALANCE_CONFIDENCE_MIN)
            {
                acceptSample = 0u;
            }

            if (acceptSample && obj->trackingState >= OM_TRACK_ACQUIRING && hasOrientBaseline)
            {
                float dOri = finalOrient - obj->lastValidOrientation;
                dOri = wrapToPi(dOri);
                if (dOri < 0.0f) dOri = -dOri;

                if (obj->orientProtectState == OM_ORIENT_NORMAL)
                {
                    if (dOri > omOrientJumpMax)
                    {
                        // 异常突跳 -> 挂起, 拒绝该样本
                        obj->orientProtectState = OM_ORIENT_SUSPENDED;
                        obj->orientSpikeFrameCount = 0u;
                        acceptSample = 0u;
                    }
                }
                else /* OM_ORIENT_SUSPENDED */
                {
                    if (dOri > omOrientJumpMax)
                    {
                        // 持续异常: 计数清零, 继续沿用基线
                        obj->orientSpikeFrameCount = 0u;
                        acceptSample = 0u;
                    }
                    else if (dOri < omOrientRecoverRad)
                    {
                        // 窄带恢复: 接受当前朝向
                        obj->orientProtectState = OM_ORIENT_NORMAL;
                    }
                    else
                    {
                        // 介于二者之间: 累计确认帧, 达阈值后接受新基线
                        obj->orientSpikeFrameCount = (obj->orientSpikeFrameCount < 255u) ? obj->orientSpikeFrameCount + 1u : 255u;
                        if (obj->orientSpikeFrameCount >= omOrientConfirmFrames)
                        {
                            obj->orientProtectState = OM_ORIENT_NORMAL;
                            obj->orientSpikeFrameCount = 0u;
                        }
                        else
                        {
                            acceptSample = 0u;
                        }
                    }
                }

            }

            if (!acceptSample)
            {
                /* 朝向质量不足只冻结朝向基线; 目标质心/速度仍按本帧更新。 */
                omTrackingUpdateVelocity(obj, (float) selCx, (float) selCy, sampleDtS);

                obj->lastValidCenterX = selCx;
                obj->lastValidCenterY = selCy;
                obj->lastValidSize = selSize;
                obj->orientAcquireFrameCount = 0u;
                obj->orientRejectFrameCount = (obj->orientRejectFrameCount < 255u) ? obj->orientRejectFrameCount + 1u : 255u;
                if (obj->orientRejectFrameCount >= ((omOrientConfirmFrames == 0u) ? 1u : omOrientConfirmFrames))
                {
                    obj->orientBaselineValid = 0u;
                }

                if (obj->trackingState == OM_TRACK_LOCKED)
                {
                    omTrackingLowPass(&obj->centerXFilter, (float) selCx, OM_POSITION_ALPHA);
                    omTrackingLowPass(&obj->centerYFilter, (float) selCy, OM_POSITION_ALPHA);
                }
                else
                {
                    lowPassFilterReset(&obj->centerXFilter, (float) selCx);
                    lowPassFilterReset(&obj->centerYFilter, (float) selCy);
                }

                obj->orientation = obj->orientBaselineValid ? obj->orientFilter.filteredValue : 0.0f;
            }
            else
            {
                /* 先用本帧原始整数质心更新速度；位置发布与速度低通相互独立。 */
                omTrackingUpdateVelocity(obj, (float) selCx, (float) selCy, sampleDtS);
                uint8_t hadOrientBaseline = obj->orientBaselineValid ? 1u : 0u;
                uint8_t baselineConfirmFrames = (omOrientConfirmFrames == 0u) ? 1u : omOrientConfirmFrames;

                obj->lastValidCenterX = selCx;
                obj->lastValidCenterY = selCy;
                obj->lastValidOrientation = finalOrient;
                obj->lastValidSize = selSize;
                obj->orientRejectFrameCount = 0u;
                if (hadOrientBaseline)
                {
                    obj->orientAcquireFrameCount = 0u;
                }
                else
                {
                    obj->orientAcquireFrameCount = (obj->orientAcquireFrameCount < 255u) ? obj->orientAcquireFrameCount + 1u : 255u;
                    if (obj->orientAcquireFrameCount >= baselineConfirmFrames)
                    {
                        obj->orientBaselineValid = 1u;
                        obj->orientAcquireFrameCount = 0u;
                    }
                }

                // 低通滤波 (仅 LOCKED 态), 系数由 OM_*_ALPHA 宏调节
                if (obj->trackingState == OM_TRACK_LOCKED && hadOrientBaseline)
                {
                    omTrackingLowPass(&obj->centerXFilter, (float) selCx, OM_POSITION_ALPHA);
                    omTrackingLowPass(&obj->centerYFilter, (float) selCy, OM_POSITION_ALPHA);
                    omTrackingAngleLowPass(&obj->orientFilter, finalOrient, OM_ORIENTATION_ALPHA);
                }
                else
                {
                    // 非 LOCKED 态直接跟随, 锚定滤波器状态防止入锁瞬间突跳
                    lowPassFilterReset(&obj->centerXFilter, (float) selCx);
                    lowPassFilterReset(&obj->centerYFilter, (float) selCy);
                    lowPassFilterReset(&obj->orientFilter, finalOrient);
                }

                obj->orientation = obj->orientBaselineValid ? obj->orientFilter.filteredValue : 0.0f;
            }
        }
        else
        {
            contourHandleLostSample(obj, 1u);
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
#include "om_contour_geometry_impl.h"
