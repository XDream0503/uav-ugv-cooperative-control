/*
 * om_binarycc.c - BinaryCC ^ 灯板检测
 *
 * 双阈值二值化 + 八连通候选 + 矩/Hu/朝向筛选，输出兼容 CONTOUR_DETECTOR_STRUCT。
 */

#include "om_binarycc.h"

#include "om_internal.h"
#include "om_tracking_internal.h"

#define BINARYCC_HU_TIE_THRESHOLD (1.0f)
#define BINARYCC_BRIGHT_MIN_COUNT (12u)

typedef struct
{
    uint16_t area;
    uint16_t bboxMinX;
    uint16_t bboxMinY;
    uint16_t bboxMaxX;
    uint16_t bboxMaxY;
    float centroidX;
    float centroidY;
    float meanBrightness;
    float m20;
    float m02;
    float m11;
    float m30;
    float m03;
    float m21;
    float m12;
    float hu[7];
    float huDistance;
    float ecc;
    float fillRatio;
    float orientation;
    float orientationConfidence;
    uint8_t orientationEdgeClipped;
} BINARYCC_CANDIDATE_STRUCT;

static BINARYCC_CONFIG_STRUCT binaryCcConfig;
static uint8_t binaryCcTemplateReady = 0u;
static float binaryCcHuTemplate[7];
static BINARYCC_CANDIDATE_STRUCT binaryCcCandidates[OM_MAX_OBJECTS];
static uint8_t binaryCcCandidateCount = 0u;

static void binaryCcComputeHu(float area, float mu20, float mu02, float mu11, float mu30, float mu03, float mu21, float mu12, float hu[7]);
static float binaryCcHuDistance(const float hu[7], const float templ[7]);
static void binaryCcThreshold(const u8Image* graySrc, u8Image* maskDst);
static uint8_t binaryCcVisited(uint32_t index);
static void binaryCcMarkVisited(uint32_t index);
static uint8_t binaryCcScanComponent(const u8Image* graySrc, const u8Image* maskDst, uint32_t startIndex, BINARYCC_CANDIDATE_STRUCT* out);
static void binaryCcFinishCandidate(const u8Image* graySrc, uint32_t queueCount, BINARYCC_CANDIDATE_STRUCT* c,
    float originX, float originY,
    float sumX, float sumY, float sumX2, float sumY2, float sumXY, float sumX3, float sumY3,
    float sumX2Y, float sumXY2, float sumGray);
static float binaryCcComputeOrientation(const u8Image* graySrc, uint32_t queueCount, float cx, float cy,
    float covXX, float covYY, float covXY, float* outConfidence);
static uint8_t binaryCcComputeBrightCoreOrientation(const u8Image* graySrc, uint32_t queueCount, float* outOrientation, float* outConfidence);
static float binaryCcSideSpreadScore(const u8Image* graySrc, uint32_t queueCount, float cx, float cy,
    float axisC, float axisS, float sign, float extent, uint8_t brightMin);
static uint8_t binaryCcTouchesOrientationBorder(const u8Image* graySrc, const BINARYCC_CANDIDATE_STRUCT* c);
static uint32_t binaryCcReferenceDistSq(const CONTOUR_DETECTOR_STRUCT* obj, uint8_t idx);
static void binaryCcUpdateTracking(CONTOUR_DETECTOR_STRUCT* obj, uint8_t detected, float sampleDtS);
static void binaryCcHandleLost(CONTOUR_DETECTOR_STRUCT* obj);


void binaryCcInit(const BINARYCC_CONFIG_STRUCT* config)
{
    memset(&binaryCcConfig, 0, sizeof(binaryCcConfig));
    binaryCcCandidateCount = 0u;
    binaryCcTemplateReady = 0u;
    if (config != 0) binaryCcConfig = *config;
}

void binaryCcSetConfig(const BINARYCC_CONFIG_STRUCT* config)
{
    if (config != 0) binaryCcConfig = *config;
}

void binaryCcSetTemplate(const float hu[7], float huMax)
{
    if (hu == 0)
    {
        binaryCcTemplateReady = 0u;
        return;
    }
    for (uint8_t i = 0u; i < 7u; i++) binaryCcHuTemplate[i] = hu[i];
    binaryCcConfig.huMax = huMax;
    binaryCcTemplateReady = 1u;
}

uint16_t binaryCcDetect(const u8Image* graySrc, u8Image* maskDst, float sampleDtS, CONTOUR_DETECTOR_STRUCT* obj)
{
    if (obj == 0 || graySrc == 0 || maskDst == 0 || graySrc->ptr == 0 || maskDst->ptr == 0 ||
        graySrc->size > OM_BUFFER_SIZE || maskDst->size < graySrc->size)
    {
        if (obj != 0) binaryCcHandleLost(obj);
        return 0u;
    }

    binaryCcThreshold(graySrc, maskDst);
    binaryCcCandidateCount = 0u;
    obj->selectedIndex = 0u;
    obj->contourCount = 0u;
    obj->targetLost = 1u;

    contourGeneration++;
    if (contourGeneration == 0u)
    {
        memset(inContourMap, 0, graySrc->size * sizeof(inContourMap[0]));
        contourGeneration = 1u;
    }

    for (uint32_t i = 0u; i < graySrc->size; i++)
    {
        BINARYCC_CANDIDATE_STRUCT c;
        if (maskDst->ptr[i] != WHITE || binaryCcVisited(i)) continue;
        memset(&c, 0, sizeof(c));
        if (!binaryCcScanComponent(graySrc, maskDst, i, &c))
        {
            continue;
        }

        if (c.area < binaryCcConfig.areaMin)
        {
            continue;
        }
        if (binaryCcConfig.areaMax > 0u && c.area > binaryCcConfig.areaMax)
        {
            continue;
        }
        if (binaryCcConfig.brightnessMin > 0u && c.meanBrightness < (float) binaryCcConfig.brightnessMin)
        {
            continue;
        }
        if (binaryCcConfig.eccMax > 0.0f && c.ecc > binaryCcConfig.eccMax)
        {
            continue;
        }
        if (binaryCcConfig.fillMin > 0.0f && c.fillRatio < binaryCcConfig.fillMin)
        {
            continue;
        }
        if (binaryCcTemplateReady && binaryCcConfig.huMax > 0.0f && c.huDistance > binaryCcConfig.huMax)
        {
            continue;
        }

        if (binaryCcCandidateCount < OM_MAX_OBJECTS)
        {
            uint8_t dst = binaryCcCandidateCount;
            binaryCcCandidates[dst] = c;
            obj->contourData[dst].centerX = (uint16_t) (c.centroidX + 0.5f);
            obj->contourData[dst].centerY = (uint16_t) (c.centroidY + 0.5f);
            obj->contourData[dst].contourSize = c.area;
            obj->contourData[dst].huDistance = c.huDistance;
            binaryCcCandidateCount++;
        }
        else
        {
            continue;
        }
    }

    obj->contourCount = binaryCcCandidateCount;
    for (uint8_t i = binaryCcCandidateCount; i < OM_MAX_OBJECTS; i++) obj->contourData[i].contourSize = 0u;

    if (binaryCcCandidateCount == 0u)
    {
        binaryCcHandleLost(obj);
        return 0u;
    }

    if (binaryCcTemplateReady)
    {
        float huMin = binaryCcCandidates[0u].huDistance;
        for (uint8_t i = 1u; i < binaryCcCandidateCount; i++)
            if (binaryCcCandidates[i].huDistance < huMin) huMin = binaryCcCandidates[i].huDistance;

        uint32_t bestDist = 0xFFFFFFFFu;
        for (uint8_t i = 0u; i < binaryCcCandidateCount; i++)
        {
            if ((binaryCcCandidates[i].huDistance - huMin) < BINARYCC_HU_TIE_THRESHOLD)
            {
                uint32_t d = binaryCcReferenceDistSq(obj, i);
                if (d < bestDist)
                {
                    bestDist = d;
                    obj->selectedIndex = i;
                }
            }
        }
    }
    else
    {
        uint32_t bestDist = binaryCcReferenceDistSq(obj, 0u);
        obj->selectedIndex = 0u;
        for (uint8_t i = 1u; i < binaryCcCandidateCount; i++)
        {
            uint32_t d = binaryCcReferenceDistSq(obj, i);
            if (d < bestDist)
            {
                bestDist = d;
                obj->selectedIndex = i;
            }
        }
    }

    obj->targetLost = 0u;
    binaryCcUpdateTracking(obj, 1u, sampleDtS);
    return binaryCcCandidateCount;
}

uint8_t binaryCcExtractHuMoments(const CONTOUR_DETECTOR_STRUCT* obj, uint8_t contourIndex, float huOut[7])
{
    if (obj == 0 || huOut == 0) return 0u;
    if (contourIndex >= obj->contourCount || contourIndex >= binaryCcCandidateCount) return 0u;
    for (uint8_t i = 0u; i < 7u; i++) huOut[i] = binaryCcCandidates[contourIndex].hu[i];
    return 1u;
}

static void binaryCcThreshold(const u8Image* graySrc, u8Image* maskDst)
{
    for (uint32_t i = 0u; i < graySrc->size; i++)
    {
        uint8_t v = graySrc->ptr[i];
        maskDst->ptr[i] = (v >= binaryCcConfig.thresholdLow && v <= binaryCcConfig.thresholdHigh) ? WHITE : BLACK;
    }
}

static uint8_t binaryCcVisited(uint32_t index)
{
    return ((inContourMap[index] >> 16) == contourGeneration) ? 1u : 0u;
}

static void binaryCcMarkVisited(uint32_t index)
{
    inContourMap[index] = ((uint32_t) contourGeneration << 16) | 1u;
}

static uint8_t binaryCcScanComponent(const u8Image* graySrc, const u8Image* maskDst, uint32_t startIndex, BINARYCC_CANDIDATE_STRUCT* out)
{
    uint32_t head = 0u;
    uint32_t tail = 0u;
    float sumX = 0.0f, sumY = 0.0f, sumX2 = 0.0f, sumY2 = 0.0f, sumXY = 0.0f;
    float sumX3 = 0.0f, sumY3 = 0.0f, sumX2Y = 0.0f, sumXY2 = 0.0f, sumGray = 0.0f;
    // 以种子像素为原点累加相对坐标: 中心矩平移不变, 但幅值大幅减小, 避免 float 高阶矩灾难性抵消
    uint32_t originX = startIndex % graySrc->xLen;
    uint32_t originY = startIndex / graySrc->xLen;

    out->bboxMinX = graySrc->xLen;
    out->bboxMinY = graySrc->yLen;
    if (tail >= OM_BUFFER_SIZE) return 0u;
    contourQueue[tail++] = startIndex;
    binaryCcMarkVisited(startIndex);

    while (head < tail)
    {
        uint32_t cur = contourQueue[head++];
        uint32_t x = cur % graySrc->xLen;
        uint32_t y = cur / graySrc->xLen;
        float xf = (float) ((int32_t) x - (int32_t) originX);
        float yf = (float) ((int32_t) y - (int32_t) originY);
        float gray = (float) graySrc->ptr[cur];

        out->area++;
        if (x < out->bboxMinX) out->bboxMinX = (uint16_t) x;
        if (y < out->bboxMinY) out->bboxMinY = (uint16_t) y;
        if (x > out->bboxMaxX) out->bboxMaxX = (uint16_t) x;
        if (y > out->bboxMaxY) out->bboxMaxY = (uint16_t) y;

        sumX += xf;
        sumY += yf;
        sumX2 += xf * xf;
        sumY2 += yf * yf;
        sumXY += xf * yf;
        sumX3 += xf * xf * xf;
        sumY3 += yf * yf * yf;
        sumX2Y += xf * xf * yf;
        sumXY2 += xf * yf * yf;
        sumGray += gray;

        for (uint8_t ni = 0u; ni < 8u; ni++)
        {
            int32_t nx = (int32_t) x + contourDx[ni];
            int32_t ny = (int32_t) y + contourDy[ni];
            uint32_t next;
            if (nx < 0 || ny < 0 || (uint32_t) nx >= graySrc->xLen || (uint32_t) ny >= graySrc->yLen) continue;
            next = (uint32_t) ny * graySrc->xLen + (uint32_t) nx;
            if (maskDst->ptr[next] == WHITE && !binaryCcVisited(next))
            {
                if (tail >= OM_BUFFER_SIZE) return 0u;
                binaryCcMarkVisited(next);
                contourQueue[tail++] = next;
            }
        }
    }

    if (out->area == 0u) return 0u;
    binaryCcFinishCandidate(graySrc, tail, out, (float) originX, (float) originY,
        sumX, sumY, sumX2, sumY2, sumXY, sumX3, sumY3, sumX2Y, sumXY2, sumGray);
    return 1u;
}

static void binaryCcFinishCandidate(const u8Image* graySrc, uint32_t queueCount, BINARYCC_CANDIDATE_STRUCT* c,
    float originX, float originY,
    float sumX, float sumY, float sumX2, float sumY2, float sumXY, float sumX3, float sumY3,
    float sumX2Y, float sumXY2, float sumGray)
{
    float area = (float) c->area;
    // cx/cy 为相对 seed 原点的质心, 供中心矩使用(平移不变); 绝对质心 = 原点 + 相对质心
    float cx = sumX / area;
    float cy = sumY / area;
    float centroidXAbs = originX + cx;
    float centroidYAbs = originY + cy;
    float mu20 = sumX2 - cx * sumX;
    float mu02 = sumY2 - cy * sumY;
    float mu11 = sumXY - cx * sumY;
    float mu30 = sumX3 - 3.0f * cx * sumX2 + 3.0f * cx * cx * sumX - cx * cx * cx * area;
    float mu03 = sumY3 - 3.0f * cy * sumY2 + 3.0f * cy * cy * sumY - cy * cy * cy * area;
    float mu21 = sumX2Y - cy * sumX2 - 2.0f * cx * sumXY + 2.0f * cx * cy * sumX + cx * cx * sumY - cx * cx * cy * area;
    float mu12 = sumXY2 - cx * sumY2 - 2.0f * cy * sumXY + 2.0f * cx * cy * sumY + cy * cy * sumX - cx * cy * cy * area;
    float covXX = mu20 / area;
    float covYY = mu02 / area;
    float covXY = mu11 / area;
    float trace = covXX + covYY;
    float delta = sqrtf((covXX - covYY) * (covXX - covYY) + 4.0f * covXY * covXY);
    float lambdaA = (trace + delta) * 0.5f;
    float lambdaB = (trace - delta) * 0.5f;
    float bboxArea = (float) ((c->bboxMaxX - c->bboxMinX + 1u) * (c->bboxMaxY - c->bboxMinY + 1u));

    if (lambdaA < lambdaB)
    {
        float t = lambdaA;
        lambdaA = lambdaB;
        lambdaB = t;
    }

    c->centroidX = centroidXAbs;
    c->centroidY = centroidYAbs;
    c->meanBrightness = sumGray / area;
    c->m20 = mu20;
    c->m02 = mu02;
    c->m11 = mu11;
    c->m30 = mu30;
    c->m03 = mu03;
    c->m21 = mu21;
    c->m12 = mu12;
    c->ecc = (lambdaB > 1.0e-6f) ? sqrtf(lambdaA / lambdaB) : 9999.0f;
    c->fillRatio = (bboxArea > 0.0f) ? (area / bboxArea) : 0.0f;
    binaryCcComputeHu(area, mu20, mu02, mu11, mu30, mu03, mu21, mu12, c->hu);
    c->huDistance = binaryCcTemplateReady ? binaryCcHuDistance(c->hu, binaryCcHuTemplate) : -1.0f;
    c->orientation = binaryCcComputeOrientation(graySrc, queueCount, centroidXAbs, centroidYAbs, covXX, covYY, covXY, &c->orientationConfidence);
    c->orientationEdgeClipped = binaryCcTouchesOrientationBorder(graySrc, c);
    if (c->orientationEdgeClipped) c->orientationConfidence = 0.0f;
}

static void binaryCcComputeHu(float area, float mu20, float mu02, float mu11, float mu30, float mu03, float mu21, float mu12, float hu[7])
{
    float invArea2 = 1.0f / (area * area);
    float invArea25 = invArea2 / sqrtf(area);
    float eta20 = mu20 * invArea2;
    float eta02 = mu02 * invArea2;
    float eta11 = mu11 * invArea2;
    float eta30 = mu30 * invArea25;
    float eta03 = mu03 * invArea25;
    float eta21 = mu21 * invArea25;
    float eta12 = mu12 * invArea25;
    float a = eta30 + eta12;
    float b = eta21 + eta03;
    float c = eta30 - 3.0f * eta12;
    float d = 3.0f * eta21 - eta03;

    hu[0] = eta20 + eta02;
    hu[1] = (eta20 - eta02) * (eta20 - eta02) + 4.0f * eta11 * eta11;
    hu[2] = c * c + d * d;
    hu[3] = a * a + b * b;
    hu[4] = c * a * (a * a - 3.0f * b * b) + d * b * (3.0f * a * a - b * b);
    hu[5] = (eta20 - eta02) * (a * a - b * b) + 4.0f * eta11 * a * b;
    hu[6] = d * a * (a * a - 3.0f * b * b) - c * b * (3.0f * a * a - b * b);
}

static float binaryCcHuDistance(const float hu[7], const float templ[7])
{
    static const float weights[7] = {2.0f, 2.0f, 1.5f, 1.5f, 0.5f, 0.5f, 0.02f};
    float distance = 0.0f;
    for (uint8_t i = 0u; i < 7u; i++)
    {
        float a = fabsf(hu[i]);
        float b = fabsf(templ[i]);
        if (a < 1.0e-12f) a = 1.0e-12f;
        if (b < 1.0e-12f) b = 1.0e-12f;
        distance += weights[i] * fabsf(logf(a) - logf(b));
    }
    return distance;
}

static float binaryCcComputeOrientation(const u8Image* graySrc, uint32_t queueCount, float cx, float cy,
    float covXX, float covYY, float covXY, float* outConfidence)
{
    float axis = wrapToPi(0.5f * atan2f(2.0f * covXY, covXX - covYY) + HALF_PI);
    if (binaryCcConfig.orientationBrightMin > 0u)
    {
        float brightOrient;
        if (binaryCcComputeBrightCoreOrientation(graySrc, queueCount, &brightOrient, outConfidence)) return brightOrient;
        *outConfidence = 0.0f;
        return axis;
    }

    float axisC = cosf(axis);
    float axisS = sinf(axis);
    float posExtent = 0.0f;
    float negExtent = 0.0f;
    for (uint32_t i = 0u; i < queueCount; i++)
    {
        uint32_t index = contourQueue[i];
        float dx = (float) (index % graySrc->xLen) - cx;
        float dy = (float) (index / graySrc->xLen) - cy;
        float t = dx * axisC + dy * axisS;
        if (t > posExtent) posExtent = t;
        if (-t > negExtent) negExtent = -t;
    }
    if (posExtent <= 1.0f || negExtent <= 1.0f)
    {
        *outConfidence = 0.0f;
        return axis;
    }
    *outConfidence = 1.0f;
    return axis;
}

static uint8_t binaryCcComputeBrightCoreOrientation(const u8Image* graySrc, uint32_t queueCount, float* outOrientation, float* outConfidence)
{
    float count = 0.0f, sumX = 0.0f, sumY = 0.0f, sumX2 = 0.0f, sumY2 = 0.0f, sumXY = 0.0f;
    float cx, cy, covXX, covYY, covXY, axis, axisC, axisS, posExtent = 0.0f, negExtent = 0.0f;
    float posScore, negScore, denom;

    for (uint32_t i = 0u; i < queueCount; i++)
    {
        uint32_t index = contourQueue[i];
        if (graySrc->ptr[index] < binaryCcConfig.orientationBrightMin) continue;
        float x = (float) (index % graySrc->xLen);
        float y = (float) (index / graySrc->xLen);
        count += 1.0f;
        sumX += x;
        sumY += y;
        sumX2 += x * x;
        sumY2 += y * y;
        sumXY += x * y;
    }
    if (count < (float) BINARYCC_BRIGHT_MIN_COUNT) return 0u;

    cx = sumX / count;
    cy = sumY / count;
    covXX = sumX2 / count - cx * cx;
    covYY = sumY2 / count - cy * cy;
    covXY = sumXY / count - cx * cy;
    axis = wrapToPi(0.5f * atan2f(2.0f * covXY, covXX - covYY) + HALF_PI);
    axisC = cosf(axis);
    axisS = sinf(axis);

    for (uint32_t i = 0u; i < queueCount; i++)
    {
        uint32_t index = contourQueue[i];
        if (graySrc->ptr[index] < binaryCcConfig.orientationBrightMin) continue;
        float dx = (float) (index % graySrc->xLen) - cx;
        float dy = (float) (index / graySrc->xLen) - cy;
        float t = dx * axisC + dy * axisS;
        if (t > posExtent) posExtent = t;
        if (-t > negExtent) negExtent = -t;
    }
    if (posExtent <= 1.0f || negExtent <= 1.0f) return 0u;

    posScore = binaryCcSideSpreadScore(graySrc, queueCount, cx, cy, axisC, axisS, 1.0f, posExtent, binaryCcConfig.orientationBrightMin);
    negScore = binaryCcSideSpreadScore(graySrc, queueCount, cx, cy, axisC, axisS, -1.0f, negExtent, binaryCcConfig.orientationBrightMin);
    if (posScore >= 1.0e8f || negScore >= 1.0e8f) return 0u;
    *outOrientation = (posScore <= negScore) ? axis : wrapToPi(axis + PI);
    denom = fabsf(posScore) + fabsf(negScore) + 1.0e-6f;
    *outConfidence = fabsf(posScore - negScore) / denom;
    if (*outConfidence > 1.0f) *outConfidence = 1.0f;
    return 1u;
}

static float binaryCcSideSpreadScore(const u8Image* graySrc, uint32_t queueCount, float cx, float cy,
    float axisC, float axisS, float sign, float extent, uint8_t brightMin)
{
    float farStart = 0.45f * extent;
    float farEnd = 0.98f * extent;
    float absSum = 0.0f, squareSum = 0.0f, absMax = 0.0f, sampleCount = 0.0f;
    for (uint32_t i = 0u; i < queueCount; i++)
    {
        uint32_t index = contourQueue[i];
        if (graySrc->ptr[index] < brightMin) continue;
        float dx = (float) (index % graySrc->xLen) - cx;
        float dy = (float) (index / graySrc->xLen) - cy;
        float t = dx * axisC + dy * axisS;
        float p = -dx * axisS + dy * axisC;
        float signedT = sign * t;
        if (signedT < farStart || signedT > farEnd) continue;
        float absP = fabsf(p);
        absSum += absP;
        squareSum += p * p;
        if (absP > absMax) absMax = absP;
        sampleCount += 1.0f;
    }
    if (sampleCount < 3.0f) return 1.0e9f;
    return (absSum / sampleCount) + 0.35f * sqrtf(squareSum / sampleCount) + 0.10f * absMax;
}

static uint8_t binaryCcTouchesOrientationBorder(const u8Image* graySrc, const BINARYCC_CANDIDATE_STRUCT* c)
{
    uint8_t m = binaryCcConfig.orientationBorderMargin;
    if (m == 0u) return 0u;
    if (c->bboxMinX <= m || c->bboxMinY <= m) return 1u;
    if ((uint16_t) (c->bboxMaxX + m) >= (graySrc->xLen - 1u)) return 1u;
    if ((uint16_t) (c->bboxMaxY + m) >= (graySrc->yLen - 1u)) return 1u;
    return 0u;
}

static uint32_t binaryCcReferenceDistSq(const CONTOUR_DETECTOR_STRUCT* obj, uint8_t idx)
{
    uint16_t refX = (obj->lastValidSize != 0u && obj->trackingState != OM_TRACK_SEARCHING)
                        ? obj->lastValidCenterX
                        : binaryCcConfig.referenceCenterX;
    uint16_t refY = (obj->lastValidSize != 0u && obj->trackingState != OM_TRACK_SEARCHING)
                        ? obj->lastValidCenterY
                        : binaryCcConfig.referenceCenterY;
    int32_t dx = (int32_t) obj->contourData[idx].centerX - (int32_t) refX;
    int32_t dy = (int32_t) obj->contourData[idx].centerY - (int32_t) refY;
    return (uint32_t) (dx * dx + dy * dy);
}

static void binaryCcUpdateTracking(CONTOUR_DETECTOR_STRUCT* obj, uint8_t detected, float sampleDtS)
{
    if (!detected)
    {
        binaryCcHandleLost(obj);
        return;
    }

    uint8_t si = obj->selectedIndex;
    BINARYCC_CANDIDATE_STRUCT* c = &binaryCcCandidates[si];
    uint16_t selCx = obj->contourData[si].centerX;
    uint16_t selCy = obj->contourData[si].centerY;
    uint16_t selSize = obj->contourData[si].contourSize;
    uint8_t acceptOrient = (c->orientationConfidence >= binaryCcConfig.orientationConfidenceMin) ? 1u : 0u;
    uint8_t holdFrames = (binaryCcConfig.orientationHoldFrames == 0u) ? 1u : binaryCcConfig.orientationHoldFrames;

    obj->orientationConfidence = c->orientationConfidence;
    obj->lostFrameCount = 0u;
    obj->lockFrameCount = (obj->lockFrameCount < 255u) ? obj->lockFrameCount + 1u : 255u;
    if (obj->trackingState == OM_TRACK_SEARCHING && obj->lockFrameCount >= OM_LOCK_THRESHOLD) obj->trackingState = OM_TRACK_ACQUIRING;
    else if (obj->trackingState == OM_TRACK_ACQUIRING && obj->lockFrameCount >= (OM_LOCK_THRESHOLD + OM_LOCK_CONFIRM)) obj->trackingState = OM_TRACK_LOCKED;
    else if (obj->trackingState == OM_TRACK_LOST_HOLDING) obj->trackingState = OM_TRACK_LOCKED;

    if (acceptOrient && obj->orientBaselineValid)
    {
        float dOri = fabsf(wrapToPi(c->orientation - obj->lastValidOrientation));
        if (contourDetectOrientationJumpAllowed(dOri) == 0u) acceptOrient = 0u;
    }

    omTrackingUpdateVelocity(obj, (float) selCx, (float) selCy, sampleDtS);
    obj->lastValidCenterX = selCx;
    obj->lastValidCenterY = selCy;
    obj->lastValidSize = selSize;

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

    if (!acceptOrient)
    {
        obj->orientAcquireFrameCount = 0u;
        obj->orientRejectFrameCount = (obj->orientRejectFrameCount < 255u) ? obj->orientRejectFrameCount + 1u : 255u;
        if (obj->orientRejectFrameCount >= holdFrames) obj->orientBaselineValid = 0u;
        if (obj->orientBaselineValid) obj->orientation = obj->orientFilter.filteredValue;
        return;
    }

    obj->orientRejectFrameCount = 0u;
    if (!obj->orientBaselineValid)
    {
        obj->orientAcquireFrameCount = (obj->orientAcquireFrameCount < 255u) ? obj->orientAcquireFrameCount + 1u : 255u;
        lowPassFilterReset(&obj->orientFilter, c->orientation);
        if (obj->orientAcquireFrameCount >= holdFrames)
        {
            obj->orientBaselineValid = 1u;
            obj->orientAcquireFrameCount = 0u;
            obj->lastValidOrientation = c->orientation;
            obj->orientation = obj->orientFilter.filteredValue;
        }
        return;
    }

    obj->lastValidOrientation = c->orientation;
    if (obj->trackingState == OM_TRACK_LOCKED)
    {
        omTrackingAngleLowPass(&obj->orientFilter, c->orientation, OM_ORIENTATION_ALPHA);
    }
    else
    {
        lowPassFilterReset(&obj->orientFilter, c->orientation);
    }
    obj->orientation = obj->orientFilter.filteredValue;
}

static void binaryCcHandleLost(CONTOUR_DETECTOR_STRUCT* obj)
{
    obj->targetLost = 1u;
    obj->lockFrameCount = 0u;
    obj->lostFrameCount = (obj->lostFrameCount < 255u) ? obj->lostFrameCount + 1u : 255u;
    obj->orientationConfidence = 0.0f;
    obj->orientRejectFrameCount = (obj->orientRejectFrameCount < 255u) ? obj->orientRejectFrameCount + 1u : 255u;
    if (obj->orientRejectFrameCount >= ((binaryCcConfig.orientationHoldFrames == 0u) ? 1u : binaryCcConfig.orientationHoldFrames))
        obj->orientBaselineValid = 0u;
    omTrackingResetVelocity(obj);
    if (obj->trackingState == OM_TRACK_LOCKED && obj->lostFrameCount >= OM_LOST_THRESHOLD) obj->trackingState = OM_TRACK_LOST_HOLDING;
    else if (obj->trackingState == OM_TRACK_LOST_HOLDING && obj->lostFrameCount >= OM_LOST_TIMEOUT) obj->trackingState = OM_TRACK_SEARCHING;
    else if (obj->trackingState == OM_TRACK_ACQUIRING) obj->trackingState = OM_TRACK_SEARCHING;
    if (obj->orientBaselineValid) obj->orientation = obj->orientFilter.filteredValue;
}
