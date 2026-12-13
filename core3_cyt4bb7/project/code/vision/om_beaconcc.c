/*
 * om_beaconcc.c - core1 信标 BinaryCC 检测
 *
 * 双阈值二值化 + 八连通连通域 + 矩/Hu 筛选，输出兼容 BEACON_DETECTOR_STRUCT。
 */

#include "om_beaconcc.h"

#include "om_internal.h"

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
    uint8_t peakBrightness;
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
    uint8_t shapeEligible;
    uint8_t huEligible;
} BEACONCC_CANDIDATE_STRUCT;

static BEACONCC_CONFIG_STRUCT beaconCcConfig;
static uint8_t beaconCcTemplateReady = 0u;
static float beaconCcHuTemplate[7];
static uint8_t beaconCcCandidateCount = 0u;

static void beaconCcThreshold(const u8Image* graySrc, u8Image* maskDst);
static uint8_t beaconCcVisited(uint32_t index);
static void beaconCcMarkVisited(uint32_t index);
static uint8_t beaconCcScanComponent(const u8Image* graySrc, const u8Image* maskDst, uint32_t startIndex,
                                     BEACONCC_CANDIDATE_STRUCT* out);
static void beaconCcFinishCandidate(BEACONCC_CANDIDATE_STRUCT* c, float sumX, float sumY,
                                    float sumX2, float sumY2, float sumXY,
                                    float sumX3, float sumY3, float sumX2Y, float sumXY2,
                                    float sumGray, uint8_t peakBrightness);
static void beaconCcComputeHu(float area, float mu20, float mu02, float mu11, float mu30, float mu03,
                              float mu21, float mu12, float hu[7]);
static float beaconCcHuDistance(const float hu[7], const float templ[7]);

void beaconCcInit(const BEACONCC_CONFIG_STRUCT* config)
{
    memset(&beaconCcConfig, 0, sizeof(beaconCcConfig));
    memset(beaconCcHuTemplate, 0, sizeof(beaconCcHuTemplate));
    beaconCcTemplateReady = 0u;
    beaconCcCandidateCount = 0u;
    if (config != 0) beaconCcConfig = *config;
}

void beaconCcSetConfig(const BEACONCC_CONFIG_STRUCT* config)
{
    if (config == 0) return;
    beaconCcConfig = *config;
}

void beaconCcSetTemplate(const float hu[7], float huMax)
{
    if (hu == 0 || huMax <= 0.0f)
    {
        beaconCcTemplateReady = 0u;
        beaconCcConfig.huMax = 0.0f;
        return;
    }
    for (uint8_t i = 0u; i < 7u; i++) beaconCcHuTemplate[i] = hu[i];
    beaconCcConfig.huMax = huMax;
    beaconCcTemplateReady = 1u;
}

uint16_t beaconCcDetect(const u8Image* graySrc, u8Image* maskDst, BEACON_DETECTOR_STRUCT* obj)
{
    if (obj == 0 || graySrc == 0 || maskDst == 0 || graySrc->ptr == 0 || maskDst->ptr == 0 ||
        graySrc->size > OM_BUFFER_SIZE || maskDst->size < graySrc->size)
    {
        if (obj != 0) obj->beaconCount = 0u;
        return 0u;
    }

    beaconCcThreshold(graySrc, maskDst);
    beaconCcCandidateCount = 0u;

    contourGeneration++;
    if (contourGeneration == 0u)
    {
        memset(inContourMap, 0, graySrc->size * sizeof(inContourMap[0]));
        contourGeneration = 1u;
    }

    for (uint32_t i = 0u; i < graySrc->size; i++)
    {
        BEACONCC_CANDIDATE_STRUCT c;
        if (maskDst->ptr[i] != WHITE || beaconCcVisited(i)) continue;

        memset(&c, 0, sizeof(c));
        if (!beaconCcScanComponent(graySrc, maskDst, i, &c))
        {
            continue;
        }

        if (c.area < beaconCcConfig.areaMin)
        {
            continue;
        }
        if (beaconCcConfig.areaMax > 0u && c.area > beaconCcConfig.areaMax)
        {
            continue;
        }
        if (beaconCcConfig.brightnessMin > 0u && c.meanBrightness < (float) beaconCcConfig.brightnessMin)
        {
            continue;
        }
        if (c.shapeEligible && beaconCcConfig.eccMax > 0.0f && c.ecc > beaconCcConfig.eccMax)
        {
            continue;
        }
        if (c.shapeEligible && beaconCcConfig.fillMin > 0.0f && c.fillRatio < beaconCcConfig.fillMin)
        {
            continue;
        }
        if (beaconCcTemplateReady && c.huEligible && beaconCcConfig.huMax > 0.0f &&
            c.huDistance > beaconCcConfig.huMax)
        {
            continue;
        }

        if (beaconCcCandidateCount < OM_MAX_OBJECTS)
        {
            uint8_t dst = beaconCcCandidateCount;
            obj->beaconData[dst].centerX = (uint16_t) (c.centroidX + 0.5f);
            obj->beaconData[dst].centerY = (uint16_t) (c.centroidY + 0.5f);
            obj->beaconData[dst].contourSize = c.area;
            obj->beaconData[dst].brightness = (uint8_t) (c.meanBrightness + 0.5f);
            beaconCcCandidateCount++;
        }
    }

    obj->beaconCount = beaconCcCandidateCount;
    for (uint8_t i = beaconCcCandidateCount; i < OM_MAX_OBJECTS; i++) obj->beaconData[i].contourSize = 0u;
    return beaconCcCandidateCount;
}

static void beaconCcThreshold(const u8Image* graySrc, u8Image* maskDst)
{
    for (uint32_t i = 0u; i < graySrc->size; i++)
    {
        uint8_t v = graySrc->ptr[i];
        maskDst->ptr[i] = (v >= beaconCcConfig.thresholdLow && v <= beaconCcConfig.thresholdHigh) ? WHITE : BLACK;
    }
}

static uint8_t beaconCcVisited(uint32_t index)
{
    return ((inContourMap[index] >> 16) == contourGeneration) ? 1u : 0u;
}

static void beaconCcMarkVisited(uint32_t index)
{
    inContourMap[index] = ((uint32_t) contourGeneration << 16) | 1u;
}

static uint8_t beaconCcScanComponent(const u8Image* graySrc, const u8Image* maskDst, uint32_t startIndex,
                                     BEACONCC_CANDIDATE_STRUCT* out)
{
    uint32_t head = 0u;
    uint32_t tail = 0u;
    float sumX = 0.0f, sumY = 0.0f, sumX2 = 0.0f, sumY2 = 0.0f, sumXY = 0.0f;
    float sumX3 = 0.0f, sumY3 = 0.0f, sumX2Y = 0.0f, sumXY2 = 0.0f, sumGray = 0.0f;
    uint8_t peakBrightness = 0u;

    out->bboxMinX = graySrc->xLen;
    out->bboxMinY = graySrc->yLen;
    if (tail >= OM_BUFFER_SIZE) return 0u;
    contourQueue[tail++] = startIndex;
    beaconCcMarkVisited(startIndex);

    while (head < tail)
    {
        uint32_t cur = contourQueue[head++];
        uint32_t x = cur % graySrc->xLen;
        uint32_t y = cur / graySrc->xLen;
        float xf = (float) x;
        float yf = (float) y;
        uint8_t gray8 = graySrc->ptr[cur];
        float gray = (float) gray8;

        out->area++;
        if (x < out->bboxMinX) out->bboxMinX = (uint16_t) x;
        if (y < out->bboxMinY) out->bboxMinY = (uint16_t) y;
        if (x > out->bboxMaxX) out->bboxMaxX = (uint16_t) x;
        if (y > out->bboxMaxY) out->bboxMaxY = (uint16_t) y;
        if (gray8 > peakBrightness) peakBrightness = gray8;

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
            if (maskDst->ptr[next] == WHITE && !beaconCcVisited(next))
            {
                if (tail >= OM_BUFFER_SIZE) return 0u;
                beaconCcMarkVisited(next);
                contourQueue[tail++] = next;
            }
        }
    }

    if (out->area == 0u) return 0u;
    beaconCcFinishCandidate(out, sumX, sumY, sumX2, sumY2, sumXY, sumX3, sumY3,
                            sumX2Y, sumXY2, sumGray, peakBrightness);
    return 1u;
}

static void beaconCcFinishCandidate(BEACONCC_CANDIDATE_STRUCT* c, float sumX, float sumY,
                                    float sumX2, float sumY2, float sumXY,
                                    float sumX3, float sumY3, float sumX2Y, float sumXY2,
                                    float sumGray, uint8_t peakBrightness)
{
    float area = (float) c->area;
    float cx = sumX / area;
    float cy = sumY / area;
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

    c->centroidX = cx;
    c->centroidY = cy;
    c->meanBrightness = sumGray / area;
    c->peakBrightness = peakBrightness;
    c->m20 = mu20;
    c->m02 = mu02;
    c->m11 = mu11;
    c->m30 = mu30;
    c->m03 = mu03;
    c->m21 = mu21;
    c->m12 = mu12;
    c->ecc = (lambdaB > 1.0e-6f) ? (lambdaA / lambdaB) : 9999.0f;
    c->fillRatio = (bboxArea > 0.0f) ? (area / bboxArea) : 0.0f;
    beaconCcComputeHu(area, mu20, mu02, mu11, mu30, mu03, mu21, mu12, c->hu);
    c->huDistance = beaconCcTemplateReady ? beaconCcHuDistance(c->hu, beaconCcHuTemplate) : -1.0f;
    c->shapeEligible = (c->area >= beaconCcConfig.huAreaMin) ? 1u : 0u;
    c->huEligible = (beaconCcTemplateReady && c->shapeEligible) ? 1u : 0u;
}

static void beaconCcComputeHu(float area, float mu20, float mu02, float mu11, float mu30, float mu03,
                              float mu21, float mu12, float hu[7])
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

static float beaconCcHuDistance(const float hu[7], const float templ[7])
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
