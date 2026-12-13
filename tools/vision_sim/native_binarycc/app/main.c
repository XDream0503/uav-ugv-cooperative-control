#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BINARYCC_MAX_WIDTH      188u
#define BINARYCC_MAX_HEIGHT     120u
#define BINARYCC_MAX_PIXELS     (BINARYCC_MAX_WIDTH * BINARYCC_MAX_HEIGHT)
#define BINARYCC_MAX_COMPONENTS 128u
#define BINARYCC_WHITE          255u
#define BINARYCC_PI             3.14159265358979323846

typedef struct
{
    uint8_t* pixels;
    uint32_t width;
    uint32_t height;
    uint32_t size;
} BinaryCcImage;

typedef struct
{
    double huTemplate[7];
    int huEnabled;
    double huMax;
    double brightnessMin;
    double eccMax;
    double fillMin;
    double orientationConfidenceMin;
    uint32_t orientationBrightMin;
    uint32_t orientationBorderMargin;
    double orientationMinDeg;
    double orientationMaxDeg;
    int orientationRangeEnabled;
} BinaryCcFilterConfig;

typedef struct
{
    uint32_t label;
    uint32_t area;
    uint32_t bboxMinX;
    uint32_t bboxMinY;
    uint32_t bboxMaxX;
    uint32_t bboxMaxY;
    double centroidX;
    double centroidY;
    double meanBrightness;
    double m20;
    double m02;
    double m11;
    double hu[7];
    double huDistance;
    double ecc;
    double fillRatio;
    double axisOrientationDeg;
    double orientationDeg;
    double orientationConfidence;
    double orientationScorePos;
    double orientationScoreNeg;
    int orientationEdgeClipped;
    int accepted;
    const char* rejectReason;
} BinaryCcComponent;

typedef struct
{
    uint32_t storedCount;
    uint32_t totalCount;
    uint32_t overflowCount;
} BinaryCcDetectStats;

static uint8_t g_srcBuffer[BINARYCC_MAX_PIXELS];
static uint8_t g_rotBuffer[BINARYCC_MAX_PIXELS];
static uint8_t g_maskBuffer[BINARYCC_MAX_PIXELS];
static uint8_t g_visitedBuffer[BINARYCC_MAX_PIXELS];
static uint32_t g_queue[BINARYCC_MAX_PIXELS];
static BinaryCcComponent g_components[BINARYCC_MAX_COMPONENTS];

static int readToken(FILE* fp, char* buffer, size_t capacity)
{
    int ch;
    size_t index = 0u;

    if ((NULL == fp) || (NULL == buffer) || (0u == capacity)) return 0;

    while ((ch = fgetc(fp)) != EOF)
    {
        if ('#' == ch)
        {
            while ((ch = fgetc(fp)) != EOF && ('\n' != ch))
            {
            }
            continue;
        }

        if (ch > ' ')
        {
            buffer[index++] = (char) ch;
            break;
        }
    }

    if (0u == index) return 0;

    while ((ch = fgetc(fp)) != EOF)
    {
        if ('#' == ch)
        {
            while ((ch = fgetc(fp)) != EOF && ('\n' != ch))
            {
            }
            break;
        }

        if (ch <= ' ') break;

        if (index + 1u >= capacity) return 0;
        buffer[index++] = (char) ch;
    }

    buffer[index] = '\0';
    return 1;
}

static int readPgm(const char* path, BinaryCcImage* image)
{
    FILE* fp;
    char token[64];
    long width;
    long height;
    long maxValue;
    size_t pixelCount;

    if ((NULL == path) || (NULL == image)) return 0;

    fp = fopen(path, "rb");
    if (NULL == fp) return 0;

    if (!readToken(fp, token, sizeof(token)) || (0 != strcmp(token, "P5")))
    {
        fclose(fp);
        return 0;
    }

    if (!readToken(fp, token, sizeof(token)))
    {
        fclose(fp);
        return 0;
    }
    width = strtol(token, NULL, 10);

    if (!readToken(fp, token, sizeof(token)))
    {
        fclose(fp);
        return 0;
    }
    height = strtol(token, NULL, 10);

    if (!readToken(fp, token, sizeof(token)))
    {
        fclose(fp);
        return 0;
    }
    maxValue = strtol(token, NULL, 10);

    if ((width <= 0) || (height <= 0) || (255 != maxValue) ||
        ((uint32_t) width > BINARYCC_MAX_WIDTH) || ((uint32_t) height > BINARYCC_MAX_HEIGHT))
    {
        fclose(fp);
        return 0;
    }

    pixelCount = (size_t) ((uint32_t) width * (uint32_t) height);
    if (fread(g_srcBuffer, 1u, pixelCount, fp) != pixelCount)
    {
        fclose(fp);
        return 0;
    }

    fclose(fp);

    image->pixels = g_srcBuffer;
    image->width = (uint32_t) width;
    image->height = (uint32_t) height;
    image->size = (uint32_t) pixelCount;
    return 1;
}

static int writePgm(const char* path, const uint8_t* pixels, uint32_t width, uint32_t height)
{
    FILE* fp;
    size_t pixelCount;

    if ((NULL == path) || (NULL == pixels) || (0u == width) || (0u == height)) return 0;

    fp = fopen(path, "wb");
    if (NULL == fp) return 0;

    if (fprintf(fp, "P5\n%u %u\n255\n", width, height) < 0)
    {
        fclose(fp);
        return 0;
    }

    pixelCount = (size_t) (width * height);
    if (fwrite(pixels, 1u, pixelCount, fp) != pixelCount)
    {
        fclose(fp);
        return 0;
    }

    fclose(fp);
    return 1;
}

static void rotate180(BinaryCcImage* image)
{
    if ((NULL == image) || (NULL == image->pixels)) return;

    for (uint32_t i = 0u; i < image->size; i++)
    {
        g_rotBuffer[i] = image->pixels[image->size - 1u - i];
    }

    image->pixels = g_rotBuffer;
}

static void thresholdImage(const BinaryCcImage* image, uint32_t low, uint32_t high)
{
    if ((NULL == image) || (NULL == image->pixels)) return;

    for (uint32_t i = 0u; i < image->size; i++)
    {
        uint32_t value = (uint32_t) image->pixels[i];
        g_maskBuffer[i] = ((value >= low) && (value <= high)) ? BINARYCC_WHITE : 0u;
    }
}

static double safePowMoment(double area, double order)
{
    if (area <= 0.0) return 1.0;
    return pow(area, order);
}

static void computeHu(
    double area,
    double mu20,
    double mu02,
    double mu11,
    double mu30,
    double mu03,
    double mu21,
    double mu12,
    double outHu[7])
{
    double eta20 = mu20 / safePowMoment(area, 2.0);
    double eta02 = mu02 / safePowMoment(area, 2.0);
    double eta11 = mu11 / safePowMoment(area, 2.0);
    double eta30 = mu30 / safePowMoment(area, 2.5);
    double eta03 = mu03 / safePowMoment(area, 2.5);
    double eta21 = mu21 / safePowMoment(area, 2.5);
    double eta12 = mu12 / safePowMoment(area, 2.5);
    double a = eta30 + eta12;
    double b = eta21 + eta03;
    double c = eta30 - 3.0 * eta12;
    double d = 3.0 * eta21 - eta03;

    outHu[0] = eta20 + eta02;
    outHu[1] = ((eta20 - eta02) * (eta20 - eta02)) + (4.0 * eta11 * eta11);
    outHu[2] = (c * c) + (d * d);
    outHu[3] = (a * a) + (b * b);
    outHu[4] = (c * a * ((a * a) - (3.0 * b * b))) + (d * b * ((3.0 * a * a) - (b * b)));
    outHu[5] = ((eta20 - eta02) * ((a * a) - (b * b))) + (4.0 * eta11 * a * b);
    outHu[6] = (d * a * ((a * a) - (3.0 * b * b))) - (c * b * ((3.0 * a * a) - (b * b)));
}


static double wrapDeg(double deg)
{
    while (deg <= -180.0) deg += 360.0;
    while (deg > 180.0) deg -= 360.0;
    return deg;
}

static double angleDegFromRad(double rad)
{
    return wrapDeg(rad * 180.0 / BINARYCC_PI);
}

static double huMatchDistance(const double huA[7], const double huB[7])
{
    static const double weights[7] = {2.0, 2.0, 1.5, 1.5, 0.5, 0.5, 0.02};
    double distance = 0.0;

    for (uint32_t i = 0u; i < 7u; i++)
    {
        double a = fabs(huA[i]);
        double b = fabs(huB[i]);
        if (a < 1.0e-12) a = 1.0e-12;
        if (b < 1.0e-12) b = 1.0e-12;
        distance += weights[i] * fabs(log(a) - log(b));
    }

    return distance;
}

static double componentRayHasPixel(
    const BinaryCcImage* image,
    const uint32_t* queue,
    uint32_t count,
    int32_t rx,
    int32_t ry,
    uint32_t radius)
{
    if ((NULL == image) || (NULL == queue)) return 0.0;

    for (uint32_t i = 0u; i < count; i++)
    {
        int32_t x = (int32_t) (queue[i] % image->width);
        int32_t y = (int32_t) (queue[i] / image->width);
        if ((x >= rx - (int32_t) radius) && (x <= rx + (int32_t) radius) &&
            (y >= ry - (int32_t) radius) && (y <= ry + (int32_t) radius))
        {
            return 1.0;
        }
    }

    return 0.0;
}

static double componentSideScore(
    const BinaryCcImage* image,
    const uint32_t* queue,
    uint32_t count,
    double cx,
    double cy,
    double axisCos,
    double axisSin,
    double sign,
    double extent,
    double coneWidth,
    uint32_t rayRadius)
{
    double farStart = 0.28 * extent;
    double farEnd = 0.96 * extent;
    double coneScore = 0.0;
    double nearCount = 0.0;
    double farTotal = 0.0;
    double offAxisPenalty = 0.0;
    double rayHits = 0.0;
    int32_t steps;

    for (uint32_t i = 0u; i < count; i++)
    {
        double x = (double) (queue[i] % image->width);
        double y = (double) (queue[i] / image->width);
        double dx = x - cx;
        double dy = y - cy;
        double t = dx * axisCos + dy * axisSin;
        double p = -dx * axisSin + dy * axisCos;
        double signedT = sign * t;
        double absP;
        double farWeight;

        if (signedT < farStart) continue;
        farTotal += 1.0;
        absP = fabs(p);
        farWeight = signedT / ((extent > 1.0e-6) ? extent : 1.0e-6);
        if (farWeight > 1.0) farWeight = 1.0;
        if (absP <= coneWidth)
        {
            nearCount += 1.0;
            coneScore += (1.0 - absP / coneWidth) * (0.5 + 0.5 * farWeight);
        }
        else
        {
            double penalty = absP / ((coneWidth > 1.0e-6) ? coneWidth : 1.0e-6);
            if (penalty > 3.0) penalty = 3.0;
            offAxisPenalty += penalty * 0.05;
        }
    }

    steps = (int32_t) (farEnd - farStart) + 1;
    if (steps < 1) steps = 1;
    for (int32_t i = 0; i < steps; i++)
    {
        double ratio = (steps > 1) ? ((double) i / (double) (steps - 1)) : 0.0;
        double d = farStart + (farEnd - farStart) * ratio;
        int32_t rx = (int32_t) floor(cx + sign * axisCos * d + 0.5);
        int32_t ry = (int32_t) floor(cy + sign * axisSin * d + 0.5);
        if (componentRayHasPixel(image, queue, count, rx, ry, rayRadius) > 0.0)
        {
            rayHits += 0.5 + 0.5 * (d / ((extent > 1.0e-6) ? extent : 1.0e-6));
        }
    }

    return (2.0 * rayHits) + (coneScore / sqrt((farTotal > 1.0) ? farTotal : 1.0)) +
           (0.08 * nearCount) - offAxisPenalty;
}


static double componentSideSpreadScore(
    const BinaryCcImage* image,
    const uint32_t* queue,
    uint32_t count,
    double cx,
    double cy,
    double axisCos,
    double axisSin,
    double sign,
    double extent,
    uint32_t brightMin)
{
    double farStart = 0.45 * extent;
    double farEnd = 0.98 * extent;
    double absSum = 0.0;
    double squareSum = 0.0;
    double absMax = 0.0;
    double sampleCount = 0.0;

    if ((NULL == image) || (NULL == queue) || (extent <= 1.0)) return 1.0e9;

    for (uint32_t i = 0u; i < count; i++)
    {
        uint32_t index = queue[i];
        double x;
        double y;
        double dx;
        double dy;
        double t;
        double p;
        double signedT;
        double absP;

        if ((brightMin > 0u) && ((uint32_t) image->pixels[index] < brightMin)) continue;

        x = (double) (index % image->width);
        y = (double) (index / image->width);
        dx = x - cx;
        dy = y - cy;
        t = dx * axisCos + dy * axisSin;
        p = -dx * axisSin + dy * axisCos;
        signedT = sign * t;
        if ((signedT < farStart) || (signedT > farEnd)) continue;

        absP = fabs(p);
        absSum += absP;
        squareSum += p * p;
        if (absP > absMax) absMax = absP;
        sampleCount += 1.0;
    }

    if (sampleCount < 3.0) return 1.0e9;

    return (absSum / sampleCount) + (0.35 * sqrt(squareSum / sampleCount)) + (0.10 * absMax);
}

static int computeBrightCoreOrientation(
    const BinaryCcImage* image,
    const uint32_t* queue,
    uint32_t count,
    uint32_t brightMin,
    double* outAxisDeg,
    double* outOrientDeg,
    double* outConfidence,
    double* outScorePos,
    double* outScoreNeg)
{
    double brightCount = 0.0;
    double sumX = 0.0;
    double sumY = 0.0;
    double sumX2 = 0.0;
    double sumY2 = 0.0;
    double sumXY = 0.0;
    double cx;
    double cy;
    double covXX;
    double covYY;
    double covXY;
    double axis;
    double axisCos;
    double axisSin;
    double posExtent = 0.0;
    double negExtent = 0.0;
    double posScore;
    double negScore;

    if ((NULL == image) || (NULL == queue) || (0u == count) || (0u == brightMin)) return 0;

    for (uint32_t i = 0u; i < count; i++)
    {
        uint32_t index = queue[i];
        double x;
        double y;
        if ((uint32_t) image->pixels[index] < brightMin) continue;
        x = (double) (index % image->width);
        y = (double) (index / image->width);
        brightCount += 1.0;
        sumX += x;
        sumY += y;
        sumX2 += x * x;
        sumY2 += y * y;
        sumXY += x * y;
    }

    if (brightCount < 12.0) return 0;

    cx = sumX / brightCount;
    cy = sumY / brightCount;
    covXX = (sumX2 / brightCount) - (cx * cx);
    covYY = (sumY2 / brightCount) - (cy * cy);
    covXY = (sumXY / brightCount) - (cx * cy);
    axis = 0.5 * atan2(2.0 * covXY, covXX - covYY) + (0.5 * BINARYCC_PI);
    axisCos = cos(axis);
    axisSin = sin(axis);

    for (uint32_t i = 0u; i < count; i++)
    {
        uint32_t index = queue[i];
        double x;
        double y;
        double dx;
        double dy;
        double t;
        if ((uint32_t) image->pixels[index] < brightMin) continue;
        x = (double) (index % image->width);
        y = (double) (index / image->width);
        dx = x - cx;
        dy = y - cy;
        t = dx * axisCos + dy * axisSin;
        if (t > posExtent) posExtent = t;
        if (-t > negExtent) negExtent = -t;
    }

    if ((posExtent <= 1.0) || (negExtent <= 1.0)) return 0;

    posScore = componentSideSpreadScore(image, queue, count, cx, cy, axisCos, axisSin, 1.0, posExtent, brightMin);
    negScore = componentSideSpreadScore(image, queue, count, cx, cy, axisCos, axisSin, -1.0, negExtent, brightMin);
    if ((posScore >= 1.0e8) || (negScore >= 1.0e8)) return 0;

    if (NULL != outAxisDeg) *outAxisDeg = angleDegFromRad(axis);
    if (NULL != outOrientDeg) *outOrientDeg = angleDegFromRad((posScore <= negScore) ? axis : (axis + BINARYCC_PI));
    if (NULL != outScorePos) *outScorePos = posScore;
    if (NULL != outScoreNeg) *outScoreNeg = negScore;
    if (NULL != outConfidence)
    {
        double denom = fabs(posScore) + fabs(negScore) + 1.0e-6;
        double confidence = fabs(posScore - negScore) / denom;
        if (confidence < 0.0) confidence = 0.0;
        if (confidence > 1.0) confidence = 1.0;
        *outConfidence = confidence;
    }
    return 1;
}

static void computeRayBalanceOrientation(
    const BinaryCcImage* image,
    const uint32_t* queue,
    uint32_t count,
    double cx,
    double cy,
    double covXX,
    double covYY,
    double covXY,
    uint32_t orientationBrightMin,
    double* outAxisDeg,
    double* outOrientDeg,
    double* outConfidence,
    double* outScorePos,
    double* outScoreNeg)
{
    /*
     * NOTE(P3 fidelity): orientationBrightMin>0 时走 computeBrightCoreOrientation, 与固件
     * om_binarycc.c 的 binaryCcSideSpreadScore 一致, 属保真路径(默认配置走此)。
     * 下方 brightMin==0 的 ray-balance/cone 打分为 PC 实验路径, 固件无对应实现
     * (固件仅按 extent 给 0/1 置信), 不得用作 sim↔firmware 保真依据。
     */
    double axis = 0.5 * atan2(2.0 * covXY, covXX - covYY) + (0.5 * BINARYCC_PI);
    double axisCos = cos(axis);
    double axisSin = sin(axis);
    double posExtent = 0.0;
    double negExtent = 0.0;
    double minExtent;
    double halfExtent;
    double coneWidth;
    uint32_t rayRadius;
    double posScore;
    double negScore;

    if (NULL != outAxisDeg) *outAxisDeg = angleDegFromRad(axis);
    if (NULL != outOrientDeg) *outOrientDeg = angleDegFromRad(axis);
    if (NULL != outConfidence) *outConfidence = 0.0;
    if (NULL != outScorePos) *outScorePos = 0.0;
    if (NULL != outScoreNeg) *outScoreNeg = 0.0;
    if ((NULL == image) || (NULL == queue) || (0u == count)) return;
    if (orientationBrightMin > 0u)
    {
        if (computeBrightCoreOrientation(image, queue, count, orientationBrightMin,
                outAxisDeg, outOrientDeg, outConfidence,
                outScorePos, outScoreNeg))
        {
            return;
        }
        return;
    }

    for (uint32_t i = 0u; i < count; i++)
    {
        double x = (double) (queue[i] % image->width);
        double y = (double) (queue[i] / image->width);
        double dx = x - cx;
        double dy = y - cy;
        double t = dx * axisCos + dy * axisSin;
        if (t > posExtent) posExtent = t;
        if (-t > negExtent) negExtent = -t;
    }
    if ((posExtent <= 1.0) || (negExtent <= 1.0)) return;

    minExtent = (posExtent < negExtent) ? posExtent : negExtent;
    halfExtent = (posExtent > negExtent) ? posExtent : negExtent;
    coneWidth = 0.24 * minExtent;
    if (coneWidth < 1.5) coneWidth = 1.5;
    rayRadius = (halfExtent < 24.0) ? 1u : 2u;

    posScore = componentSideScore(image, queue, count, cx, cy, axisCos, axisSin, 1.0, posExtent, coneWidth, rayRadius);
    negScore = componentSideScore(image, queue, count, cx, cy, axisCos, axisSin, -1.0, negExtent, coneWidth, rayRadius);

    if (NULL != outScorePos) *outScorePos = posScore;
    if (NULL != outScoreNeg) *outScoreNeg = negScore;
    if (NULL != outOrientDeg) *outOrientDeg = angleDegFromRad((posScore >= negScore) ? axis : (axis + BINARYCC_PI));
    if (NULL != outConfidence)
    {
        double denom = fabs(posScore) + fabs(negScore) + 1.0e-6;
        double confidence = fabs(posScore - negScore) / denom;
        if (confidence < 0.0) confidence = 0.0;
        if (confidence > 1.0) confidence = 1.0;
        *outConfidence = confidence;
    }
}


static int componentTouchesOrientationBorder(
    const BinaryCcImage* image,
    const BinaryCcComponent* component,
    uint32_t margin)
{
    if ((NULL == image) || (NULL == component) || (0u == margin)) return 0;
    if (component->bboxMinX <= margin) return 1;
    if (component->bboxMinY <= margin) return 1;
    if ((component->bboxMaxX + margin) >= (image->width - 1u)) return 1;
    if ((component->bboxMaxY + margin) >= (image->height - 1u)) return 1;
    return 0;
}

static void finishComponent(
    const BinaryCcImage* image,
    const uint32_t* queue,
    uint32_t queueCount,
    BinaryCcComponent* component,
    double originX,
    double originY,
    double sumX,
    double sumY,
    double sumX2,
    double sumY2,
    double sumXY,
    double sumX3,
    double sumY3,
    double sumX2Y,
    double sumXY2,
    double sumGray,
    uint32_t areaMin,
    uint32_t areaMax,
    const BinaryCcFilterConfig* config)
{
    double area;
    double cx;
    double cy;
    double mu20;
    double mu02;
    double mu11;
    double mu30;
    double mu03;
    double mu21;
    double mu12;
    double covXX;
    double covYY;
    double covXY;
    double trace;
    double delta;
    double lambdaA;
    double lambdaB;
    double bboxArea;

    if ((NULL == component) || (0u == component->area)) return;

    area = (double) component->area;
    cx = sumX / area;
    cy = sumY / area;
    mu20 = sumX2 - (cx * sumX);
    mu02 = sumY2 - (cy * sumY);
    mu11 = sumXY - (cx * sumY);
    mu30 = sumX3 - (3.0 * cx * sumX2) + (3.0 * cx * cx * sumX) - (cx * cx * cx * area);
    mu03 = sumY3 - (3.0 * cy * sumY2) + (3.0 * cy * cy * sumY) - (cy * cy * cy * area);
    mu21 = sumX2Y - (cy * sumX2) - (2.0 * cx * sumXY) + (2.0 * cx * cy * sumX) +
           (cx * cx * sumY) - (cx * cx * cy * area);
    mu12 = sumXY2 - (cx * sumY2) - (2.0 * cy * sumXY) + (2.0 * cx * cy * sumY) +
           (cy * cy * sumX) - (cx * cy * cy * area);

    covXX = mu20 / area;
    covYY = mu02 / area;
    covXY = mu11 / area;
    trace = covXX + covYY;
    delta = sqrt(((covXX - covYY) * (covXX - covYY)) + (4.0 * covXY * covXY));
    lambdaA = (trace + delta) * 0.5;
    lambdaB = (trace - delta) * 0.5;
    if (lambdaA < lambdaB)
    {
        double tmp = lambdaA;
        lambdaA = lambdaB;
        lambdaB = tmp;
    }

    bboxArea = (double) ((component->bboxMaxX - component->bboxMinX + 1u) *
                         (component->bboxMaxY - component->bboxMinY + 1u));

    component->centroidX = originX + cx;
    component->centroidY = originY + cy;
    component->meanBrightness = sumGray / area;
    component->m20 = mu20;
    component->m02 = mu02;
    component->m11 = mu11;
    component->ecc = (lambdaB > 1.0e-9) ? sqrt(lambdaA / lambdaB) : 9999.0;
    component->fillRatio = (bboxArea > 0.0) ? (area / bboxArea) : 0.0;
    computeHu(area, mu20, mu02, mu11, mu30, mu03, mu21, mu12, component->hu);
    component->huDistance = ((NULL != config) && config->huEnabled) ? huMatchDistance(component->hu, config->huTemplate) : -1.0;
    computeRayBalanceOrientation(image, queue, queueCount, component->centroidX, component->centroidY, covXX, covYY, covXY,
        ((NULL != config) ? config->orientationBrightMin : 0u),
        &component->axisOrientationDeg, &component->orientationDeg,
        &component->orientationConfidence,
        &component->orientationScorePos, &component->orientationScoreNeg);
    component->orientationEdgeClipped = ((NULL != config) &&
                                            componentTouchesOrientationBorder(image, component, config->orientationBorderMargin))
                                            ? 1
                                            : 0;
    if (component->orientationEdgeClipped)
    {
        component->orientationConfidence = 0.0;
    }

    component->accepted = 1;
    component->rejectReason = "accepted";
    if (component->area < areaMin)
    {
        component->accepted = 0;
        component->rejectReason = "area_low";
    }
    else if ((areaMax > 0u) && (component->area > areaMax))
    {
        component->accepted = 0;
        component->rejectReason = "area_high";
    }
    else if ((NULL != config) && (config->brightnessMin > 0.0) &&
             (component->meanBrightness < config->brightnessMin))
    {
        component->accepted = 0;
        component->rejectReason = "brightness_low";
    }
    else if ((NULL != config) && (config->eccMax > 0.0) && (component->ecc > config->eccMax))
    {
        component->accepted = 0;
        component->rejectReason = "ecc_high";
    }
    else if ((NULL != config) && (config->fillMin > 0.0) && (component->fillRatio < config->fillMin))
    {
        component->accepted = 0;
        component->rejectReason = "fill_low";
    }
    else if ((NULL != config) && config->huEnabled && (config->huMax > 0.0) &&
             (component->huDistance > config->huMax))
    {
        component->accepted = 0;
        component->rejectReason = "hu_high";
    }
    /*
     * P2: 固件 om_binarycc.c 从不因朝向置信度/范围否决候选(低置信只影响朝向发布，
     * 不使位置目标失效)。为对齐固件候选接受语义, 此处不再用
     * orientationConfidence / orientationRange 门控 accepted; orientationConfidence
     * 与 orientationDeg 仍在 JSON 中上报, 交由下游 Python 选择/发布环节自行处理。
     */
}

static void maybeStoreComponent(BinaryCcComponent* component, uint32_t* componentCount, uint32_t* overflowCount)
{
    uint32_t replaceIndex = BINARYCC_MAX_COMPONENTS;

    if ((NULL == component) || (NULL == componentCount) || (NULL == overflowCount)) return;

    if (*componentCount < BINARYCC_MAX_COMPONENTS)
    {
        g_components[(*componentCount)++] = *component;
        return;
    }

    (*overflowCount)++;
    for (uint32_t i = 0u; i < BINARYCC_MAX_COMPONENTS; i++)
    {
        const BinaryCcComponent* stored = &g_components[i];
        if ((!stored->accepted && component->accepted) ||
            ((stored->accepted == component->accepted) && (stored->area < component->area)))
        {
            replaceIndex = i;
            break;
        }
    }

    if (replaceIndex < BINARYCC_MAX_COMPONENTS)
    {
        g_components[replaceIndex] = *component;
    }
}

static BinaryCcDetectStats detectComponents(
    const BinaryCcImage* image,
    uint32_t areaMin,
    uint32_t areaMax,
    const BinaryCcFilterConfig* config)
{
    BinaryCcDetectStats stats = {0u, 0u, 0u};
    uint32_t componentCount = 0u;
    uint32_t overflowCount = 0u;

    if ((NULL == image) || (NULL == image->pixels)) return stats;

    memset(g_visitedBuffer, 0, image->size);
    memset(g_components, 0, sizeof(g_components));

    for (uint32_t index = 0u; index < image->size; index++)
    {
        uint32_t head;
        uint32_t tail;
        BinaryCcComponent component;
        double sumX = 0.0;
        double sumY = 0.0;
        double sumX2 = 0.0;
        double sumY2 = 0.0;
        double sumXY = 0.0;
        double sumX3 = 0.0;
        double sumY3 = 0.0;
        double sumX2Y = 0.0;
        double sumXY2 = 0.0;
        double sumGray = 0.0;

        if ((BINARYCC_WHITE != g_maskBuffer[index]) || (0u != g_visitedBuffer[index])) continue;

        memset(&component, 0, sizeof(component));
        component.label = stats.totalCount + 1u;
        component.bboxMinX = image->width;
        component.bboxMinY = image->height;
        component.bboxMaxX = 0u;
        component.bboxMaxY = 0u;
        component.rejectReason = "accepted";

        head = 0u;
        tail = 0u;
        g_queue[tail++] = index;
        g_visitedBuffer[index] = 1u;
        /* P1: 以种子像素为原点累加相对坐标(中心矩平移不变)，与固件 float 路径结构对齐 */
        uint32_t originX = index % image->width;
        uint32_t originY = index / image->width;

        while (head < tail)
        {
            uint32_t current = g_queue[head++];
            uint32_t x = current % image->width;
            uint32_t y = current / image->width;
            uint32_t gray = (uint32_t) image->pixels[current];
            double xd = (double) x - (double) originX;
            double yd = (double) y - (double) originY;

            component.area++;
            if (x < component.bboxMinX) component.bboxMinX = x;
            if (y < component.bboxMinY) component.bboxMinY = y;
            if (x > component.bboxMaxX) component.bboxMaxX = x;
            if (y > component.bboxMaxY) component.bboxMaxY = y;

            sumX += xd;
            sumY += yd;
            sumX2 += xd * xd;
            sumY2 += yd * yd;
            sumXY += xd * yd;
            sumX3 += xd * xd * xd;
            sumY3 += yd * yd * yd;
            sumX2Y += xd * xd * yd;
            sumXY2 += xd * yd * yd;
            sumGray += (double) gray;

            for (int dy = -1; dy <= 1; dy++)
            {
                for (int dx = -1; dx <= 1; dx++)
                {
                    int nx;
                    int ny;
                    uint32_t next;

                    if ((0 == dx) && (0 == dy)) continue;
                    nx = (int) x + dx;
                    ny = (int) y + dy;
                    if ((nx < 0) || (ny < 0) || (nx >= (int) image->width) || (ny >= (int) image->height)) continue;

                    next = (uint32_t) ny * image->width + (uint32_t) nx;
                    if ((BINARYCC_WHITE == g_maskBuffer[next]) && (0u == g_visitedBuffer[next]))
                    {
                        g_visitedBuffer[next] = 1u;
                        g_queue[tail++] = next;
                    }
                }
            }
        }

        stats.totalCount++;
        finishComponent(image, g_queue, tail, &component, (double) originX, (double) originY,
            sumX, sumY, sumX2, sumY2, sumXY, sumX3, sumY3,
            sumX2Y, sumXY2, sumGray, areaMin, areaMax, config);
        maybeStoreComponent(&component, &componentCount, &overflowCount);
    }

    stats.storedCount = componentCount;
    stats.overflowCount = overflowCount;
    return stats;
}

static uint32_t countAccepted(uint32_t componentCount)
{
    uint32_t count = 0u;

    for (uint32_t i = 0u; i < componentCount; i++)
    {
        if (g_components[i].accepted) count++;
    }
    return count;
}

static const char* getArgValue(int argc, char* argv[], const char* key)
{
    for (int i = 1; i + 1 < argc; i++)
    {
        if (0 == strcmp(argv[i], key)) return argv[i + 1];
    }
    return NULL;
}

static int hasArg(int argc, char* argv[], const char* key)
{
    for (int i = 1; i < argc; i++)
    {
        if (0 == strcmp(argv[i], key)) return 1;
    }
    return 0;
}

static uint32_t parseU32(const char* text, uint32_t fallback)
{
    char* endPtr = NULL;
    unsigned long value;

    if (NULL == text) return fallback;
    errno = 0;
    value = strtoul(text, &endPtr, 10);
    if ((0 != errno) || (endPtr == text) || ('\0' != *endPtr)) return fallback;
    return (uint32_t) value;
}

static double parseDouble(const char* text, double fallback)
{
    char* endPtr = NULL;
    double value;

    if (NULL == text) return fallback;
    errno = 0;
    value = strtod(text, &endPtr);
    if ((0 != errno) || (endPtr == text) || ('\0' != *endPtr)) return fallback;
    return value;
}

static int parseDoubleList7(const char* text, double outValues[7])
{
    const char* p = text;

    if ((NULL == text) || (NULL == outValues)) return 0;

    for (uint32_t i = 0u; i < 7u; i++)
    {
        char* endPtr = NULL;
        double value;

        while ((' ' == *p) || ('\t' == *p) || (',' == *p) || (';' == *p)) p++;
        errno = 0;
        value = strtod(p, &endPtr);
        if ((0 != errno) || (endPtr == p)) return 0;
        outValues[i] = value;
        p = endPtr;
    }

    while ((' ' == *p) || ('\t' == *p) || (',' == *p) || (';' == *p)) p++;
    return ('\0' == *p) ? 1 : 0;
}

static int parseBool(const char* text, int fallback)
{
    if (NULL == text) return fallback;
    if ((0 == strcmp(text, "on")) || (0 == strcmp(text, "true")) || (0 == strcmp(text, "1"))) return 1;
    if ((0 == strcmp(text, "off")) || (0 == strcmp(text, "false")) || (0 == strcmp(text, "0"))) return 0;
    return fallback;
}

static void jsonEscape(FILE* fp, const char* text)
{
    if (NULL == text) return;
    for (const char* p = text; '\0' != *p; p++)
    {
        if (('"' == *p) || ('\\' == *p)) fputc('\\', fp);
        fputc(*p, fp);
    }
}

static void printJsonStringField(FILE* fp, const char* name, const char* value)
{
    fprintf(fp, "\"%s\":\"", name);
    jsonEscape(fp, (NULL != value) ? value : "");
    fputc('"', fp);
}

static void printResult(
    FILE* fp,
    const char* inputPath,
    const char* scene,
    const char* capture,
    const char* frame,
    const BinaryCcImage* image,
    uint32_t low,
    uint32_t high,
    uint32_t areaMin,
    uint32_t areaMax,
    const BinaryCcFilterConfig* config,
    int rotate,
    BinaryCcDetectStats stats)
{
    fprintf(fp, "{");
    printJsonStringField(fp, "input", inputPath);
    fprintf(fp, ",");
    printJsonStringField(fp, "scene", scene);
    fprintf(fp, ",");
    printJsonStringField(fp, "capture", capture);
    fprintf(fp, ",");
    printJsonStringField(fp, "frame", frame);
    fprintf(fp,
        ",\"width\":%u,\"height\":%u,\"low\":%u,\"high\":%u,\"areaMin\":%u,\"areaMax\":%u,"
        "\"brightnessMin\":%.6f,\"eccMax\":%.6f,\"fillMin\":%.6f,\"huEnabled\":%s,\"huMax\":%.6f,"
        "\"orientationConfidenceMin\":%.6f,\"orientationBrightMin\":%u,\"orientationBorderMargin\":%u,\"orientationRangeEnabled\":%s,"
        "\"orientationMinDeg\":%.6f,\"orientationMaxDeg\":%.6f,\"rotate180\":%s",
        image->width, image->height, low, high, areaMin, areaMax,
        (NULL != config) ? config->brightnessMin : 0.0,
        (NULL != config) ? config->eccMax : 0.0,
        (NULL != config) ? config->fillMin : 0.0,
        ((NULL != config) && config->huEnabled) ? "true" : "false",
        (NULL != config) ? config->huMax : 0.0,
        (NULL != config) ? config->orientationConfidenceMin : 0.0,
        (NULL != config) ? config->orientationBrightMin : 0u,
        (NULL != config) ? config->orientationBorderMargin : 0u,
        ((NULL != config) && config->orientationRangeEnabled) ? "true" : "false",
        (NULL != config) ? config->orientationMinDeg : 0.0,
        (NULL != config) ? config->orientationMaxDeg : 0.0,
        rotate ? "true" : "false");
    if ((NULL != config) && config->huEnabled)
    {
        fprintf(fp, ",\"huTemplate\":[%.12e,%.12e,%.12e,%.12e,%.12e,%.12e,%.12e]",
            config->huTemplate[0], config->huTemplate[1], config->huTemplate[2], config->huTemplate[3],
            config->huTemplate[4], config->huTemplate[5], config->huTemplate[6]);
    }
    fprintf(fp,
        ",\"componentCount\":%u,\"storedComponentCount\":%u,\"componentOverflowCount\":%u,"
        "\"acceptedCount\":%u,\"candidates\":[",
        stats.totalCount, stats.storedCount, stats.overflowCount, countAccepted(stats.storedCount));

    for (uint32_t i = 0u; i < stats.storedCount; i++)
    {
        const BinaryCcComponent* c = &g_components[i];
        if (i > 0u) fprintf(fp, ",");
        fprintf(fp,
            "{\"label\":%u,\"accepted\":%s,\"rejectReason\":\"%s\",\"area\":%u,"
            "\"bbox\":[%u,%u,%u,%u],\"centroid\":[%.6f,%.6f],\"meanBrightness\":%.6f,"
            "\"m20\":%.6f,\"m02\":%.6f,\"m11\":%.6f,\"ecc\":%.6f,\"fillRatio\":%.6f,"
            "\"axisOrientationDeg\":%.6f,\"orientationDeg\":%.6f,\"orientationConfidence\":%.6f,"
            "\"orientationScorePos\":%.6f,\"orientationScoreNeg\":%.6f,\"orientationEdgeClipped\":%s,\"huDistance\":%.6f,"
            "\"hu\":[%.12e,%.12e,%.12e,%.12e,%.12e,%.12e,%.12e]}",
            c->label, c->accepted ? "true" : "false", c->rejectReason, c->area, c->bboxMinX,
            c->bboxMinY, c->bboxMaxX, c->bboxMaxY, c->centroidX, c->centroidY, c->meanBrightness,
            c->m20, c->m02, c->m11, c->ecc, c->fillRatio, c->axisOrientationDeg, c->orientationDeg,
            c->orientationConfidence, c->orientationScorePos, c->orientationScoreNeg,
            c->orientationEdgeClipped ? "true" : "false", c->huDistance,
            c->hu[0], c->hu[1], c->hu[2], c->hu[3], c->hu[4], c->hu[5], c->hu[6]);
    }

    fprintf(fp, "]}\n");
}

static void printUsage(FILE* fp)
{
    fprintf(fp,
        "Usage: native_binarycc --input frame.pgm --low N --high N [options]\n"
        "Options:\n"
        "  --scene NAME          Scene label, e.g. chevron or beacon.\n"
        "  --capture NAME        Capture directory/name label.\n"
        "  --frame NAME          Frame id stored in JSON output.\n"
        "  --rotate180 on|off    Match core0/core1 image.c 180-degree frame reversal.\n"
        "  --area-min N          Minimum connected component area, default 1.\n"
        "  --area-max N          Maximum connected component area, default 0 means unlimited.\n"
        "  --brightness-min V    Minimum component mean gray, default 0 disables.\n"
        "  --ecc-max V           Maximum moment eccentricity ratio, default 0 disables.\n"
        "  --fill-min V          Minimum area/bbox fill ratio, default 0 disables.\n"
        "  --hu-template LIST    7 comma-separated Hu values, enables Hu matching.\n"
        "  --hu-max V            Maximum Hu distance, default 0 disables Hu reject.\n"
        "  --orientation-confidence-min V  Minimum orientation confidence, default 0 disables.\n"
        "  --orientation-bright-min N      Use bright-core pixels for tip orientation, default 0 disables.\n"
        "  --orientation-border-margin N  Mark edge-clipped orientation confidence as 0.\n"
        "  --orientation-min-deg V         Orientation range lower bound.\n"
        "  --orientation-max-deg V         Orientation range upper bound.\n"
        "  --mask-out path.pgm   Write threshold mask PGM.\n");
}

int main(int argc, char* argv[])
{
    const char* inputPath = getArgValue(argc, argv, "--input");
    const char* maskPath = getArgValue(argc, argv, "--mask-out");
    const char* scene = getArgValue(argc, argv, "--scene");
    const char* capture = getArgValue(argc, argv, "--capture");
    const char* frame = getArgValue(argc, argv, "--frame");
    const char* huTemplateText = getArgValue(argc, argv, "--hu-template");
    uint32_t low = parseU32(getArgValue(argc, argv, "--low"), 40u);
    uint32_t high = parseU32(getArgValue(argc, argv, "--high"), 240u);
    uint32_t areaMin = parseU32(getArgValue(argc, argv, "--area-min"), 1u);
    uint32_t areaMax = parseU32(getArgValue(argc, argv, "--area-max"), 0u);
    BinaryCcFilterConfig config;
    int rotate = parseBool(getArgValue(argc, argv, "--rotate180"), 0);
    BinaryCcImage image = {0};
    BinaryCcDetectStats detectStats;

    memset(&config, 0, sizeof(config));
    config.brightnessMin = parseDouble(getArgValue(argc, argv, "--brightness-min"), 0.0);
    config.eccMax = parseDouble(getArgValue(argc, argv, "--ecc-max"), 0.0);
    config.fillMin = parseDouble(getArgValue(argc, argv, "--fill-min"), 0.0);
    config.huMax = parseDouble(getArgValue(argc, argv, "--hu-max"), 0.0);
    config.orientationConfidenceMin = parseDouble(getArgValue(argc, argv, "--orientation-confidence-min"), 0.0);
    config.orientationBrightMin = parseU32(getArgValue(argc, argv, "--orientation-bright-min"), 0u);
    if (config.orientationBrightMin > 255u) config.orientationBrightMin = 255u;
    config.orientationBorderMargin = parseU32(getArgValue(argc, argv, "--orientation-border-margin"), 0u);
    config.orientationMinDeg = parseDouble(getArgValue(argc, argv, "--orientation-min-deg"), 0.0);
    config.orientationMaxDeg = parseDouble(getArgValue(argc, argv, "--orientation-max-deg"), 0.0);
    config.orientationRangeEnabled = (hasArg(argc, argv, "--orientation-min-deg") &&
                                         hasArg(argc, argv, "--orientation-max-deg"))
                                         ? 1
                                         : 0;
    if (NULL != huTemplateText)
    {
        if (!parseDoubleList7(huTemplateText, config.huTemplate))
        {
            fprintf(stderr, "invalid --hu-template, expected 7 comma-separated values\n");
            return 2;
        }
        config.huEnabled = 1;
    }

    if (hasArg(argc, argv, "--help") || (NULL == inputPath))
    {
        printUsage((NULL == inputPath) ? stderr : stdout);
        return (NULL == inputPath) ? 2 : 0;
    }

    if (low > 255u) low = 255u;
    if (high > 255u) high = 255u;
    if (low > high)
    {
        fprintf(stderr, "invalid thresholds: low must be <= high\n");
        return 2;
    }

    if (!readPgm(inputPath, &image))
    {
        fprintf(stderr, "failed to read PGM: %s\n", inputPath);
        return 3;
    }

    if (rotate) rotate180(&image);
    thresholdImage(&image, low, high);
    detectStats = detectComponents(&image, areaMin, areaMax, &config);

    if ((NULL != maskPath) && !writePgm(maskPath, g_maskBuffer, image.width, image.height))
    {
        fprintf(stderr, "failed to write mask PGM: %s\n", maskPath);
        return 4;
    }

    printResult(stdout, inputPath, scene, capture, frame, &image, low, high, areaMin, areaMax,
        &config, rotate, detectStats);
    return 0;
}
