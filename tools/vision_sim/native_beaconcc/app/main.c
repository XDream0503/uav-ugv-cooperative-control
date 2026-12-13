#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BEACONCC_MAX_WIDTH 188u
#define BEACONCC_MAX_HEIGHT 120u
#define BEACONCC_MAX_PIXELS (BEACONCC_MAX_WIDTH * BEACONCC_MAX_HEIGHT)
#define BEACONCC_MAX_COMPONENTS 128u
#define BEACONCC_WHITE 255u

typedef struct
{
    uint8_t* pixels;
    uint32_t width;
    uint32_t height;
    uint32_t size;
} BeaconCcImage;

typedef struct
{
    double huTemplate[7];
    int huEnabled;
    double huMax;
    uint32_t huAreaMin;
    uint32_t areaMin;
    uint32_t areaMax;
    double brightnessMin;
    double peakMin;
    double eccMax;
    double fillMin;
} BeaconCcFilterConfig;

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
    uint32_t peakBrightness;
    double m20;
    double m02;
    double m11;
    double hu[7];
    double huDistance;
    int huEligible;
    double ecc;
    double fillRatio;
    int accepted;
    const char* rejectReason;
} BeaconCcComponent;

typedef struct
{
    uint32_t totalCount;
    uint32_t storedCount;
    uint32_t acceptedCount;
    uint32_t overflowCount;
} BeaconCcDetectStats;

static uint8_t g_srcBuffer[BEACONCC_MAX_PIXELS];
static uint8_t g_maskBuffer[BEACONCC_MAX_PIXELS];
static uint8_t g_visitedBuffer[BEACONCC_MAX_PIXELS];
static uint32_t g_queue[BEACONCC_MAX_PIXELS];
static BeaconCcComponent g_components[BEACONCC_MAX_COMPONENTS];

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

static int readPgm(const char* path, BeaconCcImage* image)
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
        ((uint32_t) width > BEACONCC_MAX_WIDTH) || ((uint32_t) height > BEACONCC_MAX_HEIGHT))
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

    if ((NULL == path) || (NULL == pixels)) return 0;

    fp = fopen(path, "wb");
    if (NULL == fp) return 0;

    fprintf(fp, "P5\n%u %u\n255\n", width, height);
    pixelCount = (size_t) width * (size_t) height;
    if (fwrite(pixels, 1u, pixelCount, fp) != pixelCount)
    {
        fclose(fp);
        return 0;
    }

    fclose(fp);
    return 1;
}

static void thresholdImage(const BeaconCcImage* image, uint32_t low, uint32_t high)
{
    uint32_t i;

    for (i = 0u; i < image->size; i++)
    {
        uint32_t value = (uint32_t) image->pixels[i];
        g_maskBuffer[i] = ((value >= low) && (value <= high)) ? BEACONCC_WHITE : 0u;
    }
}

static double computeEcc(double m20, double m02, double m11)
{
    double trace = m20 + m02;
    double diff = m20 - m02;
    double disc;
    double eigMax;
    double eigMin;

    if (trace <= 0.0) return 1.0;

    disc = sqrt((diff * diff) + (4.0 * m11 * m11));
    eigMax = 0.5 * (trace + disc);
    eigMin = 0.5 * (trace - disc);
    if (eigMin <= 1.0e-9) return 999999.0;
    return eigMax / eigMin;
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
    double c = eta30 - (3.0 * eta12);
    double d = (3.0 * eta21) - eta03;

    outHu[0] = eta20 + eta02;
    outHu[1] = ((eta20 - eta02) * (eta20 - eta02)) + (4.0 * eta11 * eta11);
    outHu[2] = (c * c) + (d * d);
    outHu[3] = (a * a) + (b * b);
    outHu[4] = (c * a * ((a * a) - (3.0 * b * b))) + (d * b * ((3.0 * a * a) - (b * b)));
    outHu[5] = ((eta20 - eta02) * ((a * a) - (b * b))) + (4.0 * eta11 * a * b);
    outHu[6] = (d * a * ((a * a) - (3.0 * b * b))) - (c * b * ((3.0 * a * a) - (b * b)));
}

static double huMatchDistance(const double huA[7], const double huB[7])
{
    static const double weights[7] = {2.0, 2.0, 1.5, 1.5, 0.5, 0.5, 0.02};
    double distance = 0.0;
    uint32_t i;

    for (i = 0u; i < 7u; i++)
    {
        double a = fabs(huA[i]);
        double b = fabs(huB[i]);
        if (a < 1.0e-12) a = 1.0e-12;
        if (b < 1.0e-12) b = 1.0e-12;
        distance += weights[i] * fabs(log(a) - log(b));
    }

    return distance;
}

static void applyFilter(BeaconCcComponent* component, const BeaconCcFilterConfig* cfg)
{
    int shapeEligible = (component->area >= cfg->huAreaMin) ? 1 : 0;

    component->accepted = 0;
    component->rejectReason = "none";

    if (component->area < cfg->areaMin)
    {
        component->rejectReason = "area_low";
        return;
    }

    if ((cfg->areaMax > 0u) && (component->area > cfg->areaMax))
    {
        component->rejectReason = "area_high";
        return;
    }

    if (component->meanBrightness < cfg->brightnessMin)
    {
        component->rejectReason = "brightness_low";
        return;
    }

    if ((double) component->peakBrightness < cfg->peakMin)
    {
        component->rejectReason = "peak_low";
        return;
    }

    if (shapeEligible && (cfg->eccMax > 0.0) && (component->ecc > cfg->eccMax))
    {
        component->rejectReason = "ecc_high";
        return;
    }

    if (shapeEligible && (cfg->fillMin > 0.0) && (component->fillRatio < cfg->fillMin))
    {
        component->rejectReason = "fill_low";
        return;
    }

    if (cfg->huEnabled && component->huEligible && (cfg->huMax > 0.0) && (component->huDistance > cfg->huMax))
    {
        component->rejectReason = "hu_high";
        return;
    }

    component->accepted = 1;
}

static void detectComponent(
    const BeaconCcImage* image,
    uint32_t startX,
    uint32_t startY,
    uint32_t label,
    const BeaconCcFilterConfig* cfg,
    BeaconCcComponent* component)
{
    uint32_t width = image->width;
    uint32_t height = image->height;
    uint32_t head = 0u;
    uint32_t tail = 0u;
    uint64_t sumX = 0u;
    uint64_t sumY = 0u;
    uint64_t sumXX = 0u;
    uint64_t sumYY = 0u;
    uint64_t sumXY = 0u;
    uint64_t sumXXX = 0u;
    uint64_t sumYYY = 0u;
    uint64_t sumXXY = 0u;
    uint64_t sumXYY = 0u;
    uint64_t sumBrightness = 0u;
    uint32_t peak = 0u;

    memset(component, 0, sizeof(*component));
    component->label = label;
    component->bboxMinX = startX;
    component->bboxMaxX = startX;
    component->bboxMinY = startY;
    component->bboxMaxY = startY;

    g_visitedBuffer[(startY * width) + startX] = 1u;
    g_queue[tail++] = (startY << 16) | startX;

    while (head < tail)
    {
        uint32_t packed = g_queue[head++];
        uint32_t x = packed & 0xFFFFu;
        uint32_t y = packed >> 16;
        uint32_t index = (y * width) + x;
        uint32_t brightness = (uint32_t) image->pixels[index];
        int32_t dy;

        component->area++;
        sumX += x;
        sumY += y;
        sumXX += x * x;
        sumYY += y * y;
        sumXY += x * y;
        sumXXX += x * x * x;
        sumYYY += y * y * y;
        sumXXY += x * x * y;
        sumXYY += x * y * y;
        sumBrightness += brightness;
        if (brightness > peak) peak = brightness;

        if (x < component->bboxMinX) component->bboxMinX = x;
        if (x > component->bboxMaxX) component->bboxMaxX = x;
        if (y < component->bboxMinY) component->bboxMinY = y;
        if (y > component->bboxMaxY) component->bboxMaxY = y;

        for (dy = -1; dy <= 1; dy++)
        {
            int32_t dx;
            for (dx = -1; dx <= 1; dx++)
            {
                int32_t nx;
                int32_t ny;
                uint32_t nIndex;

                if ((0 == dx) && (0 == dy)) continue;
                nx = (int32_t) x + dx;
                ny = (int32_t) y + dy;
                if ((nx < 0) || (ny < 0) || ((uint32_t) nx >= width) || ((uint32_t) ny >= height)) continue;

                nIndex = ((uint32_t) ny * width) + (uint32_t) nx;
                if ((BEACONCC_WHITE == g_maskBuffer[nIndex]) && (0u == g_visitedBuffer[nIndex]))
                {
                    g_visitedBuffer[nIndex] = 1u;
                    if (tail < BEACONCC_MAX_PIXELS)
                    {
                        g_queue[tail++] = ((uint32_t) ny << 16) | (uint32_t) nx;
                    }
                }
            }
        }
    }

    if (component->area > 0u)
    {
        double area = (double) component->area;
        double cx = (double) sumX / area;
        double cy = (double) sumY / area;
        double dSumX = (double) sumX;
        double dSumY = (double) sumY;
        double dSumXX = (double) sumXX;
        double dSumYY = (double) sumYY;
        double dSumXY = (double) sumXY;
        double dSumXXX = (double) sumXXX;
        double dSumYYY = (double) sumYYY;
        double dSumXXY = (double) sumXXY;
        double dSumXYY = (double) sumXYY;
        double mu20 = dSumXX - (cx * dSumX);
        double mu02 = dSumYY - (cy * dSumY);
        double mu11 = dSumXY - (cx * dSumY);
        double mu30 = dSumXXX - (3.0 * cx * dSumXX) + (3.0 * cx * cx * dSumX) - (cx * cx * cx * area);
        double mu03 = dSumYYY - (3.0 * cy * dSumYY) + (3.0 * cy * cy * dSumY) - (cy * cy * cy * area);
        double mu21 = dSumXXY - (cy * dSumXX) - (2.0 * cx * dSumXY) + (2.0 * cx * cy * dSumX) +
                      (cx * cx * dSumY) - (cx * cx * cy * area);
        double mu12 = dSumXYY - (cx * dSumYY) - (2.0 * cy * dSumXY) + (2.0 * cx * cy * dSumY) +
                      (cy * cy * dSumX) - (cx * cy * cy * area);
        double bboxArea = (double) ((component->bboxMaxX - component->bboxMinX + 1u) *
                                    (component->bboxMaxY - component->bboxMinY + 1u));

        component->centroidX = cx;
        component->centroidY = cy;
        component->meanBrightness = (double) sumBrightness / area;
        component->peakBrightness = peak;
        component->m20 = mu20;
        component->m02 = mu02;
        component->m11 = mu11;
        component->ecc = computeEcc(mu20 / area, mu02 / area, mu11 / area);
        component->fillRatio = (bboxArea > 0.0) ? (area / bboxArea) : 0.0;
        computeHu(area, mu20, mu02, mu11, mu30, mu03, mu21, mu12, component->hu);
        component->huDistance = cfg->huEnabled ? huMatchDistance(component->hu, cfg->huTemplate) : -1.0;
        component->huEligible = (cfg->huEnabled && (component->area >= cfg->huAreaMin)) ? 1 : 0;
    }

    applyFilter(component, cfg);
}

static BeaconCcDetectStats detectComponents(const BeaconCcImage* image, const BeaconCcFilterConfig* cfg)
{
    BeaconCcDetectStats stats;
    uint32_t label = 0u;
    uint32_t y;

    memset(&stats, 0, sizeof(stats));
    memset(g_visitedBuffer, 0, image->size);

    for (y = 0u; y < image->height; y++)
    {
        uint32_t x;
        for (x = 0u; x < image->width; x++)
        {
            uint32_t index = (y * image->width) + x;
            BeaconCcComponent component;

            if ((BEACONCC_WHITE != g_maskBuffer[index]) || (0u != g_visitedBuffer[index])) continue;

            label++;
            detectComponent(image, x, y, label, cfg, &component);
            stats.totalCount++;
            if (component.accepted) stats.acceptedCount++;

            if (stats.storedCount < BEACONCC_MAX_COMPONENTS)
            {
                g_components[stats.storedCount++] = component;
            }
            else
            {
                stats.overflowCount++;
            }
        }
    }

    return stats;
}

static const char* getArgValue(int argc, char** argv, const char* name)
{
    int i;
    for (i = 1; i < argc - 1; i++)
    {
        if (0 == strcmp(argv[i], name)) return argv[i + 1];
    }
    return NULL;
}

static int hasArg(int argc, char** argv, const char* name)
{
    int i;
    for (i = 1; i < argc; i++)
    {
        if (0 == strcmp(argv[i], name)) return 1;
    }
    return 0;
}

static uint32_t parseU32(const char* text, uint32_t fallback)
{
    char* endPtr = NULL;
    unsigned long value;

    if ((NULL == text) || ('\0' == text[0])) return fallback;
    errno = 0;
    value = strtoul(text, &endPtr, 10);
    if ((0 != errno) || (endPtr == text) || ('\0' != *endPtr)) return fallback;
    return (uint32_t) value;
}

static double parseDouble(const char* text, double fallback)
{
    char* endPtr = NULL;
    double value;

    if ((NULL == text) || ('\0' == text[0])) return fallback;
    errno = 0;
    value = strtod(text, &endPtr);
    if ((0 != errno) || (endPtr == text) || ('\0' != *endPtr) || !isfinite(value)) return fallback;
    return value;
}

static int parseDoubleList7(const char* text, double outValues[7])
{
    const char* p = text;
    uint32_t i;

    if ((NULL == text) || (NULL == outValues)) return 0;

    for (i = 0u; i < 7u; i++)
    {
        char* endPtr = NULL;
        double value;

        while ((' ' == *p) || ('\t' == *p) || (',' == *p) || (';' == *p)) p++;
        errno = 0;
        value = strtod(p, &endPtr);
        if ((0 != errno) || (endPtr == p) || !isfinite(value)) return 0;
        outValues[i] = value;
        p = endPtr;
    }

    while ((' ' == *p) || ('\t' == *p) || (',' == *p) || (';' == *p)) p++;
    return ('\0' == *p) ? 1 : 0;
}

static void jsonEscape(FILE* fp, const char* text)
{
    const char* p;

    if ((NULL == fp) || (NULL == text)) return;
    for (p = text; '\0' != *p; p++)
    {
        if (('"' == *p) || ('\\' == *p)) fputc('\\', fp);
        fputc(*p, fp);
    }
}

static void printComponentJson(FILE* fp, const BeaconCcComponent* component)
{
    uint32_t centerX = (uint32_t) (component->centroidX + 0.5);
    uint32_t centerY = (uint32_t) (component->centroidY + 0.5);

    fprintf(
        fp,
        "{\"label\":%u,\"accepted\":%s,\"rejectReason\":\"%s\","
        "\"centerX\":%u,\"centerY\":%u,\"size\":%u,"
        "\"area\":%u,\"bbox\":[%u,%u,%u,%u],"
        "\"centroidX\":%.6f,\"centroidY\":%.6f,"
        "\"meanBrightness\":%.6f,\"peakBrightness\":%u,"
        "\"m20\":%.9g,\"m02\":%.9g,\"m11\":%.9g,"
        "\"hu\":[%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g],"
        "\"huDistance\":%.9g,\"huEligible\":%s,"
        "\"ecc\":%.9g,\"fillRatio\":%.9g}",
        component->label,
        component->accepted ? "true" : "false",
        component->rejectReason,
        centerX,
        centerY,
        component->area,
        component->area,
        component->bboxMinX,
        component->bboxMinY,
        component->bboxMaxX,
        component->bboxMaxY,
        component->centroidX,
        component->centroidY,
        component->meanBrightness,
        component->peakBrightness,
        component->m20,
        component->m02,
        component->m11,
        component->hu[0],
        component->hu[1],
        component->hu[2],
        component->hu[3],
        component->hu[4],
        component->hu[5],
        component->hu[6],
        component->huDistance,
        component->huEligible ? "true" : "false",
        component->ecc,
        component->fillRatio);
}

static void printResult(
    FILE* fp,
    const char* inputPath,
    const char* scene,
    const char* capture,
    const char* frame,
    const BeaconCcImage* image,
    uint32_t low,
    uint32_t high,
    const BeaconCcFilterConfig* cfg,
    const BeaconCcDetectStats* stats)
{
    uint32_t i;

    fprintf(fp, "{\"input\":\"");
    jsonEscape(fp, inputPath);
    fprintf(fp, "\",\"scene\":\"");
    jsonEscape(fp, scene);
    fprintf(fp, "\",\"capture\":\"");
    jsonEscape(fp, capture);
    fprintf(fp, "\",\"frame\":\"");
    jsonEscape(fp, frame);
    fprintf(
        fp,
        "\","
        "\"targetCore\":\"core1/core3\",\"algorithm\":\"beacon_binarycc_host_mirror\","
        "\"firmwareIntegrated\":true,"
        "\"modelFidelity\":\"recorded-input-replay/production-algorithm-mirror\","
        "\"numericDivergence\":\"host-double-vs-firmware-float\","
        "\"width\":%u,\"height\":%u,\"rotate180\":false,\"low\":%u,\"high\":%u,"
        "\"areaMin\":%u,\"areaMax\":%u,\"brightnessMin\":%.6f,\"peakMin\":%.6f,"
        "\"eccMax\":%.6f,\"fillMin\":%.6f,\"huEnabled\":%s,\"huMax\":%.6f,\"huAreaMin\":%u,"
        "\"componentCount\":%u,\"storedComponentCount\":%u,\"acceptedCount\":%u,"
        "\"componentOverflowCount\":%u,\"candidates\":[",
        image->width,
        image->height,
        low,
        high,
        cfg->areaMin,
        cfg->areaMax,
        cfg->brightnessMin,
        cfg->peakMin,
        cfg->eccMax,
        cfg->fillMin,
        cfg->huEnabled ? "true" : "false",
        cfg->huMax,
        cfg->huAreaMin,
        stats->totalCount,
        stats->storedCount,
        stats->acceptedCount,
        stats->overflowCount);

    for (i = 0u; i < stats->storedCount; i++)
    {
        if (i > 0u) fputc(',', fp);
        printComponentJson(fp, &g_components[i]);
    }

    fprintf(fp, "]}\n");
}

static void printUsage(FILE* fp)
{
    fprintf(
        fp,
        "Usage: native_beaconcc --input frame.pgm --low N --high N [options]\n"
        "Options:\n"
        "  --scene NAME          Scene label, default beacon\n"
        "  --capture NAME        Capture label\n"
        "  --frame ID            Frame id\n"
        "  --area-min N          Minimum component area, default 1\n"
        "  --area-max N          Maximum component area, default 5000\n"
        "  --brightness-min V    Minimum mean brightness, default 0\n"
        "  --peak-min V          Minimum peak brightness, default 0\n"
        "  --ecc-max V           Maximum eccentricity, 0 disables, default 0\n"
        "  --fill-min V          Minimum bbox fill ratio, 0 disables, default 0\n"
        "  --hu-template LIST    7 comma-separated Hu values, enables Hu matching\n"
        "  --hu-max V            Maximum Hu distance, 0 disables reject, default 0\n"
        "  --hu-area-min N       Minimum area for Hu reject, default 4\n"
        "  --mask-out path.pgm   Write threshold mask PGM\n");
}

int main(int argc, char** argv)
{
    const char* inputPath;
    const char* maskOutPath;
    const char* scene;
    const char* capture;
    const char* frame;
    BeaconCcImage image;
    BeaconCcFilterConfig cfg;
    BeaconCcDetectStats stats;
    const char* huTemplateText;
    uint32_t low;
    uint32_t high;

    memset(&cfg, 0, sizeof(cfg));

    if (hasArg(argc, argv, "--help") || hasArg(argc, argv, "-h"))
    {
        printUsage(stdout);
        return 0;
    }

    inputPath = getArgValue(argc, argv, "--input");
    if (NULL == inputPath)
    {
        printUsage(stderr);
        return 2;
    }

    low = parseU32(getArgValue(argc, argv, "--low"), 80u);
    high = parseU32(getArgValue(argc, argv, "--high"), 255u);
    if (low > 255u) low = 255u;
    if (high > 255u) high = 255u;
    if (low > high)
    {
        fprintf(stderr, "invalid thresholds: low must be <= high\n");
        return 2;
    }

    cfg.areaMin = parseU32(getArgValue(argc, argv, "--area-min"), 1u);
    cfg.areaMax = parseU32(getArgValue(argc, argv, "--area-max"), 5000u);
    cfg.brightnessMin = parseDouble(getArgValue(argc, argv, "--brightness-min"), 0.0);
    cfg.peakMin = parseDouble(getArgValue(argc, argv, "--peak-min"), 0.0);
    cfg.eccMax = parseDouble(getArgValue(argc, argv, "--ecc-max"), 0.0);
    cfg.fillMin = parseDouble(getArgValue(argc, argv, "--fill-min"), 0.0);
    cfg.huMax = parseDouble(getArgValue(argc, argv, "--hu-max"), 0.0);
    cfg.huAreaMin = parseU32(getArgValue(argc, argv, "--hu-area-min"), 4u);
    scene = getArgValue(argc, argv, "--scene");
    capture = getArgValue(argc, argv, "--capture");
    frame = getArgValue(argc, argv, "--frame");
    maskOutPath = getArgValue(argc, argv, "--mask-out");
    huTemplateText = getArgValue(argc, argv, "--hu-template");
    if (NULL == scene) scene = "beacon";
    if (NULL == capture) capture = "";
    if (NULL == frame) frame = "";
    if (NULL != huTemplateText)
    {
        if (!parseDoubleList7(huTemplateText, cfg.huTemplate))
        {
            fprintf(stderr, "invalid --hu-template, expected 7 comma-separated values\n");
            return 2;
        }
        cfg.huEnabled = 1;
    }

    if (!readPgm(inputPath, &image))
    {
        fprintf(stderr, "failed to read PGM: %s\n", inputPath);
        return 1;
    }

    thresholdImage(&image, low, high);
    if ((NULL != maskOutPath) && !writePgm(maskOutPath, g_maskBuffer, image.width, image.height))
    {
        fprintf(stderr, "failed to write mask PGM: %s\n", maskOutPath);
        return 1;
    }

    stats = detectComponents(&image, &cfg);
    printResult(stdout, inputPath, scene, capture, frame, &image, low, high, &cfg, &stats);
    return 0;
}
