#include "../include/om_internal.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NATIVE_CANNY_MAX_WIDTH 188u
#define NATIVE_CANNY_MAX_HEIGHT 120u
#define NATIVE_CANNY_MAX_PIXELS (NATIVE_CANNY_MAX_WIDTH * NATIVE_CANNY_MAX_HEIGHT)

static uint8_t g_srcBuffer[NATIVE_CANNY_MAX_PIXELS];
static uint8_t g_blurBuffer[NATIVE_CANNY_MAX_PIXELS];
static uint8_t g_edgeBuffer[NATIVE_CANNY_MAX_PIXELS];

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

        if (ch <= ' ')
        {
            break;
        }

        if (index + 1u >= capacity) return 0;
        buffer[index++] = (char) ch;
    }

    buffer[index] = '\0';
    return 1;
}

static int readPgm(const char* path, u8Image* image)
{
    FILE* fp;
    char token[64];
    long width;
    long height;
    long maxValue;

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

    if ((width <= 0) || (height <= 0) || (maxValue != 255) ||
        ((uint32_t) width > NATIVE_CANNY_MAX_WIDTH) || ((uint32_t) height > NATIVE_CANNY_MAX_HEIGHT))
    {
        fclose(fp);
        return 0;
    }

    if (fread(g_srcBuffer, 1u, (size_t) ((uint32_t) width * (uint32_t) height), fp) != (size_t) ((uint32_t) width * (uint32_t) height))
    {
        fclose(fp);
        return 0;
    }

    fclose(fp);

    image->ptr = g_srcBuffer;
    image->xLen = (uint32_t) width;
    image->yLen = (uint32_t) height;
    image->size = (uint32_t) width * (uint32_t) height;
    return 1;
}

static int writePgm(const char* path, const uint8_t* pixels, uint32_t width, uint32_t height)
{
    FILE* fp;

    if ((NULL == path) || (NULL == pixels) || (0u == width) || (0u == height)) return 0;

    fp = fopen(path, "wb");
    if (NULL == fp) return 0;

    if (fprintf(fp, "P5\n%u %u\n255\n", width, height) < 0)
    {
        fclose(fp);
        return 0;
    }

    if (fwrite(pixels, 1u, (size_t) (width * height), fp) != (size_t) (width * height))
    {
        fclose(fp);
        return 0;
    }

    fclose(fp);
    return 1;
}

static uint32_t countWhitePixels(const uint8_t* pixels, uint32_t width, uint32_t height)
{
    uint32_t count = 0u;

    if ((NULL == pixels) || (0u == width) || (0u == height)) return 0u;

    for (uint32_t i = 0u; i < (width * height); i++)
    {
        if (WHITE == pixels[i]) count++;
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

static uint32_t parseU32(const char* text, uint32_t fallback)
{
    char* endPtr = NULL;
    unsigned long value;

    if (NULL == text) return fallback;
    errno = 0;
    value = strtoul(text, &endPtr, 10);
    if ((0 != errno) || (endPtr == text)) return fallback;
    return (uint32_t) value;
}

static uint16_t parseU16(const char* text, uint16_t fallback)
{
    uint32_t value = parseU32(text, (uint32_t) fallback);
    if (value > 65535u) return fallback;
    return (uint16_t) value;
}

int main(int argc, char* argv[])
{
    const char* inputPath = getArgValue(argc, argv, "--input");
    const char* blurPath = getArgValue(argc, argv, "--blur-out");
    const char* edgePath = getArgValue(argc, argv, "--edge-out");
    const char* statsPath = getArgValue(argc, argv, "--stats-out");
    uint32_t startX = parseU32(getArgValue(argc, argv, "--start-x"), 0u);
    uint32_t startY = parseU32(getArgValue(argc, argv, "--start-y"), 0u);
    uint32_t endX = parseU32(getArgValue(argc, argv, "--end-x"), 0u);
    uint32_t endY = parseU32(getArgValue(argc, argv, "--end-y"), 0u);
    float sigma = 0.75f;
    uint16_t thresholdLow = 150u;
    uint16_t thresholdHigh = 200u;
    u8Image srcImage = {0};
    u8Image blurImage = {g_blurBuffer, 0u, 0u, 0u};
    u8Image edgeImage = {g_edgeBuffer, 0u, 0u, 0u};

    if (NULL == inputPath)
    {
        fprintf(stderr, "missing --input\n");
        return 2;
    }

    sigma = (float) strtod(getArgValue(argc, argv, "--sigma") ? getArgValue(argc, argv, "--sigma") : "0.75", NULL);
    thresholdLow = parseU16(getArgValue(argc, argv, "--low"), 150u);
    thresholdHigh = parseU16(getArgValue(argc, argv, "--high"), 200u);

    if (!readPgm(inputPath, &srcImage))
    {
        fprintf(stderr, "failed to read input pgm: %s\n", inputPath);
        return 3;
    }

    blurImage.xLen = srcImage.xLen;
    blurImage.yLen = srcImage.yLen;
    blurImage.size = srcImage.size;
    edgeImage.xLen = srcImage.xLen;
    edgeImage.yLen = srcImage.yLen;
    edgeImage.size = srcImage.size;

    if (0u == endX) endX = srcImage.xLen - 1u;
    if (0u == endY) endY = srcImage.yLen - 1u;

    cannyInit(&srcImage, sigma, startX, startY, endX, endY, thresholdLow, thresholdHigh);
    cannyEdgeDetection(&srcImage, &blurImage, &edgeImage);

    if ((NULL != blurPath) && !writePgm(blurPath, blurImage.ptr, blurImage.xLen, blurImage.yLen))
    {
        fprintf(stderr, "failed to write blur output: %s\n", blurPath);
        return 4;
    }
    if ((NULL != edgePath) && !writePgm(edgePath, edgeImage.ptr, edgeImage.xLen, edgeImage.yLen))
    {
        fprintf(stderr, "failed to write edge output: %s\n", edgePath);
        return 5;
    }

    if (NULL != statsPath)
    {
        uint32_t edgePixels = countWhitePixels(edgeImage.ptr, edgeImage.xLen, edgeImage.yLen);
        FILE* fp = fopen(statsPath, "w");
        if (NULL == fp)
        {
            fprintf(stderr, "failed to write stats: %s\n", statsPath);
            return 6;
        }
        fprintf(fp, "{\n");
        fprintf(fp, "  \"width\": %u,\n", srcImage.xLen);
        fprintf(fp, "  \"height\": %u,\n", srcImage.yLen);
        fprintf(fp, "  \"sigma\": %.6f,\n", (double) sigma);
        fprintf(fp, "  \"low\": %u,\n", thresholdLow);
        fprintf(fp, "  \"high\": %u,\n", thresholdHigh);
        fprintf(fp, "  \"edgePixels\": %u\n", edgePixels);
        fprintf(fp, "}\n");
        fclose(fp);
    }

    return 0;
}
