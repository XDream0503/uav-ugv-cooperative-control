#ifndef OM_CONTOUR_GEOMETRY_IMPL_H
#define OM_CONTOUR_GEOMETRY_IMPL_H

/*
 * om_contour.c 单翻译单元实现片段：BFS、ray-balance 朝向与 Hu 数学内核。
 * 依赖 om_contour.c 的私有类型、宏和状态，只允许在该文件原内部实现位置包含一次。
 */

static inline uint16_t eightNeighborhoodIterativeCall(const u8Image* obj, uint16_t startX, uint16_t startY, uint32_t genTag, CONTOUR_DATA_STRUCT* contour, float* outMxx, float* outMyy, float* outMxy, float* outM30, float* outM03, float* outM21, float* outM12, float* outOrientation, float* outOrientConfidence)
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

        /* ^ 尖端朝向: 主轴由二阶矩给出, 尖端由质心射线两侧几何评分决定。
         * 尖端侧远端像素应沿主轴收敛, 反向开口侧远端像素离轴发散。
         */
        *outOrientation = contourComputeRayBalanceOrientation(obj, genTag, contourQueue, tail,
            meanX, meanY, *outMxx, *outMyy, *outMxy, outOrientConfidence);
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
        *outOrientConfidence = 0.0f;
    }

    return endpointCount;
}

static float contourComputeRayBalanceOrientation(const u8Image* obj, uint32_t genTag, const uint32_t* queue, uint16_t count, float meanX, float meanY, float mxx, float myy, float mxy, float* outConfidence)
{
    float theta = 0.5f * atan2f(2.0f * mxy, mxx - myy);
    float axis = wrapToPi(theta + HALF_PI);
    if (count == 0u)
    {
        *outConfidence = 0.0f;
        return axis;
    }

    float axisC = cosf(axis);
    float axisS = sinf(axis);
    float posExtent = 0.0f;
    float negExtent = 0.0f;

    for (uint16_t i = 0u; i < count; i++)
    {
        uint16_t x = (uint16_t) (queue[i] & 0xFFFFu);
        uint16_t y = (uint16_t) (queue[i] >> 16);
        float dx = (float) x - meanX;
        float dy = (float) y - meanY;
        float t = dx * axisC + dy * axisS;
        if (t > posExtent) posExtent = t;
        if (-t > negExtent) negExtent = -t;
    }

    if (posExtent <= 1.0f || negExtent <= 1.0f)
    {
        *outConfidence = 0.0f;
        return axis;
    }

    float halfExtent = (posExtent > negExtent) ? posExtent : negExtent;
    float minExtent = (posExtent < negExtent) ? posExtent : negExtent;
    float coneWidth = CONTOUR_RAY_CONE_RATIO * minExtent;
    if (coneWidth < CONTOUR_RAY_CONE_MIN) coneWidth = CONTOUR_RAY_CONE_MIN;
    uint8_t rayRadius = (halfExtent < CONTOUR_RAY_RADIUS_SPLIT) ? 1u : 2u;

    float posScore = contourRayBalanceSideScore(obj, genTag, queue, count, meanX, meanY, axisC, axisS, 1u, posExtent, coneWidth, rayRadius);
    float negScore = contourRayBalanceSideScore(obj, genTag, queue, count, meanX, meanY, axisC, axisS, 0u, negExtent, coneWidth, rayRadius);
    float denom = fabsf(posScore) + fabsf(negScore) + 1e-6f;
    float confidence = fabsf(posScore - negScore) / denom;
    if (confidence > 1.0f) confidence = 1.0f;
    *outConfidence = confidence;

    return (posScore >= negScore) ? axis : wrapToPi(axis + PI);
}

static float contourRayBalanceSideScore(const u8Image* obj, uint32_t genTag, const uint32_t* queue, uint16_t count, float meanX, float meanY, float axisC, float axisS, uint8_t positiveSide, float extent, float coneWidth, uint8_t rayRadius)
{
    float farStart = CONTOUR_RAY_FAR_START_RATIO * extent;
    float farEnd = CONTOUR_RAY_FAR_END_RATIO * extent;
    float coneScore = 0.0f;
    uint16_t nearCount = 0u;
    uint16_t farTotal = 0u;
    float offAxisPenalty = 0.0f;
    float sign = positiveSide ? 1.0f : -1.0f;

    for (uint16_t i = 0u; i < count; i++)
    {
        uint16_t x = (uint16_t) (queue[i] & 0xFFFFu);
        uint16_t y = (uint16_t) (queue[i] >> 16);
        float dx = (float) x - meanX;
        float dy = (float) y - meanY;
        float t = dx * axisC + dy * axisS;
        float p = -dx * axisS + dy * axisC;
        float signedT = sign * t;
        if (signedT < farStart) continue;

        farTotal++;
        float absP = fabsf(p);
        float farWeight = signedT / (extent + 1e-6f);
        if (farWeight > 1.0f) farWeight = 1.0f;
        if (absP <= coneWidth)
        {
            nearCount++;
            coneScore += (1.0f - absP / coneWidth) * (0.5f + 0.5f * farWeight);
        }
        else
        {
            float off = absP / coneWidth;
            if (off > 3.0f) off = 3.0f;
            offAxisPenalty += off * CONTOUR_RAY_OFF_PENALTY;
        }
    }

    float rayHits = 0.0f;
    int32_t steps = (int32_t) (farEnd - farStart) + 1;
    if (steps < 1) steps = 1;
    for (int32_t i = 0; i < steps; i++)
    {
        float ratio = (steps > 1) ? ((float) i / (float) (steps - 1)) : 0.0f;
        float d = farStart + (farEnd - farStart) * ratio;
        int32_t rx = contourRoundToInt(meanX + sign * axisC * d);
        int32_t ry = contourRoundToInt(meanY + sign * axisS * d);
        if (contourRayHasTaggedPixel(obj, genTag, rx, ry, rayRadius))
        {
            rayHits += 0.5f + 0.5f * (d / (extent + 1e-6f));
        }
    }

    float densityNorm = sqrtf((farTotal > 0u) ? (float) farTotal : 1.0f);
    return (CONTOUR_RAY_HIT_WEIGHT * rayHits) + (coneScore / densityNorm) +
           (CONTOUR_RAY_NEAR_WEIGHT * (float) nearCount) - offAxisPenalty;
}

static uint8_t contourRayHasTaggedPixel(const u8Image* obj, uint32_t genTag, int32_t rx, int32_t ry, uint8_t radius)
{
    int32_t r = (int32_t) radius;
    for (int32_t yy = ry - r; yy <= ry + r; yy++)
    {
        if (yy < 0 || (uint32_t) yy >= obj->yLen) continue;
        for (int32_t xx = rx - r; xx <= rx + r; xx++)
        {
            if (xx < 0 || (uint32_t) xx >= obj->xLen) continue;
            uint32_t idx = (uint32_t) yy * obj->xLen + (uint32_t) xx;
            if (inContourMap[idx] == genTag) return 1u;
        }
    }
    return 0u;
}

static int32_t contourRoundToInt(float v)
{
    return (v >= 0.0f) ? (int32_t) (v + 0.5f) : (int32_t) (v - 0.5f);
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

#endif /* OM_CONTOUR_GEOMETRY_IMPL_H */
