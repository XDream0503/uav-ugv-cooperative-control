#include "beaconTrack.h"

#include <string.h>

#include "commonDef.h"
#include "configBeaconTrack.h"

/*
 * 时间一致性跟踪实现。逐帧:
 *   1) 全局选取综合 score 最小且满足连续性(距离+面积趋势+面积比)的轨迹-检测对，
 *      关联则平滑更新+hits++，否则 misses++、hits 归零。坐标速度单位 px/frame，
 *      面积速度单位 area pixels/frame。
 *   2) 删除丢失超限的轨迹(已确认容忍 DROP_MISSES，未确认容忍 1 帧)。
 *   3) 未关联的检测生成新轨迹。
 *   4) 输出: 已确认且 misses<=COAST_MISSES 的轨迹(滑行容忍偶发漏检)。
 * 定长数组 + 无动态内存; 纯前台调用(非 ISR)。
 */

static float beaconTrackDist2(float ax, float ay, float bx, float by)
{
    float dx = ax - bx;
    float dy = ay - by;
    return dx * dx + dy * dy;
}

static float beaconTrackAbs(float v)
{
    return (v < 0.0f) ? -v : v;
}

static float beaconTrackMax(float a, float b)
{
    return (a > b) ? a : b;
}

static uint16_t beaconTrackClampCoord(float v, uint16_t maxExclusive)
{
    float maxV = (maxExclusive > 0u) ? (float) (maxExclusive - 1u) : 0.0f;
    v = clampf(v, 0.0f, maxV);
    return (uint16_t) (v + 0.5f);
}

static uint16_t beaconTrackClampSize(float v)
{
    v = clampf(v, 0.0f, (float) OM_BUFFER_SIZE);
    return (uint16_t) (v + 0.5f);
}

static uint8_t beaconTrackIdActive(const beaconTrackerStruct* tracker, uint16_t id)
{
    if (id == 0u) return 1u;
    for (uint16_t t = 0u; t < OM_MAX_OBJECTS; t++)
    {
        if (tracker->tracks[t].active && tracker->tracks[t].trackId == id) return 1u;
    }
    return 0u;
}

static uint16_t beaconTrackAllocId(beaconTrackerStruct* tracker)
{
    uint16_t id;
    for (uint16_t tries = 0u; tries < 0xFFFFu; tries++)
    {
        id = tracker->nextTrackId;
        tracker->nextTrackId++;
        if (tracker->nextTrackId == 0u) tracker->nextTrackId = 1u;
        if (!beaconTrackIdActive(tracker, id)) return id;
    }
    return 0u;
}

static float beaconTrackPredictFramesForOutput(const beaconTrackStruct* tr)
{
    return (tr->misses > 0u) ? (float) tr->misses : VISION_TRACK_PREDICT_FRAMES_DEFAULT;
}

static float beaconTrackPredX(const beaconTrackStruct* tr, float frames)
{
    return tr->lastRawX + tr->velX * frames;
}

static float beaconTrackPredY(const beaconTrackStruct* tr, float frames)
{
    return tr->lastRawY + tr->velY * frames;
}

static float beaconTrackPredSize(const beaconTrackStruct* tr, float frames)
{
    return clampf(tr->lastRawSize + tr->areaVel * frames, 0.0f, (float) OM_BUFFER_SIZE);
}

static float beaconTrackAreaVelDenom(float size)
{
    float areaBase = beaconTrackMax(size, VISION_TRACK_AREA_NORM_MIN);
    return beaconTrackMax(areaBase * VISION_TRACK_ASSOC_AREA_VEL_NORM,
                          VISION_TRACK_ASSOC_AREA_VEL_MIN_ABS);
}

static float beaconTrackAssociationScore(float d2, float maxDist2, float detSize,
                                         float predSize, float rawAreaVel, float areaVelBaseSize,
                                         float expectedAreaVel, uint8_t areaVelPrimed,
                                         float areaWeight, float areaVelWeight)
{
    float predDenom = beaconTrackMax(predSize, VISION_TRACK_AREA_NORM_MIN);
    float areaErr = beaconTrackAbs(detSize - predSize) / predDenom;
    float areaScore;
    float velScore = 0.0f;

    areaErr = clampf(areaErr, 0.0f, VISION_TRACK_ASSOC_AREA_ERR_CAP);
    areaScore = areaErr * areaErr;

    if (areaVelPrimed)
    {
        float velErr = beaconTrackAbs(rawAreaVel - expectedAreaVel) / beaconTrackAreaVelDenom(areaVelBaseSize);
        velErr = clampf(velErr, 0.0f, VISION_TRACK_ASSOC_AREA_VEL_ERR_CAP);
        velScore = velErr * velErr;
    }

    return (d2 / maxDist2)
        + areaWeight * areaScore
        + areaVelWeight * velScore;
}

static uint8_t beaconTrackPairBetter(float score, float d2, uint16_t trackId, uint16_t detIdx,
                                     float bestScore, float bestD2,
                                     uint16_t bestTrackId, uint16_t bestDetIdx)
{
    const float eps = 0.0001f;
    if (score < (bestScore - eps)) return 1u;
    if (score > (bestScore + eps)) return 0u;
    if (d2 < (bestD2 - eps)) return 1u;
    if (d2 > (bestD2 + eps)) return 0u;
    if (trackId < bestTrackId) return 1u;
    if (trackId > bestTrackId) return 0u;
    return (detIdx < bestDetIdx) ? 1u : 0u;
}

/* 运行时跟踪参数(默认取 configBeaconTrack.h 的 #define, 菜单可热重载)。
 * 仅 Core4 前台读写, 无 ISR 竞争, 无需 volatile。 */
typedef struct
{
    float maxAssocDist;
    float sizeRatioMax;
    uint16_t confirmHits;
    uint16_t dropMisses;
    uint16_t coastMisses;
    float positionAlpha;  /* 关联更新位置低通系数(0<alpha<=1) */
    float sizeAlpha;      /* 关联更新面积低通系数(0<alpha<=1) */
    float areaVelAlpha;   /* 面积速度低通系数(0<alpha<=1) */
    float assocScoreMax;
    float assocAreaWeight;
    float assocAreaVelWeight;
    beaconTrackBorderConfigStruct border;
    uint16_t edgePredictionHoldFrames;
    beaconTrackEdgeBandsStruct edgeBands;
} beaconTrackConfigStruct;

#define BEACON_EDGE_SIDE_LEFT   (0x01u)
#define BEACON_EDGE_SIDE_RIGHT  (0x02u)
#define BEACON_EDGE_SIDE_TOP    (0x04u)
#define BEACON_EDGE_SIDE_BOTTOM (0x08u)

static beaconTrackConfigStruct beaconTrackConfig = {
    VISION_TRACK_MAX_ASSOC_DIST_DEFAULT,
    VISION_TRACK_SIZE_RATIO_MAX_DEFAULT,
    VISION_TRACK_CONFIRM_HITS_DEFAULT,
    VISION_TRACK_DROP_MISSES_DEFAULT,
    VISION_TRACK_COAST_MISSES_DEFAULT,
    VISION_TRACK_POSITION_ALPHA_DEFAULT,
    VISION_TRACK_SIZE_ALPHA_DEFAULT,
    VISION_TRACK_AREA_VEL_ALPHA_DEFAULT,
    VISION_TRACK_ASSOC_SCORE_MAX_DEFAULT,
    VISION_TRACK_ASSOC_AREA_WEIGHT_DEFAULT,
    VISION_TRACK_ASSOC_AREA_VEL_WEIGHT_DEFAULT,
    {
        {VISION_TRACK_BORDER_ENTER_LEFT_DEFAULT,
         VISION_TRACK_BORDER_ENTER_RIGHT_DEFAULT,
         VISION_TRACK_BORDER_ENTER_TOP_DEFAULT,
         VISION_TRACK_BORDER_ENTER_BOTTOM_DEFAULT},
        {VISION_TRACK_BORDER_EXIT_LEFT_DEFAULT,
         VISION_TRACK_BORDER_EXIT_RIGHT_DEFAULT,
         VISION_TRACK_BORDER_EXIT_TOP_DEFAULT,
         VISION_TRACK_BORDER_EXIT_BOTTOM_DEFAULT}
    },
    0u,
    {VISION_TRACK_EDGE_BAND_OBSERVER_LEFT_DEFAULT,
     VISION_TRACK_EDGE_BAND_OBSERVER_RIGHT_DEFAULT,
     VISION_TRACK_EDGE_BAND_OBSERVER_TOP_DEFAULT,
     VISION_TRACK_EDGE_BAND_OBSERVER_BOTTOM_DEFAULT}
};

static float beaconTrackPredictFramesForAssoc(const beaconTrackStruct* tr)
{
    float frames = (float) tr->misses + VISION_TRACK_PREDICT_FRAMES_DEFAULT;
    if ((tr->edgePredictionSideMask != 0u) &&
        (beaconTrackConfig.edgePredictionHoldFrames != 0u))
    {
        frames = clampf(frames, VISION_TRACK_PREDICT_FRAMES_DEFAULT,
            VISION_TRACK_EDGE_ASSOC_PREDICT_FRAMES_MAX);
    }
    return frames;
}

static uint8_t beaconTrackEdgeSideMask(float x, float y)
{
    uint8_t mask = 0u;
    if (beaconTrackConfig.edgePredictionHoldFrames == 0u) return 0u;
    if ((beaconTrackConfig.edgeBands.left != 0u) &&
        (x < (float) beaconTrackConfig.edgeBands.left)) mask |= BEACON_EDGE_SIDE_LEFT;
    if ((beaconTrackConfig.edgeBands.right != 0u) &&
        (x >= (float) OM_IMAGE_MAX_WIDTH - (float) beaconTrackConfig.edgeBands.right))
        mask |= BEACON_EDGE_SIDE_RIGHT;
    if ((beaconTrackConfig.edgeBands.top != 0u) &&
        (y < (float) beaconTrackConfig.edgeBands.top)) mask |= BEACON_EDGE_SIDE_TOP;
    if ((beaconTrackConfig.edgeBands.bottom != 0u) &&
        (y >= (float) OM_IMAGE_MAX_HEIGHT - (float) beaconTrackConfig.edgeBands.bottom))
        mask |= BEACON_EDGE_SIDE_BOTTOM;
    return mask;
}

static uint8_t beaconTrackSideValid(uint8_t enter, uint8_t exit, uint8_t maximum)
{
    if ((enter == 0u) && (exit == 0u)) return 1u;
    return (uint8_t) ((enter >= 1u) && (enter <= maximum) && (exit < enter));
}

static uint8_t beaconTrackBorderValid(const beaconTrackBorderConfigStruct* margins)
{
    if (margins == 0) return 0u;
    return (uint8_t) (
        beaconTrackSideValid(margins->enter.left, margins->exit.left, VISION_TRACK_BORDER_X_MAX) &&
        beaconTrackSideValid(margins->enter.right, margins->exit.right, VISION_TRACK_BORDER_X_MAX) &&
        beaconTrackSideValid(margins->enter.top, margins->exit.top, VISION_TRACK_BORDER_Y_MAX) &&
        beaconTrackSideValid(margins->enter.bottom, margins->exit.bottom, VISION_TRACK_BORDER_Y_MAX));
}

static uint8_t beaconTrackPointInside(float x, float y,
    const beaconTrackBorderMarginsStruct* margin)
{
    return (uint8_t) (((margin->left == 0u) || (x >= (float) margin->left)) &&
        ((margin->right == 0u) || (x <= (float) (OM_IMAGE_MAX_WIDTH - 1u - margin->right))) &&
        ((margin->top == 0u) || (y >= (float) margin->top)) &&
        ((margin->bottom == 0u) || (y <= (float) (OM_IMAGE_MAX_HEIGHT - 1u - margin->bottom))));
}

static uint8_t beaconTrackUpdateBorderExit(beaconTrackStruct* tr, float x, float y)
{
    if (beaconTrackPointInside(x, y, &beaconTrackConfig.border.exit) != 0u)
    {
        tr->borderOutsideFrames = 0u;
        return 0u;
    }

    if (tr->borderOutsideFrames < 0xFFu) tr->borderOutsideFrames++;
    if (tr->borderOutsideFrames >= VISION_TRACK_BORDER_EXIT_HOLD_FRAMES_DEFAULT)
    {
        tr->borderEligible = 0u;
        return 1u;
    }
    return 0u;
}

void beaconTrackSetBorderMargins(const beaconTrackBorderConfigStruct* margins)
{
    if (beaconTrackBorderValid(margins) != 0u)
    {
        beaconTrackConfig.border = *margins;
    }
}

void beaconTrackSetEdgePredictionConfig(
    const beaconTrackEdgePredictionConfigStruct* config)
{
    uint16_t holdMs;
    if (config == 0) return;
    holdMs = config->holdMs;
    if (holdMs > VISION_TRACK_EDGE_PREDICTION_HOLD_MS_MAX)
        holdMs = VISION_TRACK_EDGE_PREDICTION_HOLD_MS_MAX;
    beaconTrackConfig.edgePredictionHoldFrames = (uint16_t)
        ((holdMs + VISION_TRACK_CAMERA_FRAME_PERIOD_MS - 1u) /
         VISION_TRACK_CAMERA_FRAME_PERIOD_MS);
    beaconTrackConfig.edgeBands = config->bands;
    if (beaconTrackConfig.edgeBands.left > (uint8_t) VISION_TRACK_EDGE_BAND_X_MAX)
        beaconTrackConfig.edgeBands.left = (uint8_t) VISION_TRACK_EDGE_BAND_X_MAX;
    if (beaconTrackConfig.edgeBands.right > (uint8_t) VISION_TRACK_EDGE_BAND_X_MAX)
        beaconTrackConfig.edgeBands.right = (uint8_t) VISION_TRACK_EDGE_BAND_X_MAX;
    if (beaconTrackConfig.edgeBands.top > (uint8_t) VISION_TRACK_EDGE_BAND_Y_MAX)
        beaconTrackConfig.edgeBands.top = (uint8_t) VISION_TRACK_EDGE_BAND_Y_MAX;
    if (beaconTrackConfig.edgeBands.bottom > (uint8_t) VISION_TRACK_EDGE_BAND_Y_MAX)
        beaconTrackConfig.edgeBands.bottom = (uint8_t) VISION_TRACK_EDGE_BAND_Y_MAX;
}

void beaconTrackSetParams(float maxAssocDist, float sizeRatioMax,
                          uint16_t confirmHits, uint16_t dropMisses, uint16_t coastMisses,
                          float positionAlpha, float sizeAlpha,
                          float areaVelAlpha, float assocScoreMax,
                          float assocAreaWeight, float assocAreaVelWeight)
{
    if (maxAssocDist > 0.0f) beaconTrackConfig.maxAssocDist = maxAssocDist;
    if (sizeRatioMax > 1.0f) beaconTrackConfig.sizeRatioMax = sizeRatioMax;
    if (confirmHits > 0u) beaconTrackConfig.confirmHits = confirmHits;
    if (dropMisses > 0u) beaconTrackConfig.dropMisses = dropMisses;
    if (coastMisses > 0u) beaconTrackConfig.coastMisses = coastMisses;
    if (positionAlpha > 0.0f && positionAlpha <= 1.0f) beaconTrackConfig.positionAlpha = positionAlpha;
    if (sizeAlpha > 0.0f && sizeAlpha <= 1.0f) beaconTrackConfig.sizeAlpha = sizeAlpha;
    if (areaVelAlpha > 0.0f && areaVelAlpha <= 1.0f) beaconTrackConfig.areaVelAlpha = areaVelAlpha;
    if (assocScoreMax > 0.0f) beaconTrackConfig.assocScoreMax = assocScoreMax;
    if (assocAreaWeight >= 0.0f) beaconTrackConfig.assocAreaWeight = assocAreaWeight;
    if (assocAreaVelWeight >= 0.0f) beaconTrackConfig.assocAreaVelWeight = assocAreaVelWeight;
}

void beaconTrackInit(beaconTrackerStruct* tracker)
{
    if (0 == tracker) return;
    for (uint16_t i = 0u; i < OM_MAX_OBJECTS; i++)
    {
        tracker->tracks[i].active = 0u;
    }
    tracker->confirmedCount = 0u;
    tracker->nextTrackId = 1u;
    tracker->frameSeq = 0u;
}

void beaconTrackMarkPublished(beaconTrackerStruct* tracker, uint16_t trackId)
{
    uint16_t t;
    if ((tracker == 0) || (trackId == 0u)) return;
    for (t = 0u; t < OM_MAX_OBJECTS; t++)
    {
        beaconTrackStruct *track = &tracker->tracks[t];
        if ((track->active != 0u) && (track->trackId == trackId))
        {
            track->published = 1u;
            return;
        }
    }
}

void beaconTrackUpdate(beaconTrackerStruct* tracker, const BEACON_DETECTOR_STRUCT* det)
{
    if (0 == tracker || 0 == det) return;

    uint16_t nDet = det->beaconCount;
    uint16_t outCount = 0u;
    if (nDet > OM_MAX_OBJECTS) nDet = OM_MAX_OBJECTS;

    uint8_t detUsed[OM_MAX_OBJECTS];
    uint8_t trackUsed[OM_MAX_OBJECTS];
    for (uint16_t i = 0u; i < nDet; i++) detUsed[i] = 0u;
    for (uint16_t i = 0u; i < OM_MAX_OBJECTS; i++) trackUsed[i] = 0u;
    tracker->frameSeq++;

    const float maxDist2 = beaconTrackConfig.maxAssocDist * beaconTrackConfig.maxAssocDist;
    const float ratioMax = beaconTrackConfig.sizeRatioMax;
    const float ratioMin = 1.0f / beaconTrackConfig.sizeRatioMax;
    const float velMax = beaconTrackConfig.maxAssocDist * VISION_TRACK_VELOCITY_MAX_FACTOR_DEFAULT;

    /* EdgeBand热重载必须先于本帧关联生效，禁止缩小/关闭后再借旧资格
     * 多使用一次纵向放宽门。扩大参数只影响仍存活轨迹。 */
    for (uint16_t t = 0u; t < OM_MAX_OBJECTS; t++)
    {
        beaconTrackStruct* tr = &tracker->tracks[t];
        if (!tr->active) continue;
        tr->edgePredictionSideMask = beaconTrackEdgeSideMask(
            tr->lastRawX, tr->lastRawY);
    }

    /* 1) 全局选择预测残差最小的兼容轨迹-检测对，避免槽位顺序先抢检测。 */
    for (;;)
    {
        int32_t bestTrack = -1;
        int32_t bestDet = -1;
        uint16_t bestTrackId = 0xFFFFu;
        uint16_t bestDetIdx = 0xFFFFu;
        float bestScore = beaconTrackConfig.assocScoreMax;
        float bestD2 = 1.0f;

        for (uint16_t t = 0u; t < OM_MAX_OBJECTS; t++)
        {
            beaconTrackStruct* tr = &tracker->tracks[t];
            if (!tr->active || trackUsed[t]) continue;

            float frames = beaconTrackPredictFramesForAssoc(tr);
            float predX = beaconTrackPredX(tr, frames);
            float predY = beaconTrackPredY(tr, frames);
            float predSize = beaconTrackPredSize(tr, frames);
            float measurementFrames = (float) tr->misses + 1.0f;
            float predSizeDenom = beaconTrackMax(predSize, VISION_TRACK_AREA_NORM_MIN);
            for (uint16_t d = 0u; d < nDet; d++)
            {
                if (detUsed[d]) continue;
                float dcx = (float) det->beaconData[d].centerX;
                float dcy = (float) det->beaconData[d].centerY;
                float detSize = (float) det->beaconData[d].contourSize;
                float rawAreaVel = (detSize - tr->lastRawSize) / measurementFrames;
                float d2 = beaconTrackDist2(dcx, dcy, predX, predY);
                float positionScore;
                float ratio;
                float score;
                if ((tr->edgePredictionSideMask != 0u) &&
                    (beaconTrackConfig.edgePredictionHoldFrames != 0u))
                {
                    float dx = dcx - predX;
                    float dy = dcy - predY;
                    float rx = beaconTrackConfig.maxAssocDist;
                    float ry = beaconTrackConfig.maxAssocDist;
                    if ((tr->edgePredictionSideMask &
                        (BEACON_EDGE_SIDE_LEFT | BEACON_EDGE_SIDE_RIGHT)) != 0u)
                        rx *= VISION_TRACK_EDGE_VERTICAL_ASSOC_SCALE;
                    if ((tr->edgePredictionSideMask &
                        (BEACON_EDGE_SIDE_TOP | BEACON_EDGE_SIDE_BOTTOM)) != 0u)
                        ry *= VISION_TRACK_EDGE_VERTICAL_ASSOC_SCALE;
                    positionScore = (dx * dx) / (rx * rx) + (dy * dy) / (ry * ry);
                    if (positionScore > 1.0f) continue;
                }
                else
                {
                    if (d2 > maxDist2) continue;
                    positionScore = d2 / maxDist2;
                }
                ratio = detSize / predSizeDenom;
                if (ratio > ratioMax || ratio < ratioMin) continue;
                score = beaconTrackAssociationScore(positionScore, 1.0f, detSize, predSize, rawAreaVel,
                                                     tr->lastRawSize,
                                                     tr->areaVel, tr->areaVelocityPrimed,
                                                     beaconTrackConfig.assocAreaWeight,
                                                     beaconTrackConfig.assocAreaVelWeight);
                if (score > beaconTrackConfig.assocScoreMax) continue;
                if (bestTrack < 0
                    || beaconTrackPairBetter(score, positionScore, tr->trackId, d,
                                             bestScore, bestD2, bestTrackId, bestDetIdx))
                {
                    bestScore = score;
                    bestD2 = positionScore;
                    bestTrack = (int32_t) t;
                    bestDet = (int32_t) d;
                    bestTrackId = tr->trackId;
                    bestDetIdx = d;
                }
            }
        }

        if (bestTrack < 0 || bestDet < 0) break;

        {
            uint16_t t = (uint16_t) bestTrack;
            uint16_t d = (uint16_t) bestDet;
            beaconTrackStruct* tr = &tracker->tracks[t];
            float aP = beaconTrackConfig.positionAlpha;
            float aS = beaconTrackConfig.sizeAlpha;
            float dcx = (float) det->beaconData[d].centerX;
            float dcy = (float) det->beaconData[d].centerY;
            float detSize = (float) det->beaconData[d].contourSize;
            float measurementFrames = (float) tr->misses + 1.0f;
            float rawVx = (dcx - tr->lastRawX) / measurementFrames;
            float rawVy = (dcy - tr->lastRawY) / measurementFrames;
            float rawAreaVel = (detSize - tr->lastRawSize) / measurementFrames;
            float areaVelMax = beaconTrackMax(tr->lastRawSize * VISION_TRACK_AREA_VEL_MAX_RATE,
                                              VISION_TRACK_ASSOC_AREA_VEL_MIN_ABS);
            rawVx = clampf(rawVx, -velMax, velMax);
            rawVy = clampf(rawVy, -velMax, velMax);
            rawAreaVel = clampf(rawAreaVel, -areaVelMax, areaVelMax);
            if (tr->velocityPrimed)
            {
                float aV = VISION_TRACK_VELOCITY_ALPHA_DEFAULT;
                tr->velX = aV * rawVx + (1.0f - aV) * tr->velX;
                tr->velY = aV * rawVy + (1.0f - aV) * tr->velY;
            }
            else
            {
                tr->velX = rawVx;
                tr->velY = rawVy;
                tr->velocityPrimed = 1u;
            }
            if (tr->areaVelocityPrimed)
            {
                float aA = beaconTrackConfig.areaVelAlpha;
                tr->areaVel = aA * rawAreaVel + (1.0f - aA) * tr->areaVel;
            }
            else
            {
                tr->areaVel = rawAreaVel;
                tr->areaVelocityPrimed = 1u;
            }
            tr->areaVel = clampf(tr->areaVel, -areaVelMax, areaVelMax);
            tr->velX = clampf(tr->velX, -velMax, velMax);
            tr->velY = clampf(tr->velY, -velMax, velMax);
            tr->lastRawX = dcx;
            tr->lastRawY = dcy;
            tr->lastRawSize = detSize;
            trackUsed[t] = 1u;
            detUsed[d] = 1u;
            /* 关联更新一阶低通(alpha*measured + (1-alpha)*old; 越小越平滑, 替代原硬编码 0.5)。 */
            tr->cx = aP * dcx + (1.0f - aP) * tr->cx;
            tr->cy = aP * dcy + (1.0f - aP) * tr->cy;
            tr->size = aS * detSize + (1.0f - aS) * tr->size;
            if (tr->hits < 0xFFFFu) tr->hits++;
            tr->misses = 0u;
            tr->fresh = 1u;
            tr->edgePredictionSideMask = beaconTrackEdgeSideMask(dcx, dcy);
            if (tr->borderEligible == 0u)
            {
                tr->borderEligible = beaconTrackPointInside(dcx, dcy,
                    &beaconTrackConfig.border.enter);
                if (tr->borderEligible != 0u) tr->borderOutsideFrames = 0u;
            }
            tr->frameSeq = tracker->frameSeq;
            if (tr->hits >= beaconTrackConfig.confirmHits) tr->confirmed = 1u;
        }
    }

    for (uint16_t t = 0u; t < OM_MAX_OBJECTS; t++)
    {
        beaconTrackStruct* tr = &tracker->tracks[t];
        if (!tr->active || trackUsed[t]) continue;
        if (tr->misses < 0xFFFFu) tr->misses++;
        tr->hits = 0u;
        tr->fresh = 0u;
        tr->frameSeq = tracker->frameSeq;
    }

    /* 2) 边界拒绝优先于丢失删除和边缘预测。所有从Enter区取得资格的
     * 活动轨迹都参与Exit确认；只有已经确认发布过的轨迹产生一次拒绝事实。 */
    for (uint16_t t = 0u; t < OM_MAX_OBJECTS; t++)
    {
        beaconTrackStruct* tr = &tracker->tracks[t];
        float predFrames;
        float predX;
        float predY;
        float qualificationX;
        float qualificationY;
        if (!tr->active || (tr->borderEligible == 0u)) continue;
        predFrames = beaconTrackPredictFramesForOutput(tr);
        predX = beaconTrackPredX(tr, predFrames);
        predY = beaconTrackPredY(tr, predFrames);
        qualificationX = (tr->fresh != 0u) ? tr->lastRawX : predX;
        qualificationY = (tr->fresh != 0u) ? tr->lastRawY : predY;
        if (beaconTrackUpdateBorderExit(tr, qualificationX,
                qualificationY) == 0u) continue;
        if (tr->published != 0u)
        {
            memset(&tracker->confirmed[outCount], 0,
                sizeof(tracker->confirmed[outCount]));
            tracker->confirmed[outCount].trackId = tr->trackId;
            tracker->confirmed[outCount].flags =
                BEACON_CONFIRMED_FLAG_BORDER_REJECTED;
            outCount++;
        }
        tr->edgePredictionSideMask = 0u;
        tr->active = 0u;
        tr->confirmed = 0u;
        tr->fresh = 0u;
    }

    /* 3) 删除丢失超限轨迹 */
    for (uint16_t t = 0u; t < OM_MAX_OBJECTS; t++)
    {
        beaconTrackStruct* tr = &tracker->tracks[t];
        if (!tr->active) continue;
        uint16_t limit = tr->confirmed ? beaconTrackConfig.dropMisses : 1u;
        if (tr->confirmed && (tr->edgePredictionSideMask != 0u) &&
            (beaconTrackConfig.edgePredictionHoldFrames != 0u))
        {
            limit = beaconTrackConfig.edgePredictionHoldFrames;
        }
        if (tr->misses > limit)
        {
            tr->active = 0u;
            tr->fresh = 0u;
        }
    }

    /* 4) 未关联检测生成新轨迹(填首个空槽) */
    for (uint16_t d = 0u; d < nDet; d++)
    {
        if (detUsed[d]) continue;
        if (beaconTrackPointInside((float) det->beaconData[d].centerX,
                (float) det->beaconData[d].centerY,
                &beaconTrackConfig.border.enter) == 0u) continue;
        for (uint16_t t = 0u; t < OM_MAX_OBJECTS; t++)
        {
            beaconTrackStruct* tr = &tracker->tracks[t];
            uint16_t newTrackId;
            if (tr->active) continue;
            newTrackId = beaconTrackAllocId(tracker);
            if (newTrackId == 0u) break;
            tr->cx = (float) det->beaconData[d].centerX;
            tr->cy = (float) det->beaconData[d].centerY;
            tr->size = (float) det->beaconData[d].contourSize;
            tr->lastRawX = tr->cx;
            tr->lastRawY = tr->cy;
            tr->lastRawSize = tr->size;
            tr->velX = 0.0f;
            tr->velY = 0.0f;
            tr->areaVel = 0.0f;
            tr->frameSeq = tracker->frameSeq;
            tr->trackId = newTrackId;
            tr->hits = 1u;
            tr->misses = 0u;
            tr->confirmed = 0u;
            tr->fresh = 1u;
            tr->velocityPrimed = 0u;
            tr->areaVelocityPrimed = 0u;
            tr->borderEligible = beaconTrackPointInside(tr->cx, tr->cy,
                &beaconTrackConfig.border.enter);
            tr->borderOutsideFrames = 0u;
            tr->edgePredictionSideMask = beaconTrackEdgeSideMask(tr->cx, tr->cy);
            tr->published = 0u;
            tr->active = 1u;
            break;
        }
    }

    /* 5) 输出已确认且仍新鲜(滑行容忍)的轨迹。拒绝记录已在前面。 */
    for (uint16_t t = 0u; t < OM_MAX_OBJECTS; t++)
    {
        beaconTrackStruct* tr = &tracker->tracks[t];
        if (!tr->active || !tr->confirmed) continue;
        {
            uint16_t outputLimit = beaconTrackConfig.coastMisses;
            if ((tr->edgePredictionSideMask != 0u) &&
                (beaconTrackConfig.edgePredictionHoldFrames != 0u))
            {
                outputLimit = beaconTrackConfig.edgePredictionHoldFrames;
            }
            if (tr->misses > outputLimit) continue;
        }
        float predFrames = beaconTrackPredictFramesForOutput(tr);
        float predX = beaconTrackPredX(tr, predFrames);
        float predY = beaconTrackPredY(tr, predFrames);
        float predSize = beaconTrackPredSize(tr, predFrames);
        if (tr->borderEligible == 0u) continue;
        tracker->confirmed[outCount].centerX = (uint16_t) (tr->cx + 0.5f);
        tracker->confirmed[outCount].centerY = (uint16_t) (tr->cy + 0.5f);
        tracker->confirmed[outCount].size = beaconTrackClampSize(tr->size);
        tracker->confirmed[outCount].trackId = tr->trackId;
        tracker->confirmed[outCount].predX = beaconTrackClampCoord(predX, OM_IMAGE_MAX_WIDTH);
        tracker->confirmed[outCount].predY = beaconTrackClampCoord(predY, OM_IMAGE_MAX_HEIGHT);
        tracker->confirmed[outCount].predSize = beaconTrackClampSize(predSize);
        tracker->confirmed[outCount].misses = tr->misses;
        tracker->confirmed[outCount].fresh = tr->fresh;
        tracker->confirmed[outCount].flags =
            (tr->fresh ? BEACON_CONFIRMED_FLAG_FRESH : 0u) |
            (tr->misses > 0u ? BEACON_CONFIRMED_FLAG_COAST : 0u) |
            ((!tr->fresh && (tr->edgePredictionSideMask != 0u) &&
              (beaconTrackConfig.edgePredictionHoldFrames != 0u))
                ? BEACON_CONFIRMED_FLAG_EDGE_GRACE : 0u);
        tracker->confirmed[outCount].frameSeq = tr->frameSeq;
        tracker->confirmed[outCount].velX = tr->velX;
        tracker->confirmed[outCount].velY = tr->velY;
        tracker->confirmed[outCount].areaVel = tr->areaVel;
        outCount++;
    }
    tracker->confirmedCount = outCount;
}
