#include "menu.h"
#include "menuInternal.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "zf_device_ips114.h"
#include "zf_device_mt9v03x.h"
#include "zf_common_font.h"

#include "image.h"
#include "beaconTrack.h"
#include "beaconNavigator.h"
#include "core3LinkCore1.h"
#include "core4LinkCore1.h"
#include "core1KvmRouter.h"
#include "core1Loop.h"
#include "menuKeyRemote.h"
#include "menuFloatDisplayInternal.h"
#include "uartLinkProto.h"
#include "visionParams.h"

/* 三态列表行配色（统一规范 docs/MENU_UI_CONVENTION.md §3：名/值始终不同前景色）：
 *   普通 底黑/名绿/值白 ; 选中 底青/名黑/值蓝 ; 编辑 底黄/名黑/值红 */
#define MENU_NORM_NAME_FG (RGB565_GREEN)
#define MENU_NORM_VAL_FG  (RGB565_WHITE)
#define MENU_SEL_BG       (RGB565_CYAN)
#define MENU_SEL_NAME_FG  (RGB565_BLACK)
#define MENU_SEL_VAL_FG   (RGB565_BLUE)
#define MENU_EDIT_BG      (RGB565_YELLOW)
#define MENU_EDIT_NAME_FG (RGB565_BLACK)
#define MENU_EDIT_VAL_FG  (RGB565_RED)
#define MENU_PARAM_VALUE_X              (COL_X(14))
#define MENU_MARK_X                     (COL_X(1))
#define MENU_ITEM_X                     (COL_X(2))
#define THRESH_SLOT_LOW_X               (2u)
#define THRESH_SLOT_HIGH_X              (82u)
#define THRESH_SLOT_EXPOSURE_X          (162u)
#define THRESH_SLOT_LOW_WIDTH           (72u)
#define THRESH_SLOT_HIGH_WIDTH          (72u)
#define THRESH_SLOT_EXPOSURE_WIDTH      (76u)
#define THRESH_NAME_LOW_X               (10u)
#define THRESH_NAME_HIGH_X              (90u)
#define THRESH_NAME_EXPOSURE_X          (170u)
#define THRESH_VALUE_LOW_X              (42u)
#define THRESH_VALUE_HIGH_X             (122u)
#define THRESH_VALUE_EXPOSURE_X         (202u)

/*
 * core1 menuRender.c — IPS114 8×16 渲染。移植自 core0, 适配:
 *   - 相机 188×120, 缩放宏按本核分辨率重算
 *   - 发车页显示信标灰度图视口 + 右侧 HUD + 左下来源/误差三行状态(非 core0 飞控数据)
 *   - 阈值编辑器双图: 原图 + BinaryCC mask(imageGetFrameView), Lo/Hi/Exp 热调
 *   - 分割线/边框颜色按操控权: 被控=绿 未控=红(menuBorderColor)
 * 仅消费状态不修改。8×16 字模占 y0..15, 横线避开字模行防闪烁。
 */

/* 发车页布局: 左图像块 + 右文字区。动态文字定宽覆盖，避免整块清黑闪烁。 */
#define HOME_IMG_X    (2u)
#define HOME_IMG_Y    (17u)
#define HOME_IMG_W    (130u)
#define HOME_CAM_X    (HOME_IMG_X)
#define HOME_CAM_Y    (HOME_IMG_Y)
#define HOME_CAM_W    (HOME_IMG_W)
#define HOME_CAM_H    (67u)
#define HOME_TXT_X    (135u)
#define HOME_VLINE_X  (133u)
#define HOME_SLOT_COUNT (13u)
#define HOME_SLOT_CHARS (39u)

static char homeSlotCache[HOME_SLOT_COUNT][HOME_SLOT_CHARS + 1u];
static uint8_t homeSlotValid[HOME_SLOT_COUNT];
static uint16_t homeSlotColor[HOME_SLOT_COUNT];
static uint16_t homeSlotBackground[HOME_SLOT_COUNT];
static uint16_t homeTitleColor = 0xFFFFu;
static uint16_t homeLayoutColor = 0xFFFFu;
#define MENU_SOLID_FILL_PIXELS (240u)
static uint16_t menuSolidFillBuffer[MENU_SOLID_FILL_PIXELS];

static void fillSolidRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
    uint16_t color)
{
    uint16_t rowsPerTransfer;
    uint16_t rows;
    uint16_t i;

    if ((w == 0u) || (h == 0u) || (x >= LCD_W) || (y >= LCD_H)) return;
    if ((uint32_t) x + w > LCD_W) w = (uint16_t) (LCD_W - x);
    if ((uint32_t) y + h > LCD_H) h = (uint16_t) (LCD_H - y);
    if (w > MENU_SOLID_FILL_PIXELS) return;
    rowsPerTransfer = (uint16_t) (MENU_SOLID_FILL_PIXELS / w);
    for (i = 0u; i < MENU_SOLID_FILL_PIXELS; i++) menuSolidFillBuffer[i] = color;
    while (h > 0u)
    {
        rows = (h < rowsPerTransfer) ? h : rowsPerTransfer;
        ips114_show_rgb565_image(x, y, menuSolidFillBuffer,
            w, rows, w, rows, 0u);
        y = (uint16_t) (y + rows);
        h = (uint16_t) (h - rows);
    }
}

static void drawHomeSlot(uint8_t slot, uint16_t x, uint16_t y,
    uint8_t width, uint16_t color, uint16_t background, const char *format, ...)
{
    char line[HOME_SLOT_CHARS + 1u];
    char formatted[48];
    size_t length;
    va_list args;
    if ((slot >= HOME_SLOT_COUNT) || (width > HOME_SLOT_CHARS)) return;
    va_start(args, format);
    (void) vsnprintf(formatted, sizeof(formatted), format, args);
    va_end(args);
    memset(line, 0, sizeof(line));
    memset(line, ' ', width);
    line[width] = '\0';
    length = strlen(formatted);
    if (length > width) length = width;
    memcpy(line, formatted, length);
    if ((homeSlotValid[slot] != 0u) &&
        (homeSlotColor[slot] == color) &&
        (homeSlotBackground[slot] == background) &&
        (memcmp(homeSlotCache[slot], line, sizeof(line)) == 0)) return;
    memcpy(homeSlotCache[slot], line, sizeof(line));
    homeSlotValid[slot] = 1u;
    homeSlotColor[slot] = color;
    homeSlotBackground[slot] = background;
    ips114_set_font(IPS114_6X8_FONT);
    ips114_set_color(color, background);
    ips114_show_string(x, y, line);
}

static inline uint16_t homeMapX(uint32_t imgX)
{
    uint32_t v = (uint32_t) HOME_CAM_X + imgX * HOME_CAM_W / (uint32_t) MT9V03X_W;
    uint32_t xMax = (uint32_t) HOME_CAM_X + HOME_CAM_W - 1u;
    if (v > xMax) v = xMax;
    return (uint16_t) v;
}
static inline uint16_t homeMapY(uint32_t imgY)
{
    uint32_t v = (uint32_t) HOME_CAM_Y + imgY * HOME_CAM_H / (uint32_t) MT9V03X_H;
    uint32_t yMax = (uint32_t) HOME_CAM_Y + HOME_CAM_H - 1u;
    if (v > yMax) v = yMax;
    return (uint16_t) v;
}

static uint16_t homeMapFloatX(float imgX)
{
    if (imgX < 0.0f) imgX = 0.0f;
    else if (imgX > (float) (MT9V03X_W - 1u)) imgX = (float) (MT9V03X_W - 1u);
    return homeMapX((uint32_t) (imgX + 0.5f));
}

static uint16_t homeMapFloatY(float imgY)
{
    if (imgY < 0.0f) imgY = 0.0f;
    else if (imgY > (float) (MT9V03X_H - 1u)) imgY = (float) (MT9V03X_H - 1u);
    return homeMapY((uint32_t) (imgY + 0.5f));
}

static uint8_t homeImagePointVisible(float imgX, float imgY)
{
    return (uint8_t) (isfinite(imgX) && isfinite(imgY) &&
        (imgX >= 0.0f) && (imgX <= (float) (MT9V03X_W - 1u)) &&
        (imgY >= 0.0f) && (imgY <= (float) (MT9V03X_H - 1u)));
}

static int16_t homeRadiusToDisp(float radiusPx)
{
    if (radiusPx <= 0.0f) return 0;
    return (int16_t) (radiusPx * (float) HOME_CAM_H / (float) MT9V03X_H + 0.5f);
}

/* 外边框(四边), 颜色由操控权决定。坐标落屏内, 不与图像视口/HUD 冲突。 */
static void drawFrameBorder(uint16_t color)
{
    fillSolidRect(0u, 0u, LCD_W, 1u, color);
    fillSolidRect(0u, (uint16_t) (LCD_H - 1u), LCD_W, 1u, color);
    fillSolidRect(0u, 1u, 1u, (uint16_t) (LCD_H - 2u), color);
    fillSolidRect((uint16_t) (LCD_W - 1u), 1u, 1u,
        (uint16_t) (LCD_H - 2u), color);
}

static void fillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    fillSolidRect(x, y, w, h, color);
}

static void drawTitleBar(const char* title, uint16_t fg, uint16_t bg)
{
    char bounded[40];
    size_t len = strlen(title);
    uint16_t x;

    if (len > 39u) len = 39u;
    memcpy(bounded, title, len);
    bounded[len] = '\0';
    x = (uint16_t) ((LCD_W - (uint16_t) (len * 6u)) / 2u);
    if (x < 2u) x = 2u;
    fillSolidRect(1u, 1u, (uint16_t) (LCD_W - 2u), 15u, bg);
    ips114_set_font(IPS114_6X8_FONT);
    ips114_set_color(fg, bg);
    ips114_show_string(x, 4u, bounded);
    ips114_set_font(IPS114_8X16_FONT);
    ips114_set_color(RGB565_GREEN, RGB565_BLACK);
}

static void drawScrollbar(uint8_t total, uint8_t top, uint16_t color)
{
    uint16_t trackTop = ROW_Y(1);
    uint16_t trackBot = (uint16_t) (LCD_H - 2u);
    uint16_t trackH;
    uint16_t thumbH;
    uint16_t thumbY;

    if (total <= VISIBLE_ROWS) return;
    trackH = (uint16_t) (trackBot - trackTop);

    /* 自清槽：先清整个槽区(轨道 + 旧滑块) → 消滚动时旧滑块横线残留。不触右外框(x=LCD_W-1)。 */
    fillSolidRect(SCROLLBAR_X, trackTop,
        (uint16_t) ((LCD_W - 2u) - SCROLLBAR_X + 1u),
        (uint16_t) (trackBot - trackTop + 1u), RGB565_BLACK);
    fillSolidRect(SCROLLBAR_X, trackTop, 1u,
        (uint16_t) (trackBot - trackTop + 1u), color);
    fillSolidRect((uint16_t) (LCD_W - 2u), trackTop, 1u,
        (uint16_t) (trackBot - trackTop + 1u), color);

    thumbH = (uint16_t) ((uint32_t) trackH * VISIBLE_ROWS / total);
    if (thumbH < 6u) thumbH = 6u;
    thumbY = (uint16_t) (trackTop + (uint32_t) (trackH - thumbH) * top / (uint16_t) (total - VISIBLE_ROWS));

    if ((uint16_t) (thumbY + thumbH) > trackBot)
        thumbH = (uint16_t) (trackBot - thumbY);
    fillSolidRect((uint16_t) (SCROLLBAR_X + 1u), thumbY,
        (uint16_t) ((LCD_W - 3u) - (SCROLLBAR_X + 1u) + 1u), thumbH, color);
}

/* 在 (sx,sy) 画十字, 四端钳到 HOME camera viewport 内。 */
static void drawCross(uint16_t sx, uint16_t sy, uint16_t half, uint16_t color)
{
    uint16_t xMin = HOME_CAM_X;
    uint16_t yMin = HOME_CAM_Y;
    uint16_t xMax = (uint16_t) (HOME_CAM_X + HOME_CAM_W - 1u);
    uint16_t yMax = (uint16_t) (HOME_CAM_Y + HOME_CAM_H - 1u);
    uint16_t x0 = (sx > (uint16_t) (xMin + half)) ? (uint16_t) (sx - half) : xMin;
    uint16_t x1 = (sx + half < xMax) ? (uint16_t) (sx + half) : xMax;
    uint16_t y0 = (sy > (uint16_t) (yMin + half)) ? (uint16_t) (sy - half) : yMin;
    uint16_t y1 = (sy + half < yMax) ? (uint16_t) (sy + half) : yMax;
    fillSolidRect(x0, sy, (uint16_t) (x1 - x0 + 1u), 1u, color);
    fillSolidRect(sx, y0, 1u, (uint16_t) (y1 - y0 + 1u), color);
}

static uint16_t clampHomeX(int16_t x)
{
    int16_t xMin = (int16_t) HOME_CAM_X;
    int16_t xMax = (int16_t) (HOME_CAM_X + HOME_CAM_W - 1u);
    if (x < xMin) x = xMin;
    if (x > xMax) x = xMax;
    return (uint16_t) x;
}

static uint16_t clampHomeY(int16_t y)
{
    int16_t yMin = (int16_t) HOME_CAM_Y;
    int16_t yMax = (int16_t) (HOME_CAM_Y + HOME_CAM_H - 1u);
    if (y < yMin) y = yMin;
    if (y > yMax) y = yMax;
    return (uint16_t) y;
}

static void drawCircleClamped(int16_t cx, int16_t cy, int16_t r, uint16_t color)
{
    const int16_t xMin = (int16_t) HOME_CAM_X;
    const int16_t yMin = (int16_t) HOME_CAM_Y;
    const int16_t xMax = (int16_t) (HOME_CAM_X + HOME_CAM_W - 1u);
    const int16_t yMax = (int16_t) (HOME_CAM_Y + HOME_CAM_H - 1u);
    int16_t x = r;
    int16_t y = 0;
    int16_t err = 1 - r;

    if (r <= 0) return;

    while (x >= y)
    {
        int16_t px[8] = {
            (int16_t) (cx + x), (int16_t) (cx + y), (int16_t) (cx - y), (int16_t) (cx - x),
            (int16_t) (cx - x), (int16_t) (cx - y), (int16_t) (cx + y), (int16_t) (cx + x)
        };
        int16_t py[8] = {
            (int16_t) (cy + y), (int16_t) (cy + x), (int16_t) (cy + x), (int16_t) (cy + y),
            (int16_t) (cy - y), (int16_t) (cy - x), (int16_t) (cy - x), (int16_t) (cy - y)
        };
        for (uint8_t i = 0u; i < 8u; i++)
        {
            if (px[i] >= xMin && px[i] <= xMax && py[i] >= yMin && py[i] <= yMax)
            {
                ips114_draw_point((uint16_t) px[i], (uint16_t) py[i], color);
            }
        }
        y++;
        if (err < 0)
        {
            err = (int16_t) (err + 2 * y + 1);
        }
        else
        {
            x--;
            err = (int16_t) (err + 2 * (y - x + 1));
        }
    }
}

/* ============================================================
 * 等待链路页(上电门控): 等 core0 链路在线
 * ============================================================ */
void renderWaitLink(void)
{
    ips114_set_color(RGB565_GREEN, RGB565_BLACK);
    menuRenderResetListSnapshot(); /* 启动surface复用；只复位后续HOME/list的dirty快照。 */
    drawTitleBar("WAIT LINK", RGB565_BLACK, RGB565_RED);
    ips114_set_color(RGB565_RED, RGB565_BLACK);
    ips114_show_string(COL_X(4), ROW_Y(3), "Waiting core0 link");
    ips114_show_string(COL_X(7), ROW_Y(5), "(no control)");
    drawFrameBorder(RGB565_YELLOW); /* NONE/待连接不冒充操控权，统一黄框 */
}

/* 规划态 → 3 字符缩写(底行观测显示用)。 */
static const char* planStateStr(uint8_t s)
{
    switch (s)
    {
    case (uint8_t) BEACON_NAV_TRACK:      return "TRK";
    case (uint8_t) BEACON_NAV_STARTUP_FORWARD: return "1ST";
    case (uint8_t) BEACON_NAV_SEARCH:     return "SRC";
    default:                              return "IDL";
    }
}

static void drawHomeImage(void)
{
    imageFrameViewStruct view;
    if (imageGetFrameView(IMAGE_FRAME_ORIGINAL, &view) && (view.pixels != 0))
    {
        ips114_show_gray_image(HOME_CAM_X, HOME_CAM_Y, view.pixels,
            view.width, view.height, HOME_CAM_W, HOME_CAM_H, 0u);
    }
    else
    {
        fillRect(HOME_CAM_X, HOME_CAM_Y, HOME_CAM_W, HOME_CAM_H, RGB565_BLACK);
    }
}

static void drawHomeTrackBorder(const beaconTrackBorderMarginsStruct *margin, uint16_t color)
{
    uint16_t left;
    uint16_t right;
    uint16_t top;
    uint16_t bottom;

    if (margin == 0) return;
    left = homeMapX(margin->left);
    right = homeMapX((uint32_t) (MT9V03X_W - 1u - margin->right));
    top = homeMapY(margin->top);
    bottom = homeMapY((uint32_t) (MT9V03X_H - 1u - margin->bottom));
    if (margin->top != 0u) ips114_draw_line(left, top, right, top, color);
    if (margin->bottom != 0u) ips114_draw_line(left, bottom, right, bottom, color);
    if (margin->left != 0u) ips114_draw_line(left, top, left, bottom, color);
    if (margin->right != 0u) ips114_draw_line(right, top, right, bottom, color);
}

static void drawHomeEdgePredictionBand(const beaconTrackEdgeBandsStruct *bands)
{
    uint16_t left = homeMapX(0u);
    uint16_t right = homeMapX(MT9V03X_W - 1u);
    uint16_t top = homeMapY(0u);
    uint16_t bottom = homeMapY(MT9V03X_H - 1u);
    if (bands == 0) return;
    if (bands->left != 0u)
        ips114_draw_line(homeMapX(bands->left), top, homeMapX(bands->left), bottom,
            RGB565_MAGENTA);
    if (bands->right != 0u)
        ips114_draw_line(homeMapX(MT9V03X_W - bands->right), top,
            homeMapX(MT9V03X_W - bands->right), bottom, RGB565_MAGENTA);
    if (bands->top != 0u)
        ips114_draw_line(left, homeMapY(bands->top), right, homeMapY(bands->top),
            RGB565_MAGENTA);
    if (bands->bottom != 0u)
        ips114_draw_line(left, homeMapY(MT9V03X_H - bands->bottom), right,
            homeMapY(MT9V03X_H - bands->bottom), RGB565_MAGENTA);
}

static void drawHomeTrackBorders(void)
{
    visionParamsStruct params;
    beaconTrackBorderConfigStruct border;
    beaconTrackEdgeBandsStruct bands;

    visionParamsGetActive(&params);
    border.enter.left = params.c1BorderEnterLeft;
    border.enter.right = params.c1BorderEnterRight;
    border.enter.top = params.c1BorderEnterTop;
    border.enter.bottom = params.c1BorderEnterBottom;
    border.exit.left = params.c1BorderExitLeft;
    border.exit.right = params.c1BorderExitRight;
    border.exit.top = params.c1BorderExitTop;
    border.exit.bottom = params.c1BorderExitBottom;
    drawHomeTrackBorder(&border.exit, RGB565_YELLOW);
    drawHomeTrackBorder(&border.enter, RGB565_CYAN);
    bands.left = params.c1EdgeBandLeft;
    bands.right = params.c1EdgeBandRight;
    bands.top = params.c1EdgeBandTop;
    bands.bottom = params.c1EdgeBandBottom;
    drawHomeEdgePredictionBand(&bands);
}

static int32_t homeErrorToInt(float value)
{
    int32_t out = (value >= 0.0f) ? (int32_t) (value + 0.5f) : (int32_t) (value - 0.5f);
    if (out > 999) out = 999;
    else if (out < -999) out = -999;
    return out;
}

void renderInitFaultSummary(uint8_t failedMask, uint8_t unverifiedMask, uint8_t secondsLeft)
{
    if (secondsLeft >= 3u)
    {
        ips114_clear();
        menuRenderResetListSnapshot();
        drawTitleBar((failedMask != 0u) ? "HW INIT FAIL" : "HW INIT CHECK",
            RGB565_BLACK, (failedMask != 0u) ? RGB565_RED : RGB565_YELLOW);
        ips114_set_color((failedMask != 0u) ? RGB565_RED : RGB565_YELLOW, RGB565_BLACK);
        ips114_show_string(8u, 34u, "CAMERA");
        ips114_show_string(128u, 34u,
            (failedMask != 0u) ? "FAIL " : ((unverifiedMask != 0u) ? "CHECK" : "OK   "));
        drawFrameBorder((failedMask != 0u) ? RGB565_RED : RGB565_YELLOW);
    }
    ips114_set_color(RGB565_YELLOW, RGB565_BLACK);
    ips114_show_string(8u, 114u, "CONTINUE 0s");
    ips114_show_uint(80u, 114u, secondsLeft, 1u);
}

static uint8_t beaconIsSelectedTrack(const beaconConfirmedStruct* bea,
    const core1RuntimeDisplayTargetSnapshotStruct* target)
{
    if ((bea == 0) || (target == 0) || (target->valid == 0u) ||
        (target->sourceId != BEACON_SOURCE_CORE1) ||
        (target->trackId == 0u)) return 0u;
    return (bea->trackId == target->trackId) ? 1u : 0u;
}

static void drawHomeBeacons(void)
{
    imageObservationSnapshotStruct observation;
    core1RuntimeDisplayTargetSnapshotStruct target;
    uint8_t skippedSelected = 0u;
    imageGetObservationSnapshot(&observation);
    core1RuntimeGetDisplayTargetSnapshot(&target);

    if (observation.valid != 0u)
    {
        for (uint16_t i = 0u; i < observation.count; i++)
        {
            if ((observation.tracks[i].flags &
                    BEACON_CONFIRMED_FLAG_BORDER_REJECTED) != 0u) continue;
            if (!skippedSelected && beaconIsSelectedTrack(&observation.tracks[i],
                    &target))
            {
                skippedSelected = 1u;
                continue;
            }
            drawCross(homeMapX(observation.tracks[i].centerX),
                homeMapY(observation.tracks[i].centerY), 4u, RGB565_YELLOW);
        }
    }

    /* HOME只显示Core1本地图像坐标；C3/C4目标不做伪像素投影。 */
    if ((target.valid == 0u) || (target.sourceId != BEACON_SOURCE_CORE1) ||
        (target.size == 0u)) return;
    drawCross(homeMapX(target.controlX), homeMapY(target.controlY), 5u,
        (target.holding != 0u) ? RGB565_MAGENTA : RGB565_RED);
}

static void drawHomePlanningDeadzone(const beaconNavigatorSnapshotStruct* snap)
{
    visionParamsStruct params;
    float centerX;
    float centerY;
    if (snap == 0) return;
    visionParamsGetActive(&params);
    centerX = snap->activeCenterX;
    centerY = snap->activeCenterY;
    if (homeImagePointVisible(centerX, centerY) == 0u) return;
    uint16_t cx = homeMapFloatX(centerX);
    uint16_t cy = homeMapFloatY(centerY);
    int16_t enterR = homeRadiusToDisp(params.planningDeadzoneEnterPx);
    int16_t exitR = homeRadiusToDisp(params.planningDeadzoneExitPx);

    drawCross(cx, cy, 4u, RGB565_CYAN);
    drawCircleClamped((int16_t) cx, (int16_t) cy, enterR, RGB565_YELLOW);
    drawCircleClamped((int16_t) cx, (int16_t) cy, exitR, RGB565_MAGENTA);
}

static void drawHomeCore0Pose(const beaconNavigatorSnapshotStruct* snap)
{
    visionParamsStruct params;
    float poseX;
    float poseY;
    uint16_t color;
    uint16_t headingColor;
    uint16_t sx;
    uint16_t sy;
    int16_t ex;
    int16_t ey;
    const float lineLen = 12.0f;
    if ((snap == 0) || (snap->poseValid == 0u)) return;

    visionParamsGetActive(&params);
    poseX = snap->poseRawX + params.c1Core0PoseOffsetX;
    poseY = snap->poseRawY + params.c1Core0PoseOffsetY;
    if (homeImagePointVisible(poseX, poseY) == 0u) return;

    color = snap->poseHolding ? RGB565_BLUE : RGB565_GREEN;
    sx = homeMapFloatX(poseX);
    sy = homeMapFloatY(poseY);
    drawCross(sx, sy, 6u, color);
    if (snap->poseHeadingValid)
    {
        headingColor = snap->poseHeadingHolding ? RGB565_BLUE : RGB565_GREEN;
        ex = (int16_t)((float) sx + cosf(snap->poseHeadingRad) * lineLen + 0.5f);
        ey = (int16_t)((float) sy + sinf(snap->poseHeadingRad) * lineLen + 0.5f);
        ips114_draw_line(sx, sy, clampHomeX(ex), clampHomeY(ey), headingColor);
    }
}

static void drawHomeHud(const beaconNavigatorSnapshotStruct* snap)
{
    core3LinkCore1Status core3;
    core4LinkCore1Status core4;
    core1KvmRouterSnapshot kvm;
    core1RuntimePlanSnapshotStruct plan;
    uint8_t c0Up = menuKeyRemoteLinkUp();
    uint8_t c2Lost = menuKeyRemoteCore2LinkLost();
    uint8_t state = (snap != 0) ? snap->state : (uint8_t) BEACON_NAV_IDLE;
    const char *source;
    uint16_t title;
    uint8_t observersReady;
    const char *controlClass;

    core3LinkCore1GetStatus(&core3);
    core4LinkCore1GetStatus(&core4);
    core1KvmRouterGetSnapshot(&kvm);
    core1RuntimeGetPlanSnapshot(&plan);
    source = (snap != NULL && snap->sourceId == 4u) ? "C4" :
        ((snap != NULL && snap->sourceId == 3u) ? "C3" :
        ((snap != NULL && snap->sourceId == 1u) ? "C1" : "--"));
    observersReady = (uint8_t) (core3.online && core4.online &&
        core3.configCompatible && core4.configCompatible);
    controlClass = (state == (uint8_t) BEACON_NAV_TRACK) ? "TRACK" :
        ((state == (uint8_t) BEACON_NAV_SEARCH) ? "SEARCH" : "NONE");
    title = (!c0Up || c2Lost) ? RGB565_RED :
        ((plan.systemPhase != OBSERVER_LINK_SYSTEM_PHASE_HOME) ? RGB565_YELLOW :
        ((plan.barrier || !observersReady) ?
            RGB565_YELLOW : RGB565_GREEN));
    if (homeTitleColor != title)
    {
        drawTitleBar("CORE1 PLANNER", RGB565_BLACK, title);
        homeTitleColor = title;
    }

    drawHomeSlot(0u, HOME_TXT_X, 18u, 17u, RGB565_CYAN, RGB565_BLACK,
        "VISION:ALL SRC:%s", source);
    drawHomeSlot(1u, HOME_TXT_X, 26u, 17u,
        (c0Up && !c2Lost) ? RGB565_GREEN : RGB565_RED, RGB565_BLACK,
        "C0:%s C2:%s", c0Up ? "OK" : "LOST", c2Lost ? "LOST" : "OK");
    drawHomeSlot(2u, HOME_TXT_X, 34u, 17u,
        (core3.online && core3.configCompatible) ? RGB565_GREEN : RGB565_YELLOW,
        RGB565_BLACK, "C3:%s CFG:%s", core3.online ? "OK" : "LOST",
        core3.configCompatible ? "OK" : "SYNC");
    drawHomeSlot(3u, HOME_TXT_X, 42u, 17u, RGB565_WHITE, RGB565_BLACK,
        "NAV:%s CLS:%s", planStateStr(state),
        controlClass);
    drawHomeSlot(4u, HOME_TXT_X, 50u, 17u,
        plan.barrier ? RGB565_YELLOW : RGB565_GREEN, RGB565_BLACK,
        "BAR:%c DSP:%c", plan.barrier ? 'Y' : 'N',
        plan.dispatchEnable ? 'Y' : 'N');
    drawHomeSlot(5u, HOME_TXT_X, 58u, 17u,
        (core4.online && core4.configCompatible) ? RGB565_GREEN : RGB565_YELLOW,
        RGB565_BLACK, "C4:%s CFG:%s", core4.online ? "OK" : "LOST",
        core4.configCompatible ? "OK" : "SYNC");
    drawHomeSlot(6u, HOME_TXT_X, 66u, 17u, RGB565_WHITE, RGB565_BLACK,
        "EX:%ld", (long) ((snap != 0) ? homeErrorToInt(snap->errX) : 0));
    drawHomeSlot(7u, HOME_TXT_X, 74u, 17u, RGB565_WHITE, RGB565_BLACK,
        "EY:%ld", (long) ((snap != 0) ? homeErrorToInt(snap->errY) : 0));
    drawHomeSlot(8u, HOME_TXT_X, 82u, 17u, RGB565_WHITE, RGB565_BLACK,
        "VX:%+.1f VY:%+.1f", (double) ((snap != 0) ? snap->vx : 0.0f),
        (double) ((snap != 0) ? snap->vy : 0.0f));
    drawHomeSlot(9u, HOME_TXT_X, 90u, 17u, RGB565_WHITE, RGB565_BLACK,
        "WZ:%+.1f", (double) ((snap != 0) ? snap->wz : 0.0f));
    drawHomeSlot(11u, 2u, 106u, 39u,
        (!plan.dispatchEnable && plan.valid) ? RGB565_YELLOW : RGB565_GREEN,
        RGB565_BLACK, "DSP:%s TARGET:%s KEY:%u>%u",
        plan.dispatchEnable ? "ON" : "LOCK",
        (snap != 0 && snap->valid) ? "VALID" : "LOST",
        kvm.desiredTarget, kvm.inputOwner);
    drawHomeSlot(12u, 2u, 121u, 39u,
        (!c0Up || c2Lost) ? RGB565_RED : RGB565_GRAY, RGB565_BLACK,
        (!c0Up) ? "BLOCK: CORE0 LINK" : (c2Lost ? "BLOCK: CORE2 LINK" :
            ((plan.systemPhase == OBSERVER_LINK_SYSTEM_PHASE_REJOIN) ?
                "REJOIN: VERIFY + ZERO BARRIER" :
             (plan.standalone ? "STANDALONE: NO DISPATCH" : "K1/KVM MENU READY"))));
}

static void drawHomeLayoutLines(uint16_t color)
{
    if (homeLayoutColor == color) return;
    fillSolidRect(HOME_VLINE_X, 17u, 1u, 87u, color);
    fillSolidRect(1u, 104u, 238u, 1u, RGB565_GRAY);
    fillSolidRect(1u, 119u, 238u, 1u, RGB565_GRAY);
    drawFrameBorder(color);
    homeLayoutColor = color;
}

/* ============================================================
 * 发车页: 左图像视口 + 右文字区 + 操控权边框
 * ============================================================ */
void renderHome(uint8_t visualDue)
{
    beaconNavigatorSnapshotStruct snap;
    beaconNavigatorGetSnapshot(&snap);

    if (visualDue != 0u)
    {
        drawHomeImage();
        drawHomeTrackBorders();
        drawHomePlanningDeadzone(&snap);
        drawHomeBeacons();
        drawHomeCore0Pose(&snap);
    }
    drawHomeHud(&snap);
    drawHomeLayoutLines(menuBorderColor());

    /* 边框与静态分隔线仅在操控权颜色变化时重绘。 */
}

/* ============================================================
 * 阈值编辑器: 左原图 + 右检测预览(Binary mask 或 Canny edge) + 底部 Lo/Hi/Exp 参数行
 * ============================================================ */
typedef struct
{
    uint32_t originalFrameSeq;
    uint32_t previewFrameSeq;
    int32_t lowValue;
    int32_t highValue;
    int32_t exposureValue;
    uint16_t ownerColor;
    uint8_t detectMode;
    uint8_t selection;
    uint8_t originalValid;
    uint8_t previewValid;
    uint8_t valid;
} thresholdRenderSnapshotStruct;

static thresholdRenderSnapshotStruct thresholdRenderSnapshot;

static int32_t thresholdDisplayValue(float value, int32_t maximum)
{
    if (!(value == value) || (value <= 0.0f)) return 0;
    if (value >= (float) maximum) return maximum;
    return (int32_t) value;
}

static void drawThresholdValue(uint16_t slotX, uint16_t slotWidth,
    uint16_t nameX, uint16_t valueX, const char *name, uint8_t selected,
    int32_t value, uint8_t digits)
{
    char valueText[5];
    uint16_t background = selected ? MENU_SEL_BG : RGB565_BLACK;
    uint16_t nameForeground = selected ? MENU_SEL_NAME_FG : MENU_NORM_NAME_FG;
    uint16_t valueForeground = selected ? MENU_SEL_VAL_FG : MENU_NORM_VAL_FG;

    if (digits == 3u)
    {
        (void) snprintf(valueText, sizeof(valueText), "%3ld", (long) value);
    }
    else
    {
        (void) snprintf(valueText, sizeof(valueText), "%4ld", (long) value);
    }
    fillSolidRect(slotX, THR_TXT_Y, slotWidth, FONT_H, background);
    ips114_set_font(IPS114_8X16_FONT);
    ips114_set_color(nameForeground, background);
    ips114_show_string(nameX, THR_TXT_Y, name);
    ips114_set_color(valueForeground, background);
    ips114_show_string(valueX, THR_TXT_Y, valueText);
}

void renderThreshEdit(uint8_t visualDue)
{
    uint16_t bc = menuBorderColor();
    uint8_t legacyMode = (detectModeF >= 0.5f) ? 1u : 0u;
    float lowValue = legacyMode ? legacyCannyLowF : cannyLowF;
    float highValue = legacyMode ? legacyCannyHighF : cannyHighF;
    int32_t lowDisplay = thresholdDisplayValue(lowValue, 999);
    int32_t highDisplay = thresholdDisplayValue(highValue, 999);
    int32_t exposureDisplay = thresholdDisplayValue(exposureF, 9999);

    imageFrameViewStruct ori;
    imageFrameViewStruct detectPreview;
    uint8_t oriValid = (uint8_t) (imageGetFrameView(IMAGE_FRAME_ORIGINAL, &ori) &&
        (ori.pixels != 0));
    uint8_t previewValid = (uint8_t) (imageGetFrameView(IMAGE_FRAME_DETECT_PREVIEW, &detectPreview) &&
        (detectPreview.pixels != 0));
    uint8_t first = (thresholdRenderSnapshot.valid == 0u) ? 1u : 0u;
    uint8_t selectionChanged = (uint8_t) (first ||
        (thresholdRenderSnapshot.selection != threshSel));

    if (first || (thresholdRenderSnapshot.detectMode != legacyMode))
    {
        drawTitleBar(legacyMode ? "CANNY EDIT" : "BINARY EDIT", RGB565_BLACK, RGB565_GREEN);
    }

    if ((visualDue != 0u) &&
        (first || (thresholdRenderSnapshot.originalValid != oriValid) ||
         (oriValid && (thresholdRenderSnapshot.originalFrameSeq != ori.frameSeq))))
    {
        if (oriValid)
        {
            ips114_show_gray_image(THR_IMG_L_X, THR_IMG_Y, ori.pixels,
                ori.width, ori.height, THR_IMG_W, THR_IMG_H, 0u);
        }
        else
        {
            fillRect(THR_IMG_L_X, THR_IMG_Y, THR_IMG_W, THR_IMG_H, RGB565_BLACK);
        }
    }
    if ((visualDue != 0u) &&
        (first || (thresholdRenderSnapshot.previewValid != previewValid) ||
         (previewValid && (thresholdRenderSnapshot.previewFrameSeq != detectPreview.frameSeq))))
    {
        if (previewValid)
        {
            ips114_show_gray_image(THR_IMG_R_X, THR_IMG_Y, detectPreview.pixels,
                detectPreview.width, detectPreview.height, THR_IMG_W, THR_IMG_H, 0u);
        }
        else
        {
            fillRect(THR_IMG_R_X, THR_IMG_Y, THR_IMG_W, THR_IMG_H, RGB565_BLACK);
        }
    }

    if (first || (thresholdRenderSnapshot.lowValue != lowDisplay) ||
        (selectionChanged && ((threshSel == THRESH_SEL_CANNY_LOW) ||
            (thresholdRenderSnapshot.selection == THRESH_SEL_CANNY_LOW))))
        drawThresholdValue(THRESH_SLOT_LOW_X, THRESH_SLOT_LOW_WIDTH,
            THRESH_NAME_LOW_X, THRESH_VALUE_LOW_X, "Lo:",
            (uint8_t) (threshSel == THRESH_SEL_CANNY_LOW), lowDisplay, 3u);
    if (first || (thresholdRenderSnapshot.highValue != highDisplay) ||
        (selectionChanged && ((threshSel == THRESH_SEL_CANNY_HIGH) ||
            (thresholdRenderSnapshot.selection == THRESH_SEL_CANNY_HIGH))))
        drawThresholdValue(THRESH_SLOT_HIGH_X, THRESH_SLOT_HIGH_WIDTH,
            THRESH_NAME_HIGH_X, THRESH_VALUE_HIGH_X, "Hi:",
            (uint8_t) (threshSel == THRESH_SEL_CANNY_HIGH), highDisplay, 3u);
    if (first || (thresholdRenderSnapshot.exposureValue != exposureDisplay) ||
        (selectionChanged && ((threshSel == THRESH_SEL_EXPOSURE) ||
            (thresholdRenderSnapshot.selection == THRESH_SEL_EXPOSURE))))
        drawThresholdValue(THRESH_SLOT_EXPOSURE_X, THRESH_SLOT_EXPOSURE_WIDTH,
            THRESH_NAME_EXPOSURE_X, THRESH_VALUE_EXPOSURE_X, "Ex:",
            (uint8_t) (threshSel == THRESH_SEL_EXPOSURE), exposureDisplay, 4u);

    if (first || (thresholdRenderSnapshot.ownerColor != bc))
    {
        /* 竖分隔 + 横分隔落在两图之间/下方空隙，与外框同步操控权色。 */
        fillSolidRect(120u, ROW_Y(1), 1u,
            (uint16_t) (THR_IMG_Y + THR_IMG_H - ROW_Y(1) + 1u), bc);
        fillSolidRect(1u, (uint16_t) (THR_IMG_Y + THR_IMG_H + 2u),
            (uint16_t) (LCD_W - 2u), 1u, bc);
        drawFrameBorder(bc);
    }

    if (visualDue != 0u)
    {
        thresholdRenderSnapshot.originalFrameSeq = oriValid ? ori.frameSeq : 0u;
        thresholdRenderSnapshot.previewFrameSeq = previewValid ? detectPreview.frameSeq : 0u;
        thresholdRenderSnapshot.originalValid = oriValid;
        thresholdRenderSnapshot.previewValid = previewValid;
    }
    thresholdRenderSnapshot.lowValue = lowDisplay;
    thresholdRenderSnapshot.highValue = highDisplay;
    thresholdRenderSnapshot.exposureValue = exposureDisplay;
    thresholdRenderSnapshot.ownerColor = bc;
    thresholdRenderSnapshot.detectMode = legacyMode;
    thresholdRenderSnapshot.selection = threshSel;
    thresholdRenderSnapshot.valid = 1u;
}

/* 列表空行清理使用内框RGB565块覆盖，既清旧内容又不触碰外框。
 * 替代每帧全屏 ips114_clear()——全屏清屏会在清→重绘间产生整屏黑闪。 */
/* 整行铺底右界：有滚动条→滚动条左(SCROLLBAR_X-1)；无→右内框(LCD_W-2)。渲染前按 total 设。 */
static uint16_t listFillRightX = (uint16_t) (LCD_W - 2u);

static void fillBottomGutter(uint16_t y, uint16_t color)
{
    uint16_t top;
    if (y != ROW_Y(VISIBLE_ROWS)) return;
    top = (uint16_t) (y + FONT_H);
    if (top >= (uint16_t) (LCD_H - 1u)) return;
    fillSolidRect(1u, top, listFillRightX,
        (uint16_t) (LCD_H - 1u - top), color);
}

static void clearListRow(uint16_t y)
{
    fillSolidRect(1u, y, listFillRightX, FONT_H, RGB565_BLACK);
    fillBottomGutter(y, RGB565_BLACK);
}

/* 整行铺底色，顶到右界：选中/编辑整行强调，名/值由调用方另设色。
 * 修原选中态只反色字符、中间黑底不连成整行选中条的问题。 */
static void fillListRowBg(uint16_t y, uint16_t fg, uint16_t bg)
{
    ips114_set_color(fg, bg);
    fillSolidRect(1u, y, listFillRightX, FONT_H, bg);
    fillBottomGutter(y, bg);
}

/* 列表/HOME 局部渲染快照（变化检测防闪烁，对齐 core2/core0）：仅结构变化(进/出编辑、换页、换选中项、滚动、
 * 操控权边框色变、切状态后)才整页重绘；EDIT 态值变只局部重绘当前值。
 * clearScreenForState 调 menuRenderResetListSnapshot 复位 → 下次列表渲染为结构性，HOME 来源条强制重绘。 */
static menuStateEnum listLastState = (menuStateEnum) 0xFF;
static int16_t listLastPageIdx = -1;
static int16_t listLastOptIdx = -1;
static uint8_t listLastScrollTop = 0xFFu;
static uint16_t listLastBc = 0xFFFFu;
static uint8_t paramSlotsSurfaceValid;
static uint8_t paramSlotsLastSelection = 0xFFu;
static menuParamGlobalUiSnapshot paramSlotsLastUi;

void menuRenderResetListSnapshot(void)
{
    listLastState = (menuStateEnum) 0xFF;
    listLastPageIdx = -1;
    listLastOptIdx = -1;
    listLastScrollTop = 0xFFu;
    listLastBc = 0xFFFFu;
    paramSlotsSurfaceValid = 0u;
    paramSlotsLastSelection = 0xFFu;
    memset(&paramSlotsLastUi, 0xFF, sizeof(paramSlotsLastUi));
    homeLayoutColor = 0xFFFFu;
    memset(homeSlotValid, 0, sizeof(homeSlotValid));
    memset(homeSlotColor, 0, sizeof(homeSlotColor));
    memset(homeSlotBackground, 0, sizeof(homeSlotBackground));
    homeTitleColor = 0xFFFFu;
    memset(&thresholdRenderSnapshot, 0, sizeof(thresholdRenderSnapshot));
}

/* ============================================================
 * 页列表 / 选项列表(editing=1 时为编辑页, 高亮当前项显值)
 *   不全屏 clear(防黑闪): 进入页面时 clearScreenForState 已清屏一次,
 *   页内20ms事实刷新仅逐行脏区覆盖(clearListRow)。
 * ============================================================ */
void renderPageList(void)
{
    uint16_t bc = menuBorderColor();
    /* 结构变化才整页重绘(防周期空刷闪烁)：切入页列表 / 换选中页 / 滚动 / 边框色变。 */
    uint8_t structural = (uint8_t) (listLastState != MENU_PAGE_LIST
        || listLastPageIdx != (int16_t) pageIdx || listLastScrollTop != scrollTop
        || listLastBc != bc);
    uint8_t selectionOnly = (uint8_t) ((listLastState == MENU_PAGE_LIST) &&
        (listLastScrollTop == scrollTop) && (listLastBc == bc) &&
        (listLastPageIdx != (int16_t) pageIdx));
    if (!structural) return;

    listFillRightX = (menuPageCount > VISIBLE_ROWS) ? (uint16_t) (SCROLLBAR_X - 1u) : (uint16_t) (LCD_W - 2u);
    if (selectionOnly == 0u)
        drawTitleBar("PAGES", RGB565_BLACK, RGB565_GREEN);

    uint8_t top = scrollTop;
    for (uint8_t r = 0u; r < VISIBLE_ROWS; r++)
    {
        uint8_t idx = (uint8_t) (top + r);
        uint16_t y = ROW_Y((uint16_t) (r + 1u));
        if ((selectionOnly != 0u) && (idx != (uint8_t) pageIdx) &&
            (idx != (uint8_t) listLastPageIdx)) continue;
        if (idx >= menuPageCount) { clearListRow(y); continue; }
        if (idx == (uint8_t) pageIdx)
        {
            fillListRowBg(y, MENU_SEL_NAME_FG, MENU_SEL_BG); /* 选中整行青底，名黑(页列表无数值) */
            ips114_show_string(MENU_MARK_X, y, ">");
            ips114_show_string(MENU_ITEM_X, y, menuPages[idx].name);
        }
        else
        {
            clearListRow(y);
            ips114_set_color(MENU_NORM_NAME_FG, RGB565_BLACK);
            ips114_show_string(MENU_ITEM_X, y, menuPages[idx].name);
        }
        ips114_set_color(RGB565_GREEN, RGB565_BLACK);
    }
    ips114_set_color(RGB565_GREEN, RGB565_BLACK);
    if (selectionOnly == 0u)
    {
        drawScrollbar(menuPageCount, scrollTop, bc);
        drawFrameBorder(bc);
    }
    listLastState = MENU_PAGE_LIST;
    listLastPageIdx = (int16_t) pageIdx;
    listLastScrollTop = scrollTop;
    listLastOptIdx = -1;
    listLastBc = bc;
}

void renderOptionList(uint8_t editing)
{
    if ((editing == 0u) && (pageIdx >= 0) &&
        ((uint8_t) pageIdx == paramSlotsPageIndex))
    {
        char line[32];
        menuParamGlobalUiSnapshot globalUi;
        uint16_t bc = menuBorderColor();
        uint8_t fullRedraw;
        menuParamGlobalGetUi(&globalUi);
        listFillRightX = (uint16_t) (LCD_W - 2u);
        fullRedraw = (uint8_t) (paramSlotsSurfaceValid == 0u);
        if (fullRedraw != 0u)
        {
            uint8_t row;
            drawTitleBar("PARAM SLOTS", RGB565_BLACK, RGB565_GREEN);
            for (row = 1u; row < 8u; row++) clearListRow(ROW_Y(row));
            ips114_set_color(RGB565_GREEN, RGB565_BLACK);
            ips114_show_string(8u, ROW_Y(5u), "K2/K3 SLOT");
            ips114_show_string(8u, ROW_Y(6u), "K1L SAVE K4 LOAD");
            ips114_show_string(8u, ROW_Y(7u), "K5 BACK");
            drawFrameBorder(bc);
            paramSlotsSurfaceValid = 1u;
        }
        if (fullRedraw != 0u || paramSlotsLastSelection !=
            (uint8_t) paramSlotSelection)
        {
            fillListRowBg(ROW_Y(1u), MENU_SEL_NAME_FG, MENU_SEL_BG);
            (void) snprintf(line, sizeof(line), "> SELECT        SLOT %u",
                (unsigned) ((uint8_t) paramSlotSelection));
            ips114_show_string(MENU_MARK_X, ROW_Y(1u), line);
            paramSlotsLastSelection = (uint8_t) paramSlotSelection;
        }
        if (fullRedraw != 0u || paramSlotsLastUi.slotUiState !=
            globalUi.slotUiState)
        {
            static const char *const slotText[] = {
                "UNKNOWN", "CHECKING", "FULL", "EMPTY", "PARTIAL",
                "INVALID", "UNAVAILABLE"};
            uint8_t state = globalUi.slotUiState;
            if (state > PARAM_SYNC_SLOT_UI_UNAVAILABLE)
                state = PARAM_SYNC_SLOT_UI_UNKNOWN;
            clearListRow(ROW_Y(2u));
            (void) snprintf(line, sizeof(line), "SLOT: %s", slotText[state]);
            ips114_set_color((state == PARAM_SYNC_SLOT_UI_FULL) ? RGB565_GREEN :
                ((state == PARAM_SYNC_SLOT_UI_EMPTY) ? RGB565_CYAN : RGB565_YELLOW),
                RGB565_BLACK);
            ips114_show_string(24u, ROW_Y(2u), line);
        }
        if (globalUi.state == MENU_PARAM_GLOBAL_QUEUED)
            (void) snprintf(line, sizeof(line), "TASK: QUEUED");
        else if (globalUi.state == MENU_PARAM_GLOBAL_PROGRESS)
            (void) snprintf(line, sizeof(line), "RUN: C%u PH%u",
                (unsigned) globalUi.target, (unsigned) globalUi.phase);
        else if (globalUi.state == MENU_PARAM_GLOBAL_SUCCESS)
            (void) snprintf(line, sizeof(line), "TASK: SUCCESS");
        else if (globalUi.state == MENU_PARAM_GLOBAL_FAILED)
        {
            uint32_t diagnostic = globalUi.diagnostic;
            (void) snprintf(line, sizeof(line),
                "F:C%uE%u P%uO%uS%uD%u",
                (unsigned) globalUi.target, (unsigned) globalUi.error,
                (unsigned) ((diagnostic >> 16) & 0xFFu),
                (unsigned) (diagnostic & 0xFFu),
                (unsigned) ((diagnostic >> 8) & 0xFFu),
                (unsigned) ((diagnostic >> 24) & 0xFFu));
        }
        else
            (void) snprintf(line, sizeof(line), "TASK: READY");
        if (fullRedraw != 0u || memcmp(&paramSlotsLastUi, &globalUi,
                sizeof(globalUi)) != 0)
        {
            clearListRow(ROW_Y(3u));
            ips114_set_color(globalUi.state == MENU_PARAM_GLOBAL_SUCCESS ? RGB565_GREEN :
                (globalUi.state == MENU_PARAM_GLOBAL_FAILED ? RGB565_RED : RGB565_CYAN),
                RGB565_BLACK);
            ips114_show_string(24u, ROW_Y(3u), line);
        }
        paramSlotsLastUi = globalUi;
        listLastState = MENU_OPTION_LIST;
        listLastPageIdx = (int16_t) pageIdx;
        listLastOptIdx = (int16_t) optIdx;
        listLastScrollTop = scrollTop;
        listLastBc = bc;
        return;
    }
    uint16_t bc = menuBorderColor();
    menuPageStruct* pg = &menuPages[pageIdx];
    uint8_t curIsEdit = (uint8_t) (editing != 0u);
    /* 结构变化判定(对齐 core2/core0)：切入 / 进出编辑 / 换选中项 / 滚动 / 边框色变 → 整页重绘；
     * EDIT 态值变(同态同项同滚动同边框色)只局部重绘当前值，消周期全页重绘闪烁。 */
    uint8_t enteringList = (uint8_t) (listLastState != MENU_OPTION_LIST && listLastState != MENU_EDIT);
    uint8_t editTransition = (uint8_t) ((listLastState == MENU_EDIT) != curIsEdit);
    uint8_t structural = (uint8_t) (enteringList || editTransition
        || listLastPageIdx != (int16_t) pageIdx
        || listLastOptIdx != (int16_t) optIdx || listLastScrollTop != scrollTop
        || listLastBc != bc);
    uint8_t selectionOnly = (uint8_t) ((!enteringList) && (!editTransition) &&
        (listLastPageIdx == (int16_t) pageIdx) &&
        (listLastScrollTop == scrollTop) && (listLastBc == bc) &&
        (listLastOptIdx != (int16_t) optIdx));

    if (structural)
    {
        listFillRightX = (pg->optionCount > VISIBLE_ROWS) ? (uint16_t) (SCROLLBAR_X - 1u) : (uint16_t) (LCD_W - 2u);
        if (selectionOnly == 0u)
            drawTitleBar(pg->name, RGB565_BLACK, RGB565_GREEN);

        uint8_t top = scrollTop;
        for (uint8_t r = 0u; r < VISIBLE_ROWS; r++)
        {
            uint8_t idx = (uint8_t) (top + r);
            uint16_t y = ROW_Y((uint16_t) (r + 1u));
            uint8_t sel;
            if ((selectionOnly != 0u) && (idx != (uint8_t) optIdx) &&
                (idx != (uint8_t) listLastOptIdx)) continue;
            if (idx >= pg->optionCount) { clearListRow(y); continue; }
            sel = (idx == (uint8_t) optIdx);

            if (sel && editing)
            {
                /* 编辑行：整行黄底强调，名黑/值红（非仅数值反相） */
                fillListRowBg(y, MENU_EDIT_NAME_FG, MENU_EDIT_BG);
                ips114_show_string(MENU_MARK_X, y, "*");
                ips114_show_string(MENU_ITEM_X, y, pg->optName[idx]);
                ips114_set_color(MENU_EDIT_VAL_FG, MENU_EDIT_BG);
                menuFloatDisplayShow(MENU_PARAM_VALUE_X, y,
                    (double) (*pg->opt[idx]),
                    (pg->decimals[idx] != 0u)
                        ? pg->decimals[idx]
                        : menuFloatDisplayDecimalsForValueAndStep(
                            (double) (*pg->opt[idx]), pg->stepS[idx]));
            }
            else if (sel)
            {
                /* 选中行：整行青底，名黑/值蓝（整行铺底，修原只反色字符问题） */
                fillListRowBg(y, MENU_SEL_NAME_FG, MENU_SEL_BG);
                ips114_show_string(MENU_MARK_X, y, ">");
                ips114_show_string(MENU_ITEM_X, y, pg->optName[idx]);
                ips114_set_color(MENU_SEL_VAL_FG, MENU_SEL_BG);
                menuFloatDisplayShow(MENU_PARAM_VALUE_X, y,
                    (double) (*pg->opt[idx]),
                    (pg->decimals[idx] != 0u)
                        ? pg->decimals[idx]
                        : menuFloatDisplayDecimalsForValueAndStep(
                            (double) (*pg->opt[idx]), pg->stepS[idx]));
            }
            else
            {
                /* 普通行：黑底，名绿/值白 */
                clearListRow(y);
                ips114_set_color(MENU_NORM_NAME_FG, RGB565_BLACK);
                ips114_show_string(MENU_ITEM_X, y, pg->optName[idx]);
                ips114_set_color(MENU_NORM_VAL_FG, RGB565_BLACK);
                menuFloatDisplayShow(MENU_PARAM_VALUE_X, y,
                    (double) (*pg->opt[idx]),
                    (pg->decimals[idx] != 0u)
                        ? pg->decimals[idx]
                        : menuFloatDisplayDecimalsForValueAndStep(
                            (double) (*pg->opt[idx]), pg->stepS[idx]));
            }
            ips114_set_color(RGB565_GREEN, RGB565_BLACK);
        }
        ips114_set_color(RGB565_GREEN, RGB565_BLACK);
        if (selectionOnly == 0u)
        {
            drawScrollbar(pg->optionCount, scrollTop, bc);
            drawFrameBorder(bc);
        }
    }
    else if (editing)
    {
        /* 值局部刷新：仅当前选中项数值(黄底红字)，不动整行/名/边框/滚动条 → 消整页重绘闪烁 */
        uint16_t y = ROW_Y((uint16_t) ((uint8_t) optIdx - scrollTop + 1u));
        ips114_set_color(MENU_EDIT_VAL_FG, MENU_EDIT_BG);
        menuFloatDisplayShow(MENU_PARAM_VALUE_X, y,
            (double) (*pg->opt[optIdx]),
            (pg->decimals[optIdx] != 0u)
                ? pg->decimals[optIdx]
                : menuFloatDisplayDecimalsForValueAndStep(
                    (double) (*pg->opt[optIdx]), pg->stepS[optIdx]));
        ips114_set_color(RGB565_GREEN, RGB565_BLACK);
    }

    listLastState = curIsEdit ? MENU_EDIT : MENU_OPTION_LIST;
    listLastPageIdx = (int16_t) pageIdx;
    listLastOptIdx = (int16_t) optIdx;
    listLastScrollTop = scrollTop;
    listLastBc = bc;
}
