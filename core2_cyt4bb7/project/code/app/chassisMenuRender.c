#include "chassisMenuInternal.h"

#include "chassisApplication.h"
#include "core0Loop.h" /* runtime snapshot：HOME 显示真实运行态 */
#include "chassisLink.h" /* chassisLinkIsAlive/GetCore0Alive：等待屏显示 core1/core0 双链路状态 */
#include "IMU.h" /* HOME YAWrad行通过应用快照观察1ms姿态解算结果 */
#include "loraNavControl.h"
#include "loraRemote.h"
#include "menuFloatDisplayInternal.h"
#include "motorControl.h" /* HOME 失控锁定提示 motorControlIsRunawayLatched */
#include "zf_device_ips114.h"
#include "zf_common_font.h"

#include <stdio.h>
#include <string.h>

/* 运行态显示名（与 runtime snapshot/carRunStateEnum 同序：0=WAIT 1=485 2=LoRa(联机) 3=LoRa(脱机兜底)）。
 * 模式3(LORA_LINKED)与模式4(MODE4)对操作员同为 LoRa 双摇杆遥控，故同显 "LoRa"（用户要求脱机兜底也显 LoRa）。*/
static const char* const chassisRunStateNames[4] = {"WAIT", "485 ", "LoRa", "LoRa"};

/* 三态列表行配色（统一规范 docs/MENU_UI_CONVENTION.md §3：名/值始终不同前景色）：
 *   普通(非选中)   底黑   名绿   值白
 *   选中(未编辑)   底青   名黑   值蓝
 *   编辑中         底黄   名黑   值红 */
#define MENU_NORM_NAME_FG (RGB565_GREEN)
#define MENU_NORM_VAL_FG  (RGB565_WHITE)
#define MENU_SEL_BG       (RGB565_CYAN)
#define MENU_SEL_NAME_FG  (RGB565_BLACK)
#define MENU_SEL_VAL_FG   (RGB565_BLUE)
#define MENU_EDIT_BG      (RGB565_YELLOW)
#define MENU_EDIT_NAME_FG (RGB565_BLACK)
#define MENU_EDIT_VAL_FG  (RGB565_RED)

#define MENU_TEXT_X      (COL_X(1u))
#define MENU_MARK_X      (COL_X(1u))
#define MENU_ITEM_X      (COL_X(2u))
#define MENU_VAL_X       (COL_X(13u))
#define MENU_TITLE_Y     (1u)

/* 标题与列表均以RGB565矩形覆盖内框；列表右界避开滚动槽和右外框。 */

typedef enum { OPT_ROW_NORMAL = 0, OPT_ROW_SELECTED, OPT_ROW_EDITING } optRowStyleEnum;

static void fillSolidRect(uint16_t left, uint16_t top,
    uint16_t width, uint16_t height, uint16_t color);

static void drawFrameBorder(uint16_t color)
{
    fillSolidRect(0u, 0u, LCD_W, 1u, color);
    fillSolidRect(0u, (uint16_t) (LCD_H - 1u), LCD_W, 1u, color);
    fillSolidRect(0u, 0u, 1u, LCD_H, color);
    fillSolidRect((uint16_t) (LCD_W - 1u), 0u, 1u, LCD_H, color);
}

static void drawSectionDivider(uint16_t y, uint16_t color)
{
    fillSolidRect(1u, y, (uint16_t) (LCD_W - 2u), 1u, color);
}

/* ============================================================
 * 防闪烁机制（仿 core0 menuRender，硬要求）：
 *   ① 静态元素首帧绘制 + 变化检测（lastXxx 标记，不变跳过重绘）
 *   ② 刷新节流（chassisMenuRenderTick 用 displayDue gate）
 *   ③ 局部刷新 + 定宽覆盖（行清只覆盖内框内容区，不擦滚动条/外框；EDIT 值变只重绘当前值）
 *   ④ 切状态才 ips114_clear（chassisMenuClearScreen）
 * ============================================================ */

/* 上次渲染快照（变化检测，避免无变化重绘 → 防闪烁核心） */
static chassisMenuStateEnum lastState = (chassisMenuStateEnum) 0xFF;
static int8_t lastPageIdx = -1;
static int8_t lastOptIdx = -1;
static uint8_t lastScrollTop = 0xFFu;
static uint8_t lastBrightness = 0xFFu;
static uint16_t lastHomeTitleColor = 0xFFFFu;
static uint16_t lastHomeFrameColor = 0xFFFFu;
static char homeTextCache[8][14];
static uint16_t homeTextColor[8];
static int32_t homeNumberCache[6];
static uint16_t homeNumberColor[6];
static char homeFooterCache[40];
static uint16_t homeFooterColor = 0xFFFFu;
static uint8_t lastWaitC1 = 0xFFu;
static uint8_t lastWaitC0Display = 0xFFu;
static uint8_t paramSlotsSurfaceValid;
static uint8_t paramSlotsLastSelection = 0xFFu;
static core2ParamGlobalUiSnapshot paramSlotsLastUi;

#define HOME_TEXT_COLUMNS (13u)
#define HOME_LEFT_VALUE_X (38u)
#define HOME_RIGHT_VALUE_X (158u)
#define HOME_TILE_MAX_WIDTH (96u)
#define HOME_TILE_MAX_HEIGHT (12u)
#define SOLID_FILL_BUFFER_PIXELS (240u)
static uint16_t homeTileBuffer[HOME_TILE_MAX_WIDTH * HOME_TILE_MAX_HEIGHT];
static uint16_t solidFillBuffer[SOLID_FILL_BUFFER_PIXELS];

static void fillSolidRect(uint16_t left, uint16_t top,
    uint16_t width, uint16_t height, uint16_t color)
{
    uint16_t rowsPerTransfer;
    uint16_t rows;
    uint16_t y = top;
    uint16_t i;

    if ((width == 0u) || (height == 0u) || (width > SOLID_FILL_BUFFER_PIXELS)) return;
    rowsPerTransfer = (uint16_t) (SOLID_FILL_BUFFER_PIXELS / width);
    if (rowsPerTransfer == 0u) rowsPerTransfer = 1u;
    for (i = 0u; i < SOLID_FILL_BUFFER_PIXELS; i++) solidFillBuffer[i] = color;
    while (height > 0u)
    {
        rows = (height < rowsPerTransfer) ? height : rowsPerTransfer;
        ips114_show_rgb565_image(left, y, solidFillBuffer,
            width, rows, width, rows, 0u);
        y = (uint16_t) (y + rows);
        height = (uint16_t) (height - rows);
    }
}

static void clearPixelRect(uint16_t left, uint16_t top,
    uint16_t right, uint16_t bottom, uint16_t color)
{
    uint16_t width = (uint16_t) (right - left + 1u);
    uint16_t height = (uint16_t) (bottom - top + 1u);
    uint32_t count = (uint32_t) width * height;
    uint32_t i;

    if ((width > HOME_TILE_MAX_WIDTH) || (height > HOME_TILE_MAX_HEIGHT)) return;
    for (i = 0u; i < count; i++)
    {
        homeTileBuffer[i] = color;
    }
    ips114_show_rgb565_image(left, top, homeTileBuffer,
        width, height, width, height, 0u);
}

static void drawHomeTextSlot(uint8_t slot, uint16_t x, uint16_t y,
    const char *value, uint16_t color)
{
    char padded[HOME_TEXT_COLUMNS + 1u];
    uint8_t i = 0u;

    if ((slot >= 8u) || (value == 0)) return;
    if ((strcmp(homeTextCache[slot], value) == 0) &&
        (homeTextColor[slot] == color)) return;

    memset(padded, ' ', HOME_TEXT_COLUMNS);
    while ((i < HOME_TEXT_COLUMNS) && (value[i] != '\0'))
    {
        padded[i] = value[i];
        i++;
    }
    padded[HOME_TEXT_COLUMNS] = '\0';
    ips114_set_color(color, RGB565_BLACK);
    ips114_show_string(x, y, padded);
    strncpy(homeTextCache[slot], value, HOME_TEXT_COLUMNS);
    homeTextCache[slot][HOME_TEXT_COLUMNS] = '\0';
    homeTextColor[slot] = color;
}

static int32_t quantizeTenth(float value)
{
    float scaled = value * 10.0f;
    return (int32_t) ((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}

static void drawHomeNumberSlot(uint8_t slot, uint16_t x, uint16_t y,
    float value, uint8_t valid, uint16_t color)
{
    int32_t quantized;
    if (slot >= 6u) return;
    quantized = (valid != 0u) ? quantizeTenth(value) : INT32_MIN;
    if ((homeNumberCache[slot] == quantized) &&
        (homeNumberColor[slot] == color)) return;

    clearPixelRect(x, y, (uint16_t) (x + 77u), (uint16_t) (y + 7u), RGB565_BLACK);
    ips114_set_color(color, RGB565_BLACK);
    if (valid != 0u)
    {
        ips114_show_float(x, y, (double) value, 4u, 1u);
    }
    else
    {
        ips114_show_string(x, y, "--");
    }
    homeNumberCache[slot] = quantized;
    homeNumberColor[slot] = color;
}

static void drawHomeFooter(const char *text, uint16_t color)
{
    char padded[40];
    uint8_t i = 0u;
    if (text == 0) return;
    if ((strcmp(homeFooterCache, text) == 0) && (homeFooterColor == color)) return;
    memset(padded, ' ', 39u);
    while ((i < 39u) && (text[i] != '\0'))
    {
        padded[i] = text[i];
        i++;
    }
    padded[39] = '\0';
    ips114_set_color(color, RGB565_BLACK);
    ips114_show_string(2u, 122u, padded);
    strncpy(homeFooterCache, text, 39u);
    homeFooterCache[39] = '\0';
    homeFooterColor = color;
}

static void drawBrightnessBar(uint8_t brightness)
{
    uint8_t filled;
    uint8_t cell;
    uint16_t x;
    uint16_t y;
    const uint16_t x0 = 32u;
    const uint16_t y0 = 106u;
    if (brightness > 100u) brightness = 100u;
    if (lastBrightness == brightness) return;
    filled = (uint8_t) (((uint16_t) brightness * 12u + 50u) / 100u);
    ips114_set_font(IPS114_6X8_FONT);
    ips114_set_color(RGB565_WHITE, RGB565_BLACK);
    ips114_show_string(2u, y0, "LIT");
    for (y = 0u; y < HOME_TILE_MAX_HEIGHT; y++)
    {
        for (x = 0u; x < HOME_TILE_MAX_WIDTH; x++)
        {
            cell = (uint8_t) (x / 8u);
            homeTileBuffer[(uint32_t) y * HOME_TILE_MAX_WIDTH + x] =
                ((x % 8u) < 7u) ?
                    ((cell < filled) ? RGB565_CYAN : RGB565_GRAY) : RGB565_BLACK;
        }
    }
    ips114_show_rgb565_image(x0, y0, homeTileBuffer,
        HOME_TILE_MAX_WIDTH, HOME_TILE_MAX_HEIGHT,
        HOME_TILE_MAX_WIDTH, HOME_TILE_MAX_HEIGHT, 0u);
    ips114_set_color(RGB565_WHITE, RGB565_BLACK);
    ips114_show_string(132u, y0, "K2- K3+");
    lastBrightness = brightness;
}

/* 整行铺底右界：有滚动条→滚动条左(SCROLLBAR_X-1)；无→右内框(LCD_W-2)。渲染前按 total 设。 */
static uint16_t listFillRightX = (uint16_t) (LCD_W - 2u);

static void fillBottomGutter(uint8_t row, uint16_t color)
{
    uint16_t y = ROW_Y(row);
    if (row != VISIBLE_ROWS) return;
    fillSolidRect(1u, (uint16_t) (y + FONT_H), listFillRightX,
        (uint16_t) ((LCD_H - 1u) - (y + FONT_H)), color);
}

/* 列表空行清理（铺黑到右界，含右侧空隙→消选中条移走后残留的高亮色）。 */
static void clearListRow(uint8_t row)
{
    uint16_t y = ROW_Y(row);
    ips114_set_color(RGB565_GREEN, RGB565_BLACK);
    fillSolidRect(1u, y, listFillRightX, FONT_H, RGB565_BLACK);
    fillBottomGutter(row, RGB565_BLACK);
}

/* 选中/编辑整行铺底色，顶到右界但不触碰左右外框。
 * 命名与 core0/core1 menuRender 的 fillListRowBg 统一（core2 用 row+ROW_Y 入参）。 */
static void fillListRowBg(uint8_t row, uint16_t fg, uint16_t bg)
{
    uint16_t y = ROW_Y(row);
    ips114_set_color(fg, bg);
    fillSolidRect(1u, y, listFillRightX, FONT_H, bg);
    fillBottomGutter(row, bg);
}

void chassisMenuClearScreen(void)
{
    ips114_clear();
    chassisForceRedraw = 1u;
    /* 复位快照，强制下次全画 */
    lastState = (chassisMenuStateEnum) 0xFF;
    lastPageIdx = -1;
    lastOptIdx = -1;
    lastScrollTop = 0xFFu;
    lastBrightness = 0xFFu;
    lastHomeTitleColor = 0xFFFFu;
    lastHomeFrameColor = 0xFFFFu;
    memset(homeTextCache, 0, sizeof(homeTextCache));
    memset(homeTextColor, 0xFF, sizeof(homeTextColor));
    memset(homeFooterCache, 0, sizeof(homeFooterCache));
    homeFooterColor = 0xFFFFu;
    lastWaitC1 = 0xFFu;
    lastWaitC0Display = 0xFFu;
    paramSlotsSurfaceValid = 0u;
    paramSlotsLastSelection = 0xFFu;
    memset(&paramSlotsLastUi, 0xFF, sizeof(paramSlotsLastUi));
    {
        uint8_t i;
        for (i = 0u; i < 6u; i++)
        {
            homeNumberCache[i] = INT32_MIN;
            homeNumberColor[i] = 0xFFFFu;
        }
    }
}

static void drawTitleEx(const char* title, uint16_t fg, uint16_t bg)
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

/* 标题栏（静态：仅状态/页变化时重绘） */
static void drawTitle(const char* title)
{
    drawTitleEx(title, RGB565_BLACK, RGB565_GREEN);
}

/* 列表右侧滚动滑块：自清槽（先清 SCROLLBAR_X..LCD_W-2 槽区，消旧滑块残留），再画轨道 + 滑块。
 * 不触右外框(x=LCD_W-1)。仅在 total>visible 时绘制。 */
static void drawScrollbar(uint8_t total, uint8_t top)
{
    uint16_t trackTop = ROW_Y(1u);
    uint16_t trackBot = (uint16_t) (LCD_H - 2u);
    uint16_t trackH;
    uint16_t thumbH;
    uint16_t thumbY;

    if (total <= VISIBLE_ROWS) return;
    trackH = (uint16_t) (trackBot - trackTop);

    /* 自清槽：清整个槽区(轨道 + 旧滑块) → 消滚动时旧滑块横线残留 */
    fillSolidRect(SCROLLBAR_X, trackTop,
        (uint16_t) ((LCD_W - 2u) - SCROLLBAR_X + 1u), trackH, RGB565_BLACK);
    fillSolidRect(SCROLLBAR_X, trackTop, 1u, trackH, RGB565_GREEN);
    fillSolidRect((uint16_t) (LCD_W - 2u), trackTop, 1u, trackH, RGB565_GREEN);

    thumbH = (uint16_t) ((uint32_t) trackH * VISIBLE_ROWS / total);
    if (thumbH < 6u) thumbH = 6u;
    thumbY = (uint16_t) (trackTop + (uint32_t) (trackH - thumbH) * top / (uint16_t) (total - VISIBLE_ROWS));

    if ((uint16_t) (thumbY + thumbH) > trackBot)
        thumbH = (uint16_t) (trackBot - thumbY);
    fillSolidRect((uint16_t) (SCROLLBAR_X + 1u), thumbY,
        (uint16_t) ((LCD_W - 3u) - (SCROLLBAR_X + 1u) + 1u), thumbH, RGB565_GREEN);
}

/* ---- 发车页（HOME）：底盘状态总览（仿 core0 renderHome，换底盘量）---- */
void chassisRenderHome(void)
{
    chassisApplicationSnapshotStruct chassisSnapshot;
    motorControlSnapshotStruct motorSnapshot;
    loraRemoteSnapshotStruct loraSnapshot;
    loraNavControlSnapshotStruct navSnapshot;
    core2RuntimeSnapshotStruct runtimeSnapshot;
    uint16_t titleColor;
    uint16_t frameColor;
    const char *modeText;
    const char *gateText;
    const char *causeText;
    const char *navText;
    const char *wheelText;
    uint8_t motionValid;
    uint8_t yawValid;
    uint8_t runaway;
    uint8_t redrawStatic = (uint8_t) (chassisForceRedraw || lastState != CHASSIS_MENU_HOME);

    chassisApplicationGetSnapshot(&chassisSnapshot);
    motorControlGetSnapshot(&motorSnapshot);
    loraRemoteGetSnapshot(&loraSnapshot);
    loraNavControlGetSnapshot(&navSnapshot);
    core2RuntimeGetSnapshot(&runtimeSnapshot);
    runaway = motorSnapshot.runawayLatched;
    motionValid = (uint8_t) ((chassisSnapshot.valid != 0u) &&
        (runtimeSnapshot.valid != 0u));
    yawValid = (uint8_t) ((chassisSnapshot.valid != 0u) &&
        (chassisSnapshot.attitudeHealthy != 0u) &&
        (chassisSnapshot.attitudeDataFresh != 0u));
    titleColor = (runtimeSnapshot.estop || runaway) ? RGB565_RED :
        ((runtimeSnapshot.runState == 0u) || runtimeSnapshot.standalone || runtimeSnapshot.rejoin ||
         (runtimeSnapshot.commandFresh == 0u)) ? RGB565_YELLOW : RGB565_GREEN;
    frameColor = titleColor;

    if (redrawStatic || (lastHomeTitleColor != titleColor))
    {
        drawTitleEx("  CORE2 CHASSIS  ", RGB565_BLACK, titleColor);
        lastHomeTitleColor = titleColor;
    }
    if (redrawStatic)
    {
        static const char *const leftLabels[7] =
            {"MODE", "CMDX", "CMDY", "CMDW", "ACTX", "ACTY", "YAWrad"};
        static const char *const rightLabels[7] =
            {"LINK", "GATE", "LORA", "NAV", "WHEEL", "STATE", "CAUSE"};
        uint8_t row;
        ips114_set_font(IPS114_6X8_FONT);
        ips114_set_color(RGB565_GRAY, RGB565_BLACK);
        for (row = 0u; row < 7u; row++)
        {
            uint16_t y = (uint16_t) (18u + (uint16_t) row * 12u);
            ips114_show_string(2u, y, leftLabels[row]);
            ips114_show_string(122u, y, rightLabels[row]);
        }
        ips114_draw_line(119u, 17u, 119u, 103u, RGB565_GRAY);
        drawSectionDivider(104u, RGB565_GRAY);
        drawSectionDivider(119u, RGB565_GRAY);
    }

    modeText = (runtimeSnapshot.runState < 4u) ?
        chassisRunStateNames[runtimeSnapshot.runState] : "?";
    gateText = runtimeSnapshot.estop ? "ESTOP" :
        (!runtimeSnapshot.enabled ? "BLOCK" :
         (runtimeSnapshot.launched ? "GO" : "ARM WAIT"));
    causeText = runaway ? "RUNAWAY" :
        (runtimeSnapshot.estop ? "ESTOP" :
         (runtimeSnapshot.rejoin ? "REJOIN" :
          ((runtimeSnapshot.commandFresh == 0u) ? "CMD STALE" : "--")));
    switch (navSnapshot.state)
    {
        case LORA_NAV_RECORDING: navText = "RECORD"; break;
        case LORA_NAV_READY: navText = "READY"; break;
        case LORA_NAV_REPLAYING: navText = "REPLAY"; break;
        case LORA_NAV_DONE: navText = "DONE"; break;
        case LORA_NAV_ERROR: navText = "ERROR"; break;
        default: navText = "IDLE"; break;
    }
    wheelText = runaway ? "SAT LOCK" : "NORMAL";

    ips114_set_font(IPS114_6X8_FONT);
    drawHomeTextSlot(0u, HOME_LEFT_VALUE_X, 18u, modeText,
        runtimeSnapshot.standalone ? RGB565_YELLOW : RGB565_WHITE);
    drawHomeTextSlot(1u, HOME_RIGHT_VALUE_X, 18u,
        (runtimeSnapshot.core1LinkReady && runtimeSnapshot.core0ViaCore1Ready) ?
            "C1 OK C0 OK" :
            (runtimeSnapshot.core1LinkReady ? "C1 OK C0 WAIT" : "C1 LOST C0 --"),
        (runtimeSnapshot.core1LinkReady && runtimeSnapshot.core0ViaCore1Ready) ?
            RGB565_GREEN : RGB565_RED);
    drawHomeTextSlot(2u, HOME_RIGHT_VALUE_X, 30u, gateText,
        (runtimeSnapshot.estop || !runtimeSnapshot.enabled) ? RGB565_RED :
            (runtimeSnapshot.launched ? RGB565_GREEN : RGB565_YELLOW));
    drawHomeTextSlot(3u, HOME_RIGHT_VALUE_X, 42u,
        !loraSnapshot.linkAlive ? "LOST" :
            (loraSnapshot.unlocked ? "OK UNLOCK" : "OK LOCK"),
        !loraSnapshot.linkAlive ? RGB565_RED :
            (loraSnapshot.unlocked ? RGB565_GREEN : RGB565_YELLOW));
    drawHomeTextSlot(4u, HOME_RIGHT_VALUE_X, 54u, navText,
        (navSnapshot.state == LORA_NAV_ERROR) ? RGB565_RED :
            ((navSnapshot.state == LORA_NAV_REPLAYING) ? RGB565_CYAN : RGB565_WHITE));
    drawHomeTextSlot(5u, HOME_RIGHT_VALUE_X, 66u, wheelText,
        runaway ? RGB565_RED : RGB565_WHITE);
    drawHomeTextSlot(6u, HOME_RIGHT_VALUE_X, 78u,
        runaway ? "LOCKED" : "CONTROL OK", runaway ? RGB565_RED : RGB565_GREEN);
    drawHomeTextSlot(7u, HOME_RIGHT_VALUE_X, 90u, causeText,
        (strcmp(causeText, "--") == 0) ? RGB565_WHITE : RGB565_RED);

    drawHomeNumberSlot(0u, HOME_LEFT_VALUE_X, 30u,
        chassisSnapshot.targetCommand.vx, motionValid, RGB565_WHITE);
    drawHomeNumberSlot(1u, HOME_LEFT_VALUE_X, 42u,
        chassisSnapshot.targetCommand.vy, motionValid, RGB565_WHITE);
    drawHomeNumberSlot(2u, HOME_LEFT_VALUE_X, 54u,
        chassisSnapshot.targetCommand.wz, motionValid, RGB565_WHITE);
    drawHomeNumberSlot(3u, HOME_LEFT_VALUE_X, 66u,
        chassisSnapshot.actualSpeed.vx, motionValid, RGB565_GREEN);
    drawHomeNumberSlot(4u, HOME_LEFT_VALUE_X, 78u,
        chassisSnapshot.actualSpeed.vy, motionValid, RGB565_GREEN);
    drawHomeNumberSlot(5u, HOME_LEFT_VALUE_X, 90u,
        chassisSnapshot.imu.yawAngle, yawValid, RGB565_GREEN);
    drawBrightnessBar((uint8_t) chassisMenuWorkingParams.lightStripBrightness);

    ips114_set_font(IPS114_6X8_FONT);
    if (motorControlIsRunawayLatched())
    {
        drawHomeFooter("RUNAWAY  K5 LONG: UNLOCK", RGB565_RED);
    }
    else
    {
        drawHomeFooter((strcmp(causeText, "--") == 0) ?
            "K4 MENU  K1 SAVE  K1L CLEAR" : causeText,
            (strcmp(causeText, "--") == 0) ? RGB565_GRAY : RGB565_RED);
    }
    if (lastHomeFrameColor != frameColor)
    {
        drawFrameBorder(frameColor);
        lastHomeFrameColor = frameColor;
    }
    ips114_set_font(IPS114_8X16_FONT);
    ips114_set_color(RGB565_GREEN, RGB565_BLACK);

    lastState = CHASSIS_MENU_HOME;
    chassisForceRedraw = 0u;
    chassisDirtyMask = 0u;
}

/* ---- 等待 RS-485 连接（WAIT_RS485）：上电未连 core1 且未进模式4 时的等待屏（仿 core1 renderWaitLink）----
 * 红字告警 + 提示；链路活或进模式4 后由 chassisMenuInputTick 状态机迁 HOME。静态屏，变化检测防闪烁。 */
void chassisRenderWaitRs485(void)
{
    uint8_t redrawStatic = (uint8_t) (chassisForceRedraw || lastState != CHASSIS_MENU_WAIT_RS485);
    uint8_t c1 = chassisLinkIsAlive();          /* core1 RS-485 链路活 */
    uint8_t c0 = chassisLinkGetCore0Alive();    /* core0 链路活(经 core1 转告)；RS-485 断则 0 */
    uint8_t c0Display = c0 ? 2u : (c1 ? 1u : 0u); /* 0=-- 1=WAIT 2=OK */

    if (redrawStatic)
    {
        drawTitleEx("  WAIT LINK  ", RGB565_BLACK, RGB565_RED);
        ips114_set_color(RGB565_GREEN, RGB565_BLACK);
        ips114_show_string(MENU_TEXT_X, ROW_Y(1u), "core1(485) :");
        ips114_show_string(MENU_TEXT_X, ROW_Y(3u), "core0(c1)  :");
        drawSectionDivider(104u, RGB565_RED);
        drawSectionDivider(119u, RGB565_RED);
    }

    /* 动态：两链路状态(绿=OK/红=WAIT，定宽覆盖) + 亮度。RS-485 断时 core0 未知显 "--"。 */
    if ((redrawStatic != 0u) || (lastWaitC1 != c1))
    {
        ips114_set_color(c1 ? RGB565_GREEN : RGB565_RED, RGB565_BLACK);
        ips114_show_string(COL_X(13u), ROW_Y(1u), c1 ? "OK  " : "WAIT");
        lastWaitC1 = c1;
    }
    if ((redrawStatic != 0u) || (lastWaitC0Display != c0Display))
    {
        ips114_set_color(c0 ? RGB565_GREEN : RGB565_RED, RGB565_BLACK);
        ips114_show_string(COL_X(13u), ROW_Y(3u), c0 ? "OK  " : (c1 ? "WAIT" : "--  "));
        lastWaitC0Display = c0Display;
    }
    ips114_set_color(RGB565_GREEN, RGB565_BLACK);
    drawBrightnessBar((uint8_t) chassisMenuWorkingParams.lightStripBrightness);
    if (redrawStatic != 0u)
    {
        ips114_show_string(MENU_TEXT_X, 121u, "WAIT: local LoRa fallback");
        drawFrameBorder(RGB565_YELLOW);
    }

    lastState = CHASSIS_MENU_WAIT_RS485;
    chassisForceRedraw = 0u;
}

void chassisRenderInitFaultSummary(uint8_t failedMask, uint8_t unverifiedMask, uint8_t secondsLeft)
{
    static const char *const names[2] = {"IMU", "CHASSIS ALG"};
    uint8_t row = 0u;
    uint8_t i;
    if (secondsLeft >= 3u)
    {
        chassisMenuClearScreen();
        drawTitleEx((failedMask != 0u) ? "HW INIT FAIL" : "HW INIT CHECK",
            RGB565_BLACK, (failedMask != 0u) ? RGB565_RED : RGB565_YELLOW);
        for (i = 0u; i < 2u; i++)
        {
            uint8_t bit = (uint8_t) (1u << i);
            if ((failedMask & bit) != 0u)
            {
                ips114_set_color(RGB565_RED, RGB565_BLACK);
                ips114_show_string(8u, (uint16_t) (34u + row * 16u), names[i]);
                ips114_show_string(128u, (uint16_t) (34u + row * 16u), "FAIL ");
                row++;
            }
        }
        for (i = 0u; i < 2u; i++)
        {
            uint8_t bit = (uint8_t) (1u << i);
            if (((unverifiedMask & bit) != 0u) && ((failedMask & bit) == 0u))
            {
                ips114_set_color(RGB565_YELLOW, RGB565_BLACK);
                ips114_show_string(8u, (uint16_t) (34u + row * 16u), names[i]);
                ips114_show_string(128u, (uint16_t) (34u + row * 16u), "CHECK");
                row++;
            }
        }
        drawFrameBorder((failedMask != 0u) ? RGB565_RED : RGB565_YELLOW);
    }
    ips114_set_color(RGB565_YELLOW, RGB565_BLACK);
    ips114_show_string(8u, 114u, "CONTINUE 0s");
    ips114_show_uint(80u, 114u, secondsLeft, 1u);
    chassisForceRedraw = 0u;
}

/* ---- 页列表（PAGE_LIST）---- */
void chassisRenderPageList(void)
{
    uint8_t i;
    uint8_t redrawStatic = (uint8_t) (lastState != CHASSIS_MENU_PAGE_LIST);
    uint8_t changed = (uint8_t) (redrawStatic
        || lastPageIdx != chassisPageIdx || lastScrollTop != chassisScrollTop);
    uint8_t selectionOnly = (uint8_t) ((!redrawStatic) &&
        (lastScrollTop == chassisScrollTop) && (lastPageIdx != chassisPageIdx));

    /* 无结构变化(displayDue 无变化)直接跳过，避免空刷滚动条/边框造成抖动 */
    if (!changed) return;

    listFillRightX = (chassisMenuPageCount > VISIBLE_ROWS) ? (uint16_t) (SCROLLBAR_X - 1u) : (uint16_t) (LCD_W - 2u);

    if (redrawStatic)
    {
        drawTitle("  SELECT PAGE  ");
    }

    for (i = 0u; i < VISIBLE_ROWS; i++)
    {
        uint8_t idx = (uint8_t) (chassisScrollTop + i);
        uint8_t row = (uint8_t) (i + 1u);
        if ((selectionOnly != 0u) && ((int8_t) idx != chassisPageIdx) &&
            ((int8_t) idx != lastPageIdx)) continue;
        if (idx >= chassisMenuPageCount)
        {
            clearListRow(row);
            continue;
        }
        if ((int8_t) idx == chassisPageIdx)
        {
            fillListRowBg(row, MENU_SEL_NAME_FG, MENU_SEL_BG); /* 选中整行青底 */
            ips114_show_string(MENU_MARK_X, ROW_Y(row), ">");
            ips114_show_string(MENU_ITEM_X, ROW_Y(row), chassisMenuPages[idx].name);
            ips114_set_color(RGB565_GREEN, RGB565_BLACK);
        }
        else
        {
            clearListRow(row); /* 普通行：黑底绿名（页列表无数值） */
            ips114_show_string(MENU_ITEM_X, ROW_Y(row), chassisMenuPages[idx].name);
        }
    }

    if (selectionOnly == 0u)
    {
        drawScrollbar(chassisMenuPageCount, chassisScrollTop);
        drawFrameBorder(RGB565_GREEN);
    }
    lastState = CHASSIS_MENU_PAGE_LIST;
    lastPageIdx = chassisPageIdx;
    lastScrollTop = chassisScrollTop;
    chassisForceRedraw = 0u;
}

/* 把某项的当前浮点值格式化显示，x 起、定宽覆盖。
 * 颜色由调用方(行样式 helper)预设；本函数只在当前前景/背景下清+画，不隐式假设颜色。 */
static void drawOptValue(const chassisMenuPageStruct* page, uint8_t i, uint16_t x, uint16_t y)
{
    float val = (page->opt[i] != 0) ? *page->opt[i] : 0.0f;
    menuFloatDisplayShow(x, y,
        (double) val,
        menuFloatDisplayDecimalsForValueAndStep((double) val, page->stepS[i]));
}

/* 三态行样式表：底色/名色/值色/行首标记。 */
static void optRowStyle(optRowStyleEnum style, uint16_t* bg, uint16_t* nameFg, uint16_t* valFg, const char** mark)
{
    switch (style)
    {
        case OPT_ROW_SELECTED:
            *bg = MENU_SEL_BG;  *nameFg = MENU_SEL_NAME_FG;  *valFg = MENU_SEL_VAL_FG;  *mark = ">"; break;
        case OPT_ROW_EDITING:
            *bg = MENU_EDIT_BG; *nameFg = MENU_EDIT_NAME_FG; *valFg = MENU_EDIT_VAL_FG; *mark = "*"; break;
        case OPT_ROW_NORMAL:
        default:
            *bg = RGB565_BLACK; *nameFg = MENU_NORM_NAME_FG; *valFg = MENU_NORM_VAL_FG; *mark = " "; break;
    }
}

/* 画整行选项（铺底色 + 标记 + 名 + 值，名/值不同前景色）。结构性重绘用。 */
static void drawOptionRow(uint8_t row, const chassisMenuPageStruct* page, uint8_t idx, optRowStyleEnum style)
{
    uint16_t y = ROW_Y(row);
    uint16_t bg;
    uint16_t nameFg;
    uint16_t valFg;
    const char* mark;
    optRowStyle(style, &bg, &nameFg, &valFg, &mark);

    /* 整行铺底色（只写内框）+ 标记 + 名(名色) */
    ips114_set_color(nameFg, bg);
    fillSolidRect(1u, y, listFillRightX, FONT_H, bg);
    fillBottomGutter(row, bg);
    ips114_show_string(MENU_MARK_X, y, mark);
    ips114_show_string(MENU_ITEM_X, y, page->optName[idx]);

    /* 值(值色，与名不同) */
    ips114_set_color(valFg, bg);
    drawOptValue(page, idx, MENU_VAL_X, y);

    ips114_set_color(RGB565_GREEN, RGB565_BLACK); /* 复原默认 */
}

/* EDIT 态值变局部刷新：仅重绘当前选中项数值(黄底红字)，不动整行/名/边框/滚动条 → 消整页清屏闪烁。 */
static void drawEditValueOnly(const chassisMenuPageStruct* page, uint8_t idx, uint8_t row)
{
    ips114_set_color(MENU_EDIT_VAL_FG, MENU_EDIT_BG);
    drawOptValue(page, idx, MENU_VAL_X, ROW_Y(row));
    ips114_set_color(RGB565_GREEN, RGB565_BLACK);
}

/* ---- 选项列表（OPTION_LIST）/ 编辑（EDIT，editing=1 编辑选中项）---- */
void chassisRenderOptionList(uint8_t editing)
{
    const chassisMenuPageStruct* page;
    uint8_t i;
    uint8_t enteringList;
    uint8_t editTransition;
    uint8_t structural;
    uint8_t selectionOnly;

    if (chassisPageIdx < 0 || (uint8_t) chassisPageIdx >= chassisMenuPageCount) return;
    page = &chassisMenuPages[chassisPageIdx];
    if ((editing == 0u) &&
        ((uint8_t) chassisPageIdx == chassisParamSlotsPageIndex))
    {
        char line[32];
        core2ParamGlobalUiSnapshot globalUi;
        uint8_t slotUiState;
        uint8_t fullRedraw;
        core2RuntimeGetParamGlobalUi(&globalUi);
        slotUiState = globalUi.slotUiState;
        if (chassisParamSlotInspectPending != 0u ||
            globalUi.action != PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY ||
            globalUi.slot != (uint8_t) chassisParamSlotSelection)
            slotUiState = PARAM_SYNC_SLOT_UI_CHECKING;
        listFillRightX = (uint16_t) (LCD_W - 2u);
        fullRedraw = (uint8_t) (paramSlotsSurfaceValid == 0u);
        if (fullRedraw != 0u)
        {
            drawTitle("PARAM SLOTS");
            for (i = 1u; i < 8u; i++) clearListRow(i);
            ips114_set_color(RGB565_GREEN, RGB565_BLACK);
            ips114_show_string(8u, ROW_Y(5u), "K2/K3 SLOT");
            ips114_show_string(8u, ROW_Y(6u), "K1L SAVE K4 LOAD");
            ips114_show_string(8u, ROW_Y(7u), "K5 BACK");
            drawFrameBorder(RGB565_GREEN);
            paramSlotsSurfaceValid = 1u;
        }
        if (fullRedraw != 0u || paramSlotsLastSelection !=
            (uint8_t) chassisParamSlotSelection)
        {
            fillListRowBg(1u, MENU_SEL_NAME_FG, MENU_SEL_BG);
            (void) snprintf(line, sizeof(line), "> SELECT        SLOT %u",
                (unsigned) ((uint8_t) chassisParamSlotSelection));
            ips114_show_string(MENU_MARK_X, ROW_Y(1u), line);
            paramSlotsLastSelection = (uint8_t) chassisParamSlotSelection;
        }
        if (fullRedraw != 0u || paramSlotsLastUi.slotUiState != slotUiState)
        {
            static const char *const slotText[] = {
                "UNKNOWN", "CHECKING", "FULL", "EMPTY", "PARTIAL",
                "INVALID", "UNAVAILABLE"};
            uint8_t state = slotUiState;
            if (state > PARAM_SYNC_SLOT_UI_UNAVAILABLE)
                state = PARAM_SYNC_SLOT_UI_UNKNOWN;
            clearListRow(2u);
            (void) snprintf(line, sizeof(line), "SLOT: %s", slotText[state]);
            ips114_set_color((state == PARAM_SYNC_SLOT_UI_FULL) ? RGB565_GREEN :
                ((state == PARAM_SYNC_SLOT_UI_EMPTY) ? RGB565_CYAN : RGB565_YELLOW),
                RGB565_BLACK);
            ips114_show_string(24u, ROW_Y(2u), line);
        }
        globalUi.slotUiState = slotUiState;
        if (globalUi.state == CORE2_PARAM_GLOBAL_QUEUED)
            (void) snprintf(line, sizeof(line), "TASK: QUEUED");
        else if (globalUi.state == CORE2_PARAM_GLOBAL_PROGRESS)
            (void) snprintf(line, sizeof(line), "RUN: C%u PH%u",
                (unsigned) globalUi.target, (unsigned) globalUi.phase);
        else if (globalUi.state == CORE2_PARAM_GLOBAL_SUCCESS)
            (void) snprintf(line, sizeof(line), "TASK: SUCCESS");
        else if (globalUi.state == CORE2_PARAM_GLOBAL_FAILED)
            (void) snprintf(line, sizeof(line), "FAIL: C%u E%u",
                (unsigned) globalUi.target, (unsigned) globalUi.error);
        else
            (void) snprintf(line, sizeof(line), "TASK: READY");
        if (fullRedraw != 0u || memcmp(&paramSlotsLastUi, &globalUi,
                sizeof(globalUi)) != 0)
        {
            clearListRow(3u);
            ips114_set_color(globalUi.state == CORE2_PARAM_GLOBAL_SUCCESS ? RGB565_GREEN :
                (globalUi.state == CORE2_PARAM_GLOBAL_FAILED ? RGB565_RED : RGB565_CYAN),
                RGB565_BLACK);
            ips114_show_string(24u, ROW_Y(3u), line);
        }
        paramSlotsLastUi = globalUi;
        lastState = CHASSIS_MENU_OPTION_LIST;
        lastOptIdx = chassisOptIdx;
        lastScrollTop = chassisScrollTop;
        chassisForceRedraw = 0u;
        return;
    }

    /* 结构变化判定(不依赖 forceRedraw)：从别态进入 / 进出编辑 / 换选中项 / 滚动 → 整页重绘。
     * 编辑态值变(同态同项同滚动)不算结构变化 → 走值局部刷新(drawEditValueOnly)，
     * 消除原 `|| editing` 每帧清整页 7 行造成的闪烁(forceRedraw 仅 gate 是否被调，不再决定整页重绘)。 */
    enteringList = (uint8_t) (lastState == CHASSIS_MENU_HOME
        || lastState == CHASSIS_MENU_PAGE_LIST
        || lastState == (chassisMenuStateEnum) 0xFF);
    editTransition = (uint8_t) ((lastState == CHASSIS_MENU_EDIT) != (editing != 0u));
    structural = (uint8_t) (enteringList || editTransition
        || lastOptIdx != chassisOptIdx || lastScrollTop != chassisScrollTop);
    selectionOnly = (uint8_t) ((!enteringList) && (!editTransition) &&
        (lastScrollTop == chassisScrollTop) && (lastOptIdx != chassisOptIdx));

    if (structural)
    {
        listFillRightX = (page->optionCount > VISIBLE_ROWS) ? (uint16_t) (SCROLLBAR_X - 1u) : (uint16_t) (LCD_W - 2u);
        if (enteringList)
        {
            drawTitle(page->name);
        }
        for (i = 0u; i < VISIBLE_ROWS; i++)
        {
            uint8_t idx = (uint8_t) (chassisScrollTop + i);
            uint8_t row = (uint8_t) (i + 1u);
            if ((selectionOnly != 0u) && ((int8_t) idx != chassisOptIdx) &&
                ((int8_t) idx != lastOptIdx)) continue;
            if (idx >= page->optionCount)
            {
                clearListRow(row);
                continue;
            }
            {
                uint8_t selected = (uint8_t) ((int8_t) idx == chassisOptIdx);
                optRowStyleEnum style = (!selected) ? OPT_ROW_NORMAL
                    : (editing ? OPT_ROW_EDITING : OPT_ROW_SELECTED);
                drawOptionRow(row, page, idx, style);
            }
        }
        if (selectionOnly == 0u)
        {
            drawScrollbar(page->optionCount, chassisScrollTop);
            drawFrameBorder(RGB565_GREEN);
        }
    }
    else if (editing)
    {
        /* 值局部刷新：仅当前选中项数值（选中项在屏行 = optIdx - scrollTop + 1） */
        uint8_t selRow = (uint8_t) ((uint8_t) chassisOptIdx - chassisScrollTop + 1u);
        drawEditValueOnly(page, (uint8_t) chassisOptIdx, selRow);
    }
    /* else：OPTION_LIST 非结构变化(displayDue 无变化) → 跳过 */

    lastState = editing ? CHASSIS_MENU_EDIT : CHASSIS_MENU_OPTION_LIST;
    lastOptIdx = chassisOptIdx;
    lastScrollTop = chassisScrollTop;
    chassisForceRedraw = 0u;
}
