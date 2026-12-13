#include "core1Loop.h"
#include <string.h>
#include <math.h>

#include "zf_driver_pit.h"

#include "zf_device_mt9v03x.h"
#include "commonDef.h"
#include "coreDataTransfer.h"
#include "image.h"
#include "menu.h"
#include "paramSyncOwnerService.h"
#include "schmitt.h"

/* ============================================================
 * core0 cm_7_1 视觉核（调度层，UI/菜单在 menu 模块：menu/menuModel/menuPersistence/menuRender/menuInput）
 *   - 运行 ^ 灯板视觉管线（image.c）
 *   - 每帧计算图像误差写共享内存供 cm_7_0 飞控
 *   - 菜单 + IPS114 显示 + 按键 + flash 由 menu 模块封装
 *
 *   本文件只做：外设/视觉/菜单 init、PIT 节拍、whileProcess 调度。
 * ============================================================ */

volatile uint8_t initReadyFlag = 0u;
static uint8_t cameraReady = 0u;

#define MENU_PIT_TICK_MS           (10u)              /* PIT_CH2 菜单节拍周期 ms：pit_ms_init 与目标丢失冻结计时单一真相源 */
#define VISION_LOST_FREEZE_TICK_MS (MENU_PIT_TICK_MS) /* 目标丢失冻结每拍累加，恒等于 PIT_CH2 周期 */

/* 共享内存发送缓存（主循环使用，非 ISR） */
static visionToFlightStruct visionTx;

/* 外环误差施密特(滞回)死区：复用通用 schmitt 库（util/schmitt）。
 * 判据=质心到目标中点合成半径平方 r²；upper=大圆半径²(进入,转高)、lower=小圆半径²(退出,归零)。
 * outputState：0=低(已到位,误差归零)、1=高(跟踪中,正常输出)。BSS 初值 0=初始低状态
 * (刚锁定要求先越过大圆才驱动)；阈值随菜单 deadzone% 每帧刷新。 */
static SchmittTrigger visionDeadzone;

/* 目标丢失外推：持续维护最后一次有效目标质心与最后一次已发布 X/Y 误差（无论施密特高/低状态都记录）。
 * 丢失后先冻结输出一段可调时间，再按最后质心相对 exitR 分类为归零或沿最后视向外推。 */
static float lastValidCx = 0.0f;
static float lastValidCy = 0.0f;
static float lastOutputErrX = 0.0f;
static float lastOutputErrY = 0.0f;
static uint8_t lastValidHas = 0u; /* 是否已有有效质心历史（无则丢失时不外推） */
static volatile uint8_t visionLostActive = 0u;
static volatile uint16_t visionLostElapsedMs = 0u;

/* 计算图像误差并写共享内存（每帧调用，与显示解耦）。
 * 目标中点/极性取自菜单可调镜像 menuVisionTuning（运行时可改 + flash 持久化）。 */
static void publishVisionError(const imageObservationSnapshotStruct* observation)
{
    visionTuningStruct tuning;
    menuGetVisionTuning(&tuning);
    if (observation->valid)
    {
        /* 位置发布当前质心(OM_POSITION_ALPHA=1.0 默认不过滤)；速度发布“原始质心差分→低通”的结果。 */
        float cx = observation->filteredCenterX;
        float cy = observation->filteredCenterY;

        /* 持续维护最后有效质心（先于施密特门控，保证死区低状态也记录真实质心，供丢失外推用方向）。 */
        lastValidCx = cx;
        lastValidCy = cy;
        lastValidHas = 1u;
        visionLostActive = 0u;
        visionLostElapsedMs = 0u;

        /* 施密特死区：半径用原始像素偏差(与极性无关)；用 r² 比较省 sqrt。
         * 半径基准=图像高 H 的百分比直径(半径=0.5×pct/100×H)。阈值用半径²。 */
        float dx = cx - tuning.targetCenterX;
        float dy = cy - tuning.targetCenterY;
        float r2 = dx * dx + dy * dy;
        float enterR = 0.5f * (tuning.deadzoneEnterPct * 0.01f) * (float) MT9V03X_H;
        float exitR = 0.5f * (tuning.deadzoneExitPct * 0.01f) * (float) MT9V03X_H;
        /* 依赖 menuModel 钳位保证 enter≥exit(故 enterR²≥exitR²)：upper≥lower 时库不交换阈值，
         * 施密特进入/退出语义正确；若该钳位被破坏致 upper<lower，库会交换→死区逻辑反转。 */
        schmittSetThresholds(&visionDeadzone, enterR * enterR, exitR * exitR);
        schmittUpdate(&visionDeadzone, r2);

        if (visionDeadzone.outputState)
        {
            visionTx.visionErrX = tuning.errXSign * dx;
            visionTx.visionErrY = tuning.errYSign * dy;
        }
        else
        {
            /* 死区内：位置误差归零(已到位)，valid 仍 1 → 位置外环速度目标归零、
             * 速度内环常驻把速度收向 0(悬停抗漂)，不触发失效降级。 */
            visionTx.visionErrX = 0.0f;
            visionTx.visionErrY = 0.0f;
        }
        lastOutputErrX = visionTx.visionErrX;
        lastOutputErrY = visionTx.visionErrY;
        visionTx.visionVelX = tuning.errXSign * observation->velocityX;
        visionTx.visionVelY = tuning.errYSign * observation->velocityY;
        /* yaw 朝向误差不受位置死区影响；朝向基线未确认时不做偏航修正。 */
        visionTx.visionYawErr = observation->orientBaselineValid
                                    ? (tuning.yawErrSign * wrapToPi(observation->orientation - tuning.targetAngleRad))
                                    : 0.0f;
        visionTx.visionTargetValid = 1u;
    }
    else
    {
        /* 目标丢失两阶段：
         *   1) 丢失后 lostFreezeMs 内冻结最后一次已发布 X/Y 误差，避免从真实误差阶跃到外推圆误差；
         *   2) 超时后，若最后质心在 exitR 内则归零；否则沿"目标中点 C → 最后有效质心 P"
         *      射线投影到外推圆周作虚拟靶点，驱动飞机朝最后视向找回。
         * 契约：丢失期 visionTargetValid=0，但 visionErrX/Y 可非零；偏航/速度丢失期归零。
         * 目标丢失安全上限仍由 cm_7_0 TARGET_LOST_HOLD_MS(3s) 兜底。 */
        float extrapErrX = 0.0f;
        float extrapErrY = 0.0f;

        visionDeadzone.outputState = 0u; /* 重捕从低状态开始(保留) */

        if (!visionLostActive)
        {
            visionLostActive = 1u;
            visionLostElapsedMs = 0u;
        }

        if (lastValidHas)
        {
            uint16_t lostElapsedMs = visionLostElapsedMs;
            if ((float) lostElapsedMs < tuning.lostFreezeMs)
            {
                extrapErrX = lastOutputErrX;
                extrapErrY = lastOutputErrY;
            }
            else
            {
                float dx = lastValidCx - tuning.targetCenterX;
                float dy = lastValidCy - tuning.targetCenterY;
                float dist = sqrtf(dx * dx + dy * dy);
                float exitR = 0.5f * (tuning.deadzoneExitPct * 0.01f) * (float) MT9V03X_H;
                if (dist >= exitR && dist > 1e-3f)
                {
                    float R = 0.5f * tuning.lostExtrapDiameterPx; /* 外推圆半径 */
                    extrapErrX = tuning.errXSign * R * dx / dist; /* 虚拟靶点沿最后视向，距中点 R */
                    extrapErrY = tuning.errYSign * R * dy / dist;
                }
            }
        }

        visionTx.visionErrX = extrapErrX;
        visionTx.visionErrY = extrapErrY;
        visionTx.visionVelX = 0.0f;
        visionTx.visionVelY = 0.0f;
        visionTx.visionYawErr = 0.0f; /* 丢失期偏航不修正 */
        visionTx.visionTargetValid = 0u;
    }
    visionTx.cm71Ready = CORE_DATA_READY_MAGIC;
    visionTx.visionSeq++; /* 每发布一帧自增，供 cm_7_0 判新鲜度 */
    coreDataWriteVisionToFlight(&visionTx);
}

/* 每帧把 ^ 灯板业务事实写入保留ABI名称的visionDebugRegion，供 cm_7_0 生成Policy事实
 * 与Core0 Pose。该共享区不再连接任何串口调试输出。与publishVisionError同源
 * (chevronDetector)、同拍(仅新帧调)，cm_7_0只接受一致快照。 */
static void publishVisionDebug(const imageObservationSnapshotStruct* observation)
{
    static uint32_t visionDebugSeq = 0u;
    visionDebugToFlightStruct dbg;

    dbg.magic = CORE_DATA_READY_MAGIC;
    visionDebugSeq++;
    if (visionDebugSeq == 0u) visionDebugSeq = 1u;
    dbg.seq = visionDebugSeq;
    dbg.trackingState = observation->trackingState;
    dbg.contourCount = observation->contourCount;
    dbg.selectedIndex = observation->selectedIndex;
    dbg.targetLost = observation->targetLost;
    /* 无候选(contourCount==0)时 contourData[si] 的 center/size/Hu 是上帧残留(om_contour 每帧只清 contourSize，
     * 不清 center/Hu)，整组置 0 避免调试通道显示陈旧值，与 CH11=0/CH13=1 自洽。
     * contourCount>0(含 targetLost 但有真实轮廓)则照常显示选中轮廓观测量，保留诊断价值。 */
    if (observation->contourCount > 0u)
    {
        dbg.selectedCenterX = observation->selectedCenterX;
        dbg.selectedCenterY = observation->selectedCenterY;
        dbg.selectedSize = observation->selectedSize;
        dbg.selectedHuDistance = observation->selectedHuDistance;
    }
    else
    {
        dbg.selectedCenterX = 0u;
        dbg.selectedCenterY = 0u;
        dbg.selectedSize = 0u;
        dbg.selectedHuDistance = 0.0f;
    }
    dbg.filteredCenterX = observation->filteredCenterX;
    dbg.filteredCenterY = observation->filteredCenterY;
    dbg.orientationFresh = observation->orientationFresh;
    dbg.padding0 = 0u;
    dbg.orientation = observation->orientation;
    dbg.orientationConfidence = observation->orientationConfidence;
    dbg.orientProtectState = observation->orientProtectState;
    dbg.orientSpikeFrameCount = observation->orientSpikeFrameCount;
    dbg.lostFrameCount = observation->lostFrameCount;
    dbg.lockFrameCount = observation->lockFrameCount;
    coreDataWriteVisionDebugToFlight(&dbg);
}

/* ============================================================
 * processInit
 * ============================================================ */
void processInit(void)
{
    paramSyncOwnerServiceInit();
    cameraReady = imageInit();

    /* 菜单接管 IPS114 + 按键 + flash + 参数下发 + 握手 */
    menuInit();
    menuSetInitHealth(cameraReady ? 0u : CORE0_INIT_FAIL_CAMERA, 0u);

    /* 初始化共享内存发送区并标记 cm_7_1 就绪 */
    memset(&visionTx, 0, sizeof(visionTx));
    visionTx.cm71Ready = CORE_DATA_READY_MAGIC;
    coreDataWriteVisionToFlight(&visionTx);

    /* 菜单节拍用 PIT_CH2：PIT_CH0/CH1 已被 cm_7_0 飞控占用（同一片 TCPWM0 硬件定时器
     * 跨双核共享），cm_7_1 若复用 PIT_CH1 会与 cm_7_0 的 1ms 控制环争用同一计数器，
     * 把按键扫描节拍拉快 ~10 倍 → 短按难触发且被误判长按。改用空闲的 PIT_CH2。 */
    pit_ms_init(PIT_CH2, MENU_PIT_TICK_MS);

    initReadyFlag = 1u;
}

/* ============================================================
 * pitProcess0 — 10ms (PIT_CH2)：菜单按键扫描 + 节拍（轻量）
 * ============================================================ */
void pitProcess0(void)
{
    if (!initReadyFlag) return;
    menuPitTick();
    if (visionLostActive)
    {
        if (visionLostElapsedMs <= (uint16_t) (0xFFFFu - VISION_LOST_FREEZE_TICK_MS))
        {
            visionLostElapsedMs = (uint16_t) (visionLostElapsedMs + VISION_LOST_FREEZE_TICK_MS);
        }
        else
        {
            visionLostElapsedMs = 0xFFFFu;
        }
    }
}

/* ============================================================
 * whileProcess — 视觉处理 + 误差发布 + 菜单调度
 * ============================================================ */
void whileProcess(void)
{
    if (!initReadyFlag) return;

    paramSyncOwnerServicePoll();

    /* 先消费按键并热应用参数；IPS114、反馈与Flash仍统一留在循环尾。 */
    menuServiceInput();

    /* 视觉处理（无新帧直接进菜单调度，保证 UI 仍响应） */
    if ((cameraReady != 0u) && imageProcess())
    {
        imageObservationSnapshotStruct observation;
        imageGetObservationSnapshot(&observation);
        publishVisionError(&observation);
        publishVisionDebug(&observation); /* 保留ABI名称：同拍发布Policy灯板事实与Core0 Pose业务快照 */
    }

    /* 菜单尾服务（Flash/反馈/渲染），自身按刷新节拍限流。 */
    menuTick();
}
