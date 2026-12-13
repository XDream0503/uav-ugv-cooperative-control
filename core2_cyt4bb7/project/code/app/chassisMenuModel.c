#include "chassisMenuInternal.h"

#include "chassisParams.h"
#include "core0Loop.h"
#include "lightStrip.h"

/* ---- 页表构建 helpers ---- */
static chassisMenuPageStruct* curPage = 0;

static void addPage(const char* name)
{
    if (chassisMenuPageCount >= CHASSIS_MENU_MAX_PAGES) { curPage = 0; return; }
    curPage = &chassisMenuPages[chassisMenuPageCount];
    chassisMenuPageCount++;
    curPage->name = name;
    curPage->optionCount = 0u;
}

/* 浮点项：working copy 值指针 + 小/大步长。重建分类由 runtime 对参数差异自行判定。 */
static void addFloat(const char* name, float* val, float stepS, float stepL)
{
    uint8_t i;
    if (curPage == 0) return;
    i = curPage->optionCount;
    if (i >= CHASSIS_MENU_MAX_OPTIONS) return;
    curPage->optName[i] = name;
    curPage->opt[i] = val;
    curPage->stepS[i] = stepS;
    curPage->stepL[i] = stepL;
    curPage->optionCount++;
}

static void addWheelPidPage(
    const char* name,
    chassisPidGainStruct* speedGain,
    chassisPidGainStruct* currentGain)
{
    addPage(name);
    addFloat("Spd Kp", &speedGain->kp, 0.5f, 5.0f);
    addFloat("Spd Ki", &speedGain->ki, 0.002f, 0.01f);
    addFloat("Spd Kd", &speedGain->kd, 0.05f, 0.5f);
    addFloat("Cur Kp", &currentGain->kp, 0.0001f, 0.001f);
    addFloat("Cur Ki", &currentGain->ki, 0.00005f, 0.0005f);
    addFloat("Cur Kd", &currentGain->kd, 0.0001f, 0.001f);
}

void chassisMenuBuildPages(void)
{
    chassisParamsGetActive(&chassisMenuWorkingParams);
    chassisMenuWorkingRevision = chassisParamsGetRevision();
    chassisMenuPageCount = 0u;
    curPage = 0;

    /* 按轮分页：每页一个轮的全部 PID（速度 kp/ki/kd + 电流 kp/ki/kd）。runtime 自动判定需安全重建。
     * 速度/电流环现均四轮独立（chassisParams 的 speedXx 与 currentXx 各四组）；四轮共享积分钳位归 Common 页。 */
    addWheelPidPage("FL Wheel", &chassisMenuWorkingParams.speedFl, &chassisMenuWorkingParams.currentFl);
    addWheelPidPage("FR Wheel", &chassisMenuWorkingParams.speedFr, &chassisMenuWorkingParams.currentFr);
    addWheelPidPage("BL Wheel", &chassisMenuWorkingParams.speedBl, &chassisMenuWorkingParams.currentBl);
    addWheelPidPage("BR Wheel", &chassisMenuWorkingParams.speedBr, &chassisMenuWorkingParams.currentBr);

    /* 公共页：四轮共享的积分钳位；runtime 自动在安全态重建 PID 应用新钳位。 */
    addPage("Common");
    addFloat("Spd Imax", &chassisMenuWorkingParams.speedIntegralMax, 10.0f, 100.0f);
    addFloat("Cur Imax", &chassisMenuWorkingParams.currentIntegralMax, 10.0f, 100.0f);

    /* 角速度环 PID */
    addPage("Yaw Rate");
    addFloat("Yaw Kp", &chassisMenuWorkingParams.yawRate.kp, 0.1f, 1.0f);
    addFloat("Yaw Ki", &chassisMenuWorkingParams.yawRate.ki, 0.01f, 0.1f);
    addFloat("Yaw Kd", &chassisMenuWorkingParams.yawRate.kd, 0.01f, 0.1f);
    addFloat("Yaw Imax", &chassisMenuWorkingParams.yawRateIntegralMax, 0.5f, 5.0f);
    addFloat("Yaw OutLim", &chassisMenuWorkingParams.yawRateOutputLimit, 1.0f, 5.0f);

    addPage("Heading");
    addFloat("Heading Kp", &chassisMenuWorkingParams.headingKp, 0.1f, 1.0f);
    addFloat("Heading Wlim", &chassisMenuWorkingParams.headingRateLimit, 0.1f, 0.5f);

    /* LoRa 映射（runtime 同次提交热生效；V Max 单位 m/s，同时是摇杆满量程和 LoRa 模式限速） */
    addPage("LoRa Map");
    addFloat("V Max", &chassisMenuWorkingParams.loraVMaxMps, 0.05f, 0.2f);
    addFloat("Wz Max", &chassisMenuWorkingParams.loraWzMaxRadps, 0.1f, 0.5f);
    addFloat("Deadzone", &chassisMenuWorkingParams.loraStickDeadzone, 5.0f, 20.0f);

    /* 导航 */
    addPage("Navigation");
    addFloat("NavCorrKp", &chassisMenuWorkingParams.navCorrectionKp, 0.01f, 0.1f);
    addFloat("NavCorrLim", &chassisMenuWorkingParams.navCorrectionLimit, 0.5f, 2.0f);
    addFloat("NavErrLim", &chassisMenuWorkingParams.navErrorLimitPulses, 50.0f, 200.0f);

    chassisParamSlotsPageIndex = chassisMenuPageCount;
    chassisParamSlotSelection = 1.0f;
    addPage("Param Slots");
    addFloat("Slot", &chassisParamSlotSelection, 1.0f, 1.0f);

}

uint8_t chassisMenuSyncWorkingCopy(void)
{
    uint32_t revision = chassisParamsGetRevision();
    if (revision == 0u || revision == chassisMenuWorkingRevision) return 0u;
    chassisParamsGetActive(&chassisMenuWorkingParams);
    chassisMenuWorkingRevision = revision;
    return 1u;
}

/* 编辑后只提交一次完整 working copy；runtime 自行判定动态热生效或安全态重建。 */
void chassisMenuApplyAfterEdit(void)
{
    chassisParamsSanitize(&chassisMenuWorkingParams);
    (void) core2RuntimeSubmitParams(&chassisMenuWorkingParams);
    chassisParamsGetActive(&chassisMenuWorkingParams);
    chassisMenuWorkingRevision = chassisParamsGetRevision();
}

uint8_t chassisMenuSaveSettings(void)
{
    chassisParamsGetActive(&chassisMenuWorkingParams);
    chassisMenuWorkingRevision = chassisParamsGetRevision();
    return core2RuntimeRequestSave();
}

/* runtime 写入源码默认值并热应用（HOME K1 长按）；库槽保持不变。 */
uint8_t chassisMenuClearFlash(void)
{
    uint8_t ok = core2RuntimeRequestFactoryReset();
    chassisParamsGetActive(&chassisMenuWorkingParams);
    chassisMenuWorkingRevision = chassisParamsGetRevision();
    return ok;
}
