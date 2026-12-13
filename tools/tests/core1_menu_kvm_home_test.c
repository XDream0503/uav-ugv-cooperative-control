#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "core1KvmRouter.h"
#include "menuInternal.h"
#include "menuKeyRemote.h"
#include "zf_device_ips114.h"

static uint8_t clearCount;
static uint8_t clearedKeys;
static uint8_t mutationLocked;
static uint8_t syncCount;
static uint8_t saveCount;
static uint8_t restoreCount;
static uint32_t paramsRevision;

void menuTick(void);
void menuRequestSaveSettings(void);
void menuRequestRestoreDefaults(void);

void core1KvmRouterGetSnapshot(core1KvmRouterSnapshot *out) { memset(out, 0, sizeof(*out)); }
void menuSyncFromParams(void) { syncCount++; }
void menuBuildPages(void) {}
void menuParamGlobalReset(void) {}
void menuParamGlobalPoll(void) {}
uint8_t paramSyncOwnerServiceMutationLocked(void) { return mutationLocked; }
uint32_t visionParamsGetRevision(void) { return paramsRevision; }
void menuSaveSettings(void) { saveCount++; }
void menuRestoreDefaults(void) { restoreCount++; }
void menuRenderResetListSnapshot(void) {}
void renderWaitLink(void) {}
void renderInitFaultSummary(uint8_t failed, uint8_t unverified, uint8_t seconds)
{
    (void) failed; (void) unverified; (void) seconds;
}
void renderHome(uint8_t visualDue) { (void) visualDue; }
void renderThreshEdit(uint8_t visualDue) { (void) visualDue; }
void renderPageList(void) {}
void renderOptionList(uint8_t editing) { (void) editing; }
void handleHomeKeys(void) {}
void handlePageListKeys(void) {}
void handleOptionListKeys(void) {}
void handleEditKeys(void) {}
void handleThreshEditKeys(void) {}
void menuKeyInit(uint32_t periodMs) { (void) periodMs; }
void menuKeyScan(void) {}
uint8_t menuKeyRemoteLinkUp(void) { return 1u; }
uint8_t menuKeyRemoteControlActive(void) { return 0u; }
void ips114_clear(void) {}
void ips114_full(const uint16 color) { (void) color; }
void ips114_set_dir(ips114_dir_enum dir) { (void) dir; }
void ips114_set_font(ips114_font_size_enum font) { (void) font; }
void ips114_set_color(const uint16 pen, const uint16 bgcolor)
{
    (void) pen; (void) bgcolor;
}
void ips114_init(void) {}
void ips114_show_string(uint16 x, uint16 y, const char dat[])
{
    (void) x; (void) y; (void) dat;
}

void menuKeyClear(menuKeyIndexEnum key)
{
    assert(key < MENU_KEY_COUNT);
    clearedKeys++;
}

void clearScreenForState(void)
{
    clearCount++;
    menuPendingScreenClear = 1u;
    forceRedraw = 1u;
}

static void setMenuState(menuStateEnum state)
{
    menuCurrentState = state;
    pageIdx = 4;
    optIdx = 3;
    scrollTop = 2u;
    threshSel = THRESH_SEL_EXPOSURE;
    feedbackHoldTicks = 7u;
    feedbackWasActive = 1u;
    menuPendingFeedback = 1u;
}

static void testCore1SwitchAwayReturnsHome(void)
{
    static const menuStateEnum states[] = {
        MENU_PAGE_LIST, MENU_OPTION_LIST, MENU_EDIT, MENU_THRESH_EDIT
    };
    uint8_t i;

    for (i = 0u; i < (uint8_t) (sizeof(states) / sizeof(states[0])); ++i)
    {
        memset(&menuContext, 0, sizeof(menuContext));
        clearCount = 0u;
        clearedKeys = 0u;
        menuObserveKvmDesiredTarget(1u, CORE1_KVM_TARGET_CORE1);
        setMenuState(states[i]);

        menuObserveKvmDesiredTarget(0u, CORE1_KVM_TARGET_CORE3);
        assert(menuCurrentState == states[i]);
        menuObserveKvmDesiredTarget(1u, CORE1_KVM_TARGET_NONE);
        assert(menuCurrentState == states[i]);

        menuObserveKvmDesiredTarget(1u, CORE1_KVM_TARGET_CORE3);
        assert(menuCurrentState == MENU_HOME);
        assert(pageIdx == 0 && optIdx == 0);
        assert(scrollTop == 0u);
        assert(threshSel == THRESH_SEL_CANNY_LOW);
        assert(feedbackHoldTicks == 0u);
        assert(feedbackWasActive == 0u);
        assert(menuPendingFeedback == 0u);
        assert(clearCount == 1u);
        assert(clearedKeys == MENU_KEY_COUNT);
    }
}

static void testNewTargetAndOwnerChangesDoNotReset(void)
{
    memset(&menuContext, 0, sizeof(menuContext));
    clearCount = 0u;
    clearedKeys = 0u;
    menuObserveKvmDesiredTarget(1u, CORE1_KVM_TARGET_CORE0);
    setMenuState(MENU_EDIT);
    menuObserveKvmDesiredTarget(1u, CORE1_KVM_TARGET_CORE3);
    assert(menuCurrentState == MENU_EDIT);
    assert(clearCount == 0u && clearedKeys == 0u);
}

static void testLockEdgeDropsKeysAndCancelsStorage(void)
{
    memset(&menuContext, 0, sizeof(menuContext));
    clearedKeys = 0u;
    mutationLocked = 0u;
    mutationLockLast = 0u;
    mutationLocked = 1u;
    menuRequestSaveSettings();
    menuRequestRestoreDefaults();
    assert(menuPendingStorageAction == 0u);

    mutationLocked = 0u;
    menuRequestSaveSettings();
    assert(menuPendingStorageAction == 1u);
    menuPendingFeedback = 1u;
    menuPendingFeedbackAction = 0u;
    menuInputServiced = 1u;

    mutationLocked = 1u;
    menuTick();
    assert(clearedKeys >= MENU_KEY_COUNT);
    assert(menuPendingStorageAction == 0u);
    assert(menuPendingFeedback == 0u);
    assert(saveCount == 0u && restoreCount == 0u);
}

static void testRevisionSyncWaitsForUnlock(void)
{
    memset(&menuContext, 0, sizeof(menuContext));
    syncCount = 0u;
    paramsRevision = 10u;
    menuContext.paramsRevision = 9u;
    mutationLocked = 1u;
    mutationLockLast = 1u;
    menuInputServiced = 1u;

    menuTick();
    assert(syncCount == 0u);
    mutationLocked = 0u;
    menuInputServiced = 1u;
    menuTick();
    assert(syncCount == 1u);
    assert(menuContext.paramsRevision == paramsRevision);
}

int main(void)
{
    testCore1SwitchAwayReturnsHome();
    testNewTargetAndOwnerChangesDoNotReset();
    testLockEdgeDropsKeysAndCancelsStorage();
    testRevisionSyncWaitsForUnlock();
    return 0;
}
