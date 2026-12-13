#ifndef CORE4_MENU_H
#define CORE4_MENU_H

#include <stdint.h>

#define CORE4_MENU_VISIBLE_ROWS (7u)
#define CORE4_MENU_VALUE_CHARS  (15u)

typedef enum
{
    CORE4_MENU_HOME = 0,
    CORE4_MENU_PAGE_LIST,
    CORE4_MENU_OPTION_LIST,
    CORE4_MENU_EDIT,
    CORE4_MENU_THRESHOLD_EDIT,
    CORE4_MENU_WAIT_LINK
} core4MenuState;

typedef enum
{
    CORE4_MENU_THRESHOLD_LOW = 0,
    CORE4_MENU_THRESHOLD_HIGH,
    CORE4_MENU_THRESHOLD_EXPOSURE,
    CORE4_MENU_THRESHOLD_COUNT
} core4MenuThresholdItem;

typedef enum
{
    CORE4_MENU_KEY_1 = 0,
    CORE4_MENU_KEY_2,
    CORE4_MENU_KEY_3,
    CORE4_MENU_KEY_4,
    CORE4_MENU_KEY_5
} core4MenuKey;

typedef enum
{
    CORE4_MENU_PRESS_SHORT = 0,
    CORE4_MENU_PRESS_LONG
} core4MenuPress;

typedef enum
{
    CORE4_MENU_ACTION_NONE = 0,
    CORE4_MENU_ACTION_SAVE,
    CORE4_MENU_ACTION_RESTORE,
    CORE4_MENU_ACTION_LOAD,
    CORE4_MENU_ACTION_LIBRARY_SAVE,
    CORE4_MENU_ACTION_RUNTIME_LOAD
} core4MenuAction;

typedef enum
{
    CORE4_MENU_PARAM_GLOBAL_IDLE = 0,
    CORE4_MENU_PARAM_GLOBAL_QUEUED,
    CORE4_MENU_PARAM_GLOBAL_PROGRESS,
    CORE4_MENU_PARAM_GLOBAL_SUCCESS,
    CORE4_MENU_PARAM_GLOBAL_FAILED
} core4MenuParamGlobalUiState;

typedef struct
{
    core4MenuState state;
    int8_t pageIndex;
    int8_t optionIndex;
    uint8_t pageScrollTop;
    uint8_t optionScrollTop;
    uint8_t detectMode;
    core4MenuThresholdItem thresholdItem;
    uint32_t screenRevision;
    core4MenuAction lastAction;
    uint8_t lastActionOk;
    uint8_t lastActionSlot;
    uint8_t linkReady;
    uint8_t controlOwned;
    uint8_t lastCameraControlState;
    uint8_t kvmDesiredTarget;
    uint8_t kvmInputOwner;
    uint8_t selectedParamSlot;
    core4MenuParamGlobalUiState paramGlobalUiState;
    uint8_t paramGlobalPhase;
    uint8_t paramGlobalTarget;
    uint8_t paramGlobalError;
    uint8_t paramGlobalAction;
    uint8_t paramGlobalSlot;
    uint8_t paramSlotUiState;
    uint8_t paramGlobalExternal;
} core4MenuView;

void core4MenuInit(void);
void core4MenuTick(uint32_t tickMs);
void core4MenuSetDetectMode(uint8_t detectMode);
void core4MenuSetLinkState(uint8_t linkReady, uint8_t lastCameraControlState);
void core4MenuSetControlOwned(uint8_t controlOwned);
void core4MenuSetKvmRoute(uint8_t desiredTarget, uint8_t inputOwner);
uint8_t core4MenuSubmitKey(core4MenuKey key, core4MenuPress press);
void core4MenuGetView(core4MenuView *view);

uint8_t core4MenuGetPageCount(void);
const char *core4MenuGetPageName(uint8_t pageIndex);
uint8_t core4MenuGetOptionCount(uint8_t pageIndex);
const char *core4MenuGetOptionName(uint8_t pageIndex, uint8_t optionIndex);
double core4MenuGetOptionValue(uint8_t pageIndex, uint8_t optionIndex);

void core4MenuFormatValue(double value,
    char output[CORE4_MENU_VALUE_CHARS + 1u]);

#endif /* CORE4_MENU_H */
