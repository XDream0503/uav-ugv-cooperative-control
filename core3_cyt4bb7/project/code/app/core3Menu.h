#ifndef CORE3_MENU_H
#define CORE3_MENU_H

#include <stdint.h>

#define CORE3_MENU_VISIBLE_ROWS (7u)
#define CORE3_MENU_VALUE_CHARS  (15u)

typedef enum
{
    CORE3_MENU_HOME = 0,
    CORE3_MENU_PAGE_LIST,
    CORE3_MENU_OPTION_LIST,
    CORE3_MENU_EDIT,
    CORE3_MENU_THRESHOLD_EDIT,
    CORE3_MENU_WAIT_LINK
} core3MenuState;

typedef enum
{
    CORE3_MENU_THRESHOLD_LOW = 0,
    CORE3_MENU_THRESHOLD_HIGH,
    CORE3_MENU_THRESHOLD_EXPOSURE,
    CORE3_MENU_THRESHOLD_COUNT
} core3MenuThresholdItem;

typedef enum
{
    CORE3_MENU_KEY_1 = 0,
    CORE3_MENU_KEY_2,
    CORE3_MENU_KEY_3,
    CORE3_MENU_KEY_4,
    CORE3_MENU_KEY_5
} core3MenuKey;

typedef enum
{
    CORE3_MENU_PRESS_SHORT = 0,
    CORE3_MENU_PRESS_LONG
} core3MenuPress;

typedef enum
{
    CORE3_MENU_ACTION_NONE = 0,
    CORE3_MENU_ACTION_SAVE,
    CORE3_MENU_ACTION_RESTORE,
    CORE3_MENU_ACTION_LOAD,
    CORE3_MENU_ACTION_LIBRARY_SAVE,
    CORE3_MENU_ACTION_RUNTIME_LOAD
} core3MenuAction;

typedef enum
{
    CORE3_MENU_PARAM_GLOBAL_IDLE = 0,
    CORE3_MENU_PARAM_GLOBAL_QUEUED,
    CORE3_MENU_PARAM_GLOBAL_PROGRESS,
    CORE3_MENU_PARAM_GLOBAL_SUCCESS,
    CORE3_MENU_PARAM_GLOBAL_FAILED
} core3MenuParamGlobalUiState;

typedef struct
{
    core3MenuState state;
    int8_t pageIndex;
    int8_t optionIndex;
    uint8_t pageScrollTop;
    uint8_t optionScrollTop;
    uint8_t detectMode;
    core3MenuThresholdItem thresholdItem;
    uint32_t screenRevision;
    core3MenuAction lastAction;
    uint8_t lastActionOk;
    uint8_t lastActionSlot;
    uint8_t linkReady;
    uint8_t controlOwned;
    uint8_t lastCameraControlState;
    uint8_t kvmDesiredTarget;
    uint8_t kvmInputOwner;
    uint8_t selectedParamSlot;
    core3MenuParamGlobalUiState paramGlobalUiState;
    uint8_t paramGlobalPhase;
    uint8_t paramGlobalTarget;
    uint8_t paramGlobalError;
    uint8_t paramGlobalAction;
    uint8_t paramGlobalSlot;
    uint8_t paramSlotUiState;
    uint8_t paramGlobalExternal;
} core3MenuView;

void core3MenuInit(void);
void core3MenuTick(uint32_t tickMs);
void core3MenuSetDetectMode(uint8_t detectMode);
void core3MenuSetLinkState(uint8_t linkReady, uint8_t lastCameraControlState);
void core3MenuSetControlOwned(uint8_t controlOwned);
void core3MenuSetKvmRoute(uint8_t desiredTarget, uint8_t inputOwner);
uint8_t core3MenuSubmitKey(core3MenuKey key, core3MenuPress press);
void core3MenuGetView(core3MenuView *view);

uint8_t core3MenuGetPageCount(void);
const char *core3MenuGetPageName(uint8_t pageIndex);
uint8_t core3MenuGetOptionCount(uint8_t pageIndex);
const char *core3MenuGetOptionName(uint8_t pageIndex, uint8_t optionIndex);
double core3MenuGetOptionValue(uint8_t pageIndex, uint8_t optionIndex);

void core3MenuFormatValue(double value,
    char output[CORE3_MENU_VALUE_CHARS + 1u]);

#endif /* CORE3_MENU_H */
