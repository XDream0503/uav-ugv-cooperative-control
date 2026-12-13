#ifndef TEST_ZF_DRIVER_FLASH_H
#define TEST_ZF_DRIVER_FLASH_H

#include <stdint.h>

#define FLASH_PAGE_SIZE (2048u)
#define FLASH_PAGE_LENGTH (FLASH_PAGE_SIZE / 4u)
#define FLASH_PAGE_NUM (96u)

extern uint8_t paramRuntimeTestFlash[FLASH_PAGE_NUM * FLASH_PAGE_SIZE];
#define FLASH_BASE_ADDR ((uintptr_t) paramRuntimeTestFlash)
#define PARAM_RUNTIME_FLASH_ADDRESS_TYPE uintptr_t
#define PARAM_SLOT_FLASH_ADDRESS_TYPE uintptr_t
#define PARAM_COORD_FLASH_ADDRESS_TYPE uintptr_t

#ifndef CY_FLASH_DRIVER_BLOCKING
#define CY_FLASH_DRIVER_BLOCKING (0u)
typedef uint32_t cy_en_flashdrv_status_t;
#define CY_FLASH_DRV_SUCCESS (0u)
#define CY_FLASH_DRV_FLASH_NOT_ERASED (1u)
typedef struct
{
    const uint32_t *addrToBeChecked;
    uint32_t numOfWordsToBeChecked;
} cy_stc_flash_blankcheck_config_t;
typedef struct
{
    uint32_t blocking;
    uint32_t intrMask;
    const uint32_t *Addr;
} cy_stc_flash_erasesector_config_t;
typedef struct
{
    uint32_t blocking;
    uint32_t skipBC;
    uint32_t dataSize;
    uint32_t dataLoc;
    uint32_t intrMask;
    const uint32_t *destAddr;
    const uint32_t *dataAddr;
} cy_stc_flash_programrow_config_t;
#define CY_FLASH_ERASESECTOR_BLOCKING (0u)
#define CY_FLASH_ERASESECTOR_NOT_SET_INTR_MASK (0u)
#define CY_FLASH_PROGRAMROW_BLOCKING (0u)
#define CY_FLASH_PROGRAMROW_BLANK_CHECK (0u)
#define CY_FLASH_PROGRAMROW_DATA_SIZE_32BIT (0u)
#define CY_FLASH_PROGRAMROW_DATA_LOCATION_SRAM (0u)
#define CY_FLASH_PROGRAMROW_NOT_SET_INTR_MASK (0u)
cy_en_flashdrv_status_t Cy_FlashWriteWork(uintptr_t address,
    const uint32_t *data,
    uint32_t blocking);
cy_en_flashdrv_status_t Cy_Flash_BlankCheck(void *base,
    const cy_stc_flash_blankcheck_config_t *config,
    uint32_t blocking);
cy_en_flashdrv_status_t Cy_Flash_EraseSector(void *base,
    const cy_stc_flash_erasesector_config_t *config,
    uint32_t blocking);
cy_en_flashdrv_status_t Cy_Flash_ProgramRow(void *base,
    const cy_stc_flash_programrow_config_t *config,
    uint32_t blocking);
#endif

typedef union
{
    float float_type;
    uint32_t uint32_type;
    int32_t int32_type;
    uint16_t uint16_type;
    int16_t int16_type;
    uint8_t uint8_type;
    int8_t int8_type;
} flash_data_union;

extern flash_data_union flash_union_buffer[FLASH_PAGE_LENGTH];

void flash_init(void);
uint8_t flash_check(uint32_t sector_num, uint32_t page_num);
void flash_erase_page(uint32_t sector_num, uint32_t page_num);
void flash_read_page_to_buffer(uint32_t sector_num, uint32_t page_num, uint32_t len);
uint8_t flash_write_page_from_buffer(uint32_t sector_num, uint32_t page_num, uint32_t len);
void flash_buffer_clear(void);

#endif
