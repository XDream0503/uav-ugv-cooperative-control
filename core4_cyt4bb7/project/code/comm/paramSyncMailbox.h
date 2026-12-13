#ifndef PARAM_SYNC_MAILBOX_H
#define PARAM_SYNC_MAILBOX_H

#include <stdint.h>

#define PARAM_SYNC_MAILBOX_REGION_ADDR   (0x28001C00u)
#define PARAM_SYNC_MAILBOX_REQUEST_ADDR  (0x28001C00u)
#define PARAM_SYNC_MAILBOX_RESPONSE_ADDR (0x28001E00u)
#define PARAM_SYNC_MAILBOX_REGION_BYTES  (0x0400u)
#define PARAM_SYNC_MAILBOX_FRAME_BYTES   (0x0200u)
#define PARAM_SYNC_MAILBOX_DATA_MAX      (448u)

typedef enum
{
    PARAM_SYNC_OP_NONE = 0u,
    PARAM_SYNC_OP_QUERY = 1u,
    PARAM_SYNC_OP_READ_META = 2u,
    PARAM_SYNC_OP_READ_CHUNK = 3u,
    PARAM_SYNC_OP_PREPARE_BEGIN = 4u,
    PARAM_SYNC_OP_PREPARE_CHUNK = 5u,
    PARAM_SYNC_OP_PREPARE_VERIFY = 6u,
    PARAM_SYNC_OP_COMMIT = 7u,
    PARAM_SYNC_OP_ACTIVATE = 8u,
    PARAM_SYNC_OP_ABORT = 9u,
    PARAM_SYNC_OP_FINISH = 10u,
    PARAM_SYNC_OP_LOCK = 11u,
    PARAM_SYNC_OP_DECIDE = 12u,
    PARAM_SYNC_OP_RECOVERY = 13u,
    PARAM_SYNC_OP_READ_RUNTIME_META = 14u,
    PARAM_SYNC_OP_READ_RUNTIME_CHUNK = 15u,
    PARAM_SYNC_OP_PREPARE_LIBRARY_FROM_LIVE = 16u,
    PARAM_SYNC_OP_PREPARE_RUNTIME_FROM_SLOT = 17u,
    PARAM_SYNC_OP_RESERVED_18 = 18u,
    PARAM_SYNC_OP_COMMIT_RUNTIME = 19u,
    PARAM_SYNC_OP_APPLY_RUNTIME = 20u
} paramSyncMailboxOp;

typedef enum
{
    PARAM_SYNC_STATUS_OK = 0u,
    PARAM_SYNC_STATUS_PENDING = 1u,
    PARAM_SYNC_STATUS_REJECTED = 2u,
    PARAM_SYNC_STATUS_INVALID = 3u,
    PARAM_SYNC_STATUS_BUSY = 4u,
    PARAM_SYNC_STATUS_FAILED = 5u
} paramSyncMailboxStatus;

typedef struct
{
    uint32_t producerBootGeneration;
    uint32_t sequence;
    uint32_t transactionId;
    uint32_t offset;
    uint32_t payloadCrc32;
    uint16_t dataLength;
    uint8_t op;
    uint8_t slot;
    uint8_t target;
    uint8_t flags;
    uint8_t data[PARAM_SYNC_MAILBOX_DATA_MAX];
} paramSyncMailboxRequest;

typedef struct
{
    uint32_t producerBootGeneration;
    uint32_t sequence;
    uint32_t transactionId;
    uint32_t offset;
    uint32_t payloadCrc32;
    uint16_t dataLength;
    uint8_t op;
    uint8_t slot;
    uint8_t target;
    uint8_t status;
    uint8_t data[PARAM_SYNC_MAILBOX_DATA_MAX];
} paramSyncMailboxResponse;

uint8_t paramSyncMailboxPublishRequest(const paramSyncMailboxRequest *request);
uint8_t paramSyncMailboxTryReadRequest(paramSyncMailboxRequest *request);
uint8_t paramSyncMailboxPublishResponse(const paramSyncMailboxResponse *response);
uint8_t paramSyncMailboxTryReadResponse(paramSyncMailboxResponse *response);

typedef char paramSyncMailbox_request_align_assert[((PARAM_SYNC_MAILBOX_REQUEST_ADDR & 31u) == 0u) ? 1 : -1];
typedef char paramSyncMailbox_response_align_assert[((PARAM_SYNC_MAILBOX_RESPONSE_ADDR & 31u) == 0u) ? 1 : -1];
typedef char paramSyncMailbox_halves_contiguous_assert[((PARAM_SYNC_MAILBOX_REQUEST_ADDR + PARAM_SYNC_MAILBOX_FRAME_BYTES) ==
                                                           PARAM_SYNC_MAILBOX_RESPONSE_ADDR)
                                                           ? 1
                                                           : -1];
typedef char paramSyncMailbox_region_exact_assert[((PARAM_SYNC_MAILBOX_RESPONSE_ADDR + PARAM_SYNC_MAILBOX_FRAME_BYTES) ==
                                                      (PARAM_SYNC_MAILBOX_REGION_ADDR + PARAM_SYNC_MAILBOX_REGION_BYTES))
                                                      ? 1
                                                      : -1];

#endif
