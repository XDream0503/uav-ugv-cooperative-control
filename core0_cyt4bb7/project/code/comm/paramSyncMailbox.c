#include "paramSyncMailbox.h"

#include "cy_device_headers.h"

#include <string.h>

#define PARAM_SYNC_REQUEST_MAGIC  (0x50535251u) /* PSRQ */
#define PARAM_SYNC_RESPONSE_MAGIC (0x50535253u) /* PSRS */
#define PARAM_SYNC_MAILBOX_ABI    (1u)

typedef struct
{
    uint32_t beginSequence;
    uint32_t magic;
    uint32_t abiVersion;
    uint32_t payloadBytes;
    uint32_t producerBootGeneration;
    uint32_t sequence;
    uint32_t transactionId;
    uint32_t offset;
    uint32_t payloadCrc32;
    uint16_t dataLength;
    uint8_t op;
    uint8_t slot;
    uint8_t target;
    uint8_t state;
    uint8_t reservedHeader[6];
    uint8_t data[PARAM_SYNC_MAILBOX_DATA_MAX];
    uint8_t reservedTail[12];
    uint32_t endSequence;
} paramSyncMailboxSharedFrame;

typedef char paramSyncMailbox_frame_size_assert[
    (sizeof(paramSyncMailboxSharedFrame) == PARAM_SYNC_MAILBOX_FRAME_BYTES) ? 1 : -1];

#pragma location = PARAM_SYNC_MAILBOX_REQUEST_ADDR
__no_init static volatile paramSyncMailboxSharedFrame paramSyncRequestRegion;
#pragma location = PARAM_SYNC_MAILBOX_RESPONSE_ADDR
__no_init static volatile paramSyncMailboxSharedFrame paramSyncResponseRegion;

static uint8_t frameInputValid(uint32_t bootGeneration, uint32_t sequence,
    uint16_t dataLength)
{
    return (uint8_t) ((bootGeneration != 0u) && (sequence != 0u) &&
        (dataLength <= PARAM_SYNC_MAILBOX_DATA_MAX));
}

static void cleanRegion(volatile paramSyncMailboxSharedFrame *region)
{
    SCB_CleanDCache_by_Addr((volatile void *) region, sizeof(*region));
    __DSB();
}

static void invalidateRegion(volatile paramSyncMailboxSharedFrame *region)
{
    SCB_InvalidateDCache_by_Addr((volatile void *) region, sizeof(*region));
    __DSB();
}

static uint8_t publishFrame(volatile paramSyncMailboxSharedFrame *region,
    const paramSyncMailboxSharedFrame *frame)
{
    paramSyncMailboxSharedFrame staged;

    staged = *frame;
    staged.endSequence = 0u;

    region->beginSequence = 0u;
    region->endSequence = 0u;
    cleanRegion(region);

    memcpy((void *) region, &staged, sizeof(staged));
    cleanRegion(region);

    region->endSequence = staged.sequence;
    SCB_CleanDCache_by_Addr((volatile void *)
        (((uintptr_t) &region->endSequence) & ~((uintptr_t) 31u)), 32u);
    __DSB();
    return 1u;
}

static uint8_t sharedFrameValid(const paramSyncMailboxSharedFrame *frame,
    uint32_t magic)
{
    return (uint8_t) ((frame->beginSequence != 0u) &&
        (frame->beginSequence == frame->sequence) &&
        (frame->endSequence == frame->sequence) &&
        (frame->magic == magic) &&
        (frame->abiVersion == PARAM_SYNC_MAILBOX_ABI) &&
        (frame->payloadBytes == frame->dataLength) &&
        frameInputValid(frame->producerBootGeneration, frame->sequence,
            frame->dataLength));
}

static uint8_t tryReadFrame(volatile paramSyncMailboxSharedFrame *region,
    uint32_t magic, paramSyncMailboxSharedFrame *frame)
{
    paramSyncMailboxSharedFrame first;
    paramSyncMailboxSharedFrame second;
    uint8_t attempt;

    for (attempt = 0u; attempt < 3u; attempt++)
    {
        invalidateRegion(region);
        memcpy(&first, (const void *) region, sizeof(first));
        invalidateRegion(region);
        memcpy(&second, (const void *) region, sizeof(second));
        if (sharedFrameValid(&first, magic) &&
            sharedFrameValid(&second, magic) &&
            (memcmp(&first, &second, sizeof(first)) == 0))
        {
            *frame = second;
            return 1u;
        }
    }
    return 0u;
}

uint8_t paramSyncMailboxPublishRequest(const paramSyncMailboxRequest *request)
{
    paramSyncMailboxSharedFrame frame;
    if ((request == 0) || !frameInputValid(request->producerBootGeneration,
        request->sequence, request->dataLength)) return 0u;
    memset(&frame, 0, sizeof(frame));
    frame.beginSequence = request->sequence;
    frame.magic = PARAM_SYNC_REQUEST_MAGIC;
    frame.abiVersion = PARAM_SYNC_MAILBOX_ABI;
    frame.payloadBytes = request->dataLength;
    frame.producerBootGeneration = request->producerBootGeneration;
    frame.sequence = request->sequence;
    frame.transactionId = request->transactionId;
    frame.offset = request->offset;
    frame.payloadCrc32 = request->payloadCrc32;
    frame.dataLength = request->dataLength;
    frame.op = request->op;
    frame.slot = request->slot;
    frame.target = request->target;
    frame.state = request->flags;
    memcpy(frame.data, request->data, request->dataLength);
    return publishFrame(&paramSyncRequestRegion, &frame);
}

uint8_t paramSyncMailboxTryReadRequest(paramSyncMailboxRequest *request)
{
    paramSyncMailboxSharedFrame frame;
    paramSyncMailboxRequest candidate;
    if ((request == 0) || !tryReadFrame(&paramSyncRequestRegion,
        PARAM_SYNC_REQUEST_MAGIC, &frame)) return 0u;
    memset(&candidate, 0, sizeof(candidate));
    candidate.producerBootGeneration = frame.producerBootGeneration;
    candidate.sequence = frame.sequence;
    candidate.transactionId = frame.transactionId;
    candidate.offset = frame.offset;
    candidate.payloadCrc32 = frame.payloadCrc32;
    candidate.dataLength = frame.dataLength;
    candidate.op = frame.op;
    candidate.slot = frame.slot;
    candidate.target = frame.target;
    candidate.flags = frame.state;
    memcpy(candidate.data, frame.data, frame.dataLength);
    *request = candidate;
    return 1u;
}

uint8_t paramSyncMailboxPublishResponse(const paramSyncMailboxResponse *response)
{
    paramSyncMailboxSharedFrame frame;
    if ((response == 0) || !frameInputValid(response->producerBootGeneration,
        response->sequence, response->dataLength)) return 0u;
    memset(&frame, 0, sizeof(frame));
    frame.beginSequence = response->sequence;
    frame.magic = PARAM_SYNC_RESPONSE_MAGIC;
    frame.abiVersion = PARAM_SYNC_MAILBOX_ABI;
    frame.payloadBytes = response->dataLength;
    frame.producerBootGeneration = response->producerBootGeneration;
    frame.sequence = response->sequence;
    frame.transactionId = response->transactionId;
    frame.offset = response->offset;
    frame.payloadCrc32 = response->payloadCrc32;
    frame.dataLength = response->dataLength;
    frame.op = response->op;
    frame.slot = response->slot;
    frame.target = response->target;
    frame.state = response->status;
    memcpy(frame.data, response->data, response->dataLength);
    return publishFrame(&paramSyncResponseRegion, &frame);
}

uint8_t paramSyncMailboxTryReadResponse(paramSyncMailboxResponse *response)
{
    paramSyncMailboxSharedFrame frame;
    paramSyncMailboxResponse candidate;
    if ((response == 0) || !tryReadFrame(&paramSyncResponseRegion,
        PARAM_SYNC_RESPONSE_MAGIC, &frame)) return 0u;
    memset(&candidate, 0, sizeof(candidate));
    candidate.producerBootGeneration = frame.producerBootGeneration;
    candidate.sequence = frame.sequence;
    candidate.transactionId = frame.transactionId;
    candidate.offset = frame.offset;
    candidate.payloadCrc32 = frame.payloadCrc32;
    candidate.dataLength = frame.dataLength;
    candidate.op = frame.op;
    candidate.slot = frame.slot;
    candidate.target = frame.target;
    candidate.status = frame.state;
    memcpy(candidate.data, frame.data, frame.dataLength);
    *response = candidate;
    return 1u;
}
