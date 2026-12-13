#ifndef CORE1_KVM_ROUTER_H
#define CORE1_KVM_ROUTER_H

#include <stdint.h>

typedef struct
{
    uint32_t seq;
    uint32_t routeSession;
    uint32_t routeEpoch;
    uint32_t targetSession;
    uint16_t core3AgeMs;
    uint8_t desiredTarget;
    uint8_t inputOwner;
    uint8_t routeAccepted;
    uint8_t leaseValid;
    uint8_t core1Valid;
    uint8_t core3Valid;
    uint8_t eventPending;
    uint8_t ackResult;
    uint8_t valid;
} core1KvmRouterSnapshot;

typedef struct
{
    uint8_t ready;
    uint8_t linkUp;
    uint8_t core0StatusValid;
    uint8_t core2LinkLost;
    uint8_t core0SafetyState;
    uint8_t core0StatusFlags;
    uint8_t core0RgbIntent;
    uint8_t core0SystemMode;
    uint8_t core0AltReached;
    uint16_t baseAgeMs;
} core1SystemFactsSnapshot;

/* Snapshot中的desiredTarget/inputOwner使用这一公共语义；NONE保留wire侧0xFF，
 * 调用方无需包含uartLinkProto.h。 */
#define CORE1_KVM_TARGET_CORE0 (0u)
#define CORE1_KVM_TARGET_CORE1 (1u)
#define CORE1_KVM_TARGET_CORE3 (3u)
#define CORE1_KVM_TARGET_CORE4 (4u)
#define CORE1_KVM_TARGET_NONE  (0xFFu)

#define CORE1_KVM_DISPLAY_TARGET_CORE0 (0u)
#define CORE1_KVM_DISPLAY_TARGET_CORE1 (1u)
#define CORE1_KVM_DISPLAY_TARGET_NONE  (2u)
#define CORE1_KVM_DISPLAY_TARGET_CORE3 (3u)
#define CORE1_KVM_DISPLAY_TARGET_CORE4 (4u)
#define CORE1_KVM_DISPLAY_PACK(desired, owner) \
    ((uint8_t) ((((uint8_t) (desired) & 0x07u) << 3) | ((uint8_t) (owner) & 0x07u)))
#define CORE1_KVM_DISPLAY_DESIRED(value) ((uint8_t) (((uint8_t) (value) >> 3) & 0x07u))
#define CORE1_KVM_DISPLAY_OWNER(value)   ((uint8_t) ((uint8_t) (value) & 0x07u))

void core1KvmRouterInit(uint32_t tickMs);
/* 前台两阶段：Ingress在menuTick前接收路由/事件；Finalize在menuTick后完成ACK并发布。 */
void core1KvmRouterIngress(uint32_t tickMs);
void core1KvmRouterFinalize(uint32_t tickMs);
void core1KvmRouterGetSnapshot(core1KvmRouterSnapshot *out);
void core1KvmRouterGetSystemFacts(core1SystemFactsSnapshot *out);
/* PIT ISR 只读取这一字节，不复制前台多字状态。 */
uint8_t core1KvmRouterGetDisplayStateIsr(void);

#endif /* CORE1_KVM_ROUTER_H */
