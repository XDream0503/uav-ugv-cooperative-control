#ifndef OBSERVER_KVM_BINDING_GUARD_H
#define OBSERVER_KVM_BINDING_GUARD_H

#include <stdint.h>

typedef enum
{
    OBSERVER_KVM_BINDING_UNCHANGED = 0u,
    OBSERVER_KVM_BINDING_INITIAL,
    OBSERVER_KVM_BINDING_REBOUND
} observerKvmBindingAction;

typedef struct
{
    uint32_t ownerSession;
    uint32_t bindingEpoch;
    uint8_t primed;
} observerKvmBindingGuard;

void observerKvmBindingGuardInit(observerKvmBindingGuard *guard);
observerKvmBindingAction observerKvmBindingGuardObserve(
    observerKvmBindingGuard *guard,
    uint32_t ownerSession,
    uint32_t bindingEpoch);

#endif /* OBSERVER_KVM_BINDING_GUARD_H */
