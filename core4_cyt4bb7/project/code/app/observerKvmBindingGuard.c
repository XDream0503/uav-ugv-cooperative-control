#include "observerKvmBindingGuard.h"

#include <string.h>

void observerKvmBindingGuardInit(observerKvmBindingGuard *guard)
{
    if (guard != 0) memset(guard, 0, sizeof(*guard));
}

observerKvmBindingAction observerKvmBindingGuardObserve(
    observerKvmBindingGuard *guard,
    uint32_t ownerSession,
    uint32_t bindingEpoch)
{
    if (guard == 0) return OBSERVER_KVM_BINDING_REBOUND;
    if (guard->primed == 0u)
    {
        guard->ownerSession = ownerSession;
        guard->bindingEpoch = bindingEpoch;
        guard->primed = 1u;
        return OBSERVER_KVM_BINDING_INITIAL;
    }
    if ((guard->ownerSession == ownerSession) &&
        (guard->bindingEpoch == bindingEpoch))
        return OBSERVER_KVM_BINDING_UNCHANGED;
    guard->ownerSession = ownerSession;
    guard->bindingEpoch = bindingEpoch;
    return OBSERVER_KVM_BINDING_REBOUND;
}
