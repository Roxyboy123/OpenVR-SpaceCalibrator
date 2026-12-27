#include "hooking.h"
#include <mutex>

namespace hooking {
std::map<std::string, IHook*> IHook::hooks;

// drivers are loaded on more than one thread, and each of them can be the first to ask for an interface
static std::mutex s_hooksMutex;

bool IHook::Exists(const std::string& name)
{
    std::lock_guard lock(s_hooksMutex);
    return hooks.find(name) != hooks.end();
}

void IHook::Register(IHook* hook)
{
    std::lock_guard lock(s_hooksMutex);
    hooks[hook->name] = hook;
}

void IHook::Unregister(IHook* hook)
{
    std::lock_guard lock(s_hooksMutex);
    hooks.erase(hook->name);
}

void IHook::DestroyAll()
{
    std::lock_guard lock(s_hooksMutex);
    for (auto& hook : hooks) {
        hook.second->Destroy();
    }
    hooks.clear();
}
}
