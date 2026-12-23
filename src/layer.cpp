// Minimal Vulkan layer. It gets this DLL loaded into an unmodified Cemu, and gives the overlay the
// functions it needs to draw.
#include <windows.h>

#include <cstring>
#include <mutex>
#include <unordered_map>

#include <vulkan/vulkan.h>
#include <vulkan/vk_layer.h>

#include "hooks.h"
#include "overlay.h"

namespace {
struct InstanceData {
    VkInstance instance;
    PFN_vkGetInstanceProcAddr getProcAddr;
};

std::mutex s_mutex;
std::unordered_map<void*, InstanceData> s_instances;
std::unordered_map<void*, PFN_vkGetDeviceProcAddr> s_devices;

// Handles of the same instance or device share the loader's dispatch table pointer.
void* keyOf(const void* handle) { return *static_cast<void* const*>(handle); }

template <typename LinkInfo>
LinkInfo* findLink(const void* pNext, VkStructureType type, VkLayerFunction function = VK_LAYER_LINK_INFO) {
    auto* info = static_cast<LinkInfo*>(const_cast<void*>(pNext));
    while (info && !(info->sType == type && info->function == function)) {
        info = static_cast<LinkInfo*>(const_cast<void*>(info->pNext));
    }
    return info;
}

VKAPI_ATTR VkResult VKAPI_CALL CreateInstance(const VkInstanceCreateInfo* info, const VkAllocationCallbacks* allocator, VkInstance* instance) {
    auto* link = findLink<VkLayerInstanceCreateInfo>(info->pNext, VK_STRUCTURE_TYPE_LOADER_INSTANCE_CREATE_INFO);
    if (!link) {
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    const auto next = link->u.pLayerInfo->pfnNextGetInstanceProcAddr;
    link->u.pLayerInfo = link->u.pLayerInfo->pNext;
    const auto create = reinterpret_cast<PFN_vkCreateInstance>(next(VK_NULL_HANDLE, "vkCreateInstance"));
    const VkResult result = create(info, allocator, instance);
    if (result == VK_SUCCESS) {
        std::scoped_lock lock(s_mutex);
        s_instances[keyOf(*instance)] = { *instance, next };
    }
    return result;
}

VKAPI_ATTR void VKAPI_CALL DestroyInstance(VkInstance instance, const VkAllocationCallbacks* allocator) {
    if (!instance) {
        return;
    }
    PFN_vkDestroyInstance destroy;
    {
        std::scoped_lock lock(s_mutex);
        const auto it = s_instances.find(keyOf(instance));
        destroy = reinterpret_cast<PFN_vkDestroyInstance>(it->second.getProcAddr(instance, "vkDestroyInstance"));
        s_instances.erase(it);
    }
    destroy(instance, allocator);
}

VKAPI_ATTR VkResult VKAPI_CALL CreateDevice(VkPhysicalDevice gpu, const VkDeviceCreateInfo* info, const VkAllocationCallbacks* allocator, VkDevice* device) {
    auto* link = findLink<VkLayerDeviceCreateInfo>(info->pNext, VK_STRUCTURE_TYPE_LOADER_DEVICE_CREATE_INFO);
    if (!link) {
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    const auto* loaderData = findLink<VkLayerDeviceCreateInfo>(info->pNext, VK_STRUCTURE_TYPE_LOADER_DEVICE_CREATE_INFO, VK_LOADER_DATA_CALLBACK);
    const auto setLoaderData = loaderData ? loaderData->u.pfnSetDeviceLoaderData : nullptr;
    const auto nextInstance = link->u.pLayerInfo->pfnNextGetInstanceProcAddr;
    const auto nextDevice = link->u.pLayerInfo->pfnNextGetDeviceProcAddr;
    link->u.pLayerInfo = link->u.pLayerInfo->pNext;

    VkInstance instance;
    {
        std::scoped_lock lock(s_mutex);
        instance = s_instances.at(keyOf(gpu)).instance;
    }
    const auto create = reinterpret_cast<PFN_vkCreateDevice>(nextInstance(instance, "vkCreateDevice"));
    const VkResult result = create(gpu, info, allocator, device);
    if (result == VK_SUCCESS) {
        {
            std::scoped_lock lock(s_mutex);
            s_devices[keyOf(*device)] = nextDevice;
        }
        overlay::deviceCreated(instance, gpu, *device, nextInstance, nextDevice, setLoaderData);
        // Cemu creates its device right before it loads the game, in time for the patches.
        installHooks();
    }
    return result;
}

VKAPI_ATTR void VKAPI_CALL DestroyDevice(VkDevice device, const VkAllocationCallbacks* allocator) {
    if (!device) {
        return;
    }
    PFN_vkDestroyDevice destroy;
    {
        std::scoped_lock lock(s_mutex);
        const auto it = s_devices.find(keyOf(device));
        destroy = reinterpret_cast<PFN_vkDestroyDevice>(it->second(device, "vkDestroyDevice"));
        s_devices.erase(it);
    }
    overlay::deviceDestroyed(device);
    destroy(device, allocator);
}
}

extern "C" __declspec(dllexport) VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL BotwFpv_GetDeviceProcAddr(VkDevice device, const char* name) {
    if (std::strcmp(name, "vkGetDeviceProcAddr") == 0) return reinterpret_cast<PFN_vkVoidFunction>(BotwFpv_GetDeviceProcAddr);
    if (std::strcmp(name, "vkDestroyDevice") == 0) return reinterpret_cast<PFN_vkVoidFunction>(DestroyDevice);
    if (const auto function = overlay::replacement(name)) return function;
    PFN_vkGetDeviceProcAddr next = nullptr;
    {
        std::scoped_lock lock(s_mutex);
        const auto it = s_devices.find(keyOf(device));
        if (it != s_devices.end()) next = it->second;
    }
    return next ? next(device, name) : nullptr;
}

extern "C" __declspec(dllexport) VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL BotwFpv_GetInstanceProcAddr(VkInstance instance, const char* name) {
    if (std::strcmp(name, "vkGetInstanceProcAddr") == 0) return reinterpret_cast<PFN_vkVoidFunction>(BotwFpv_GetInstanceProcAddr);
    if (std::strcmp(name, "vkCreateInstance") == 0) return reinterpret_cast<PFN_vkVoidFunction>(CreateInstance);
    if (std::strcmp(name, "vkDestroyInstance") == 0) return reinterpret_cast<PFN_vkVoidFunction>(DestroyInstance);
    if (std::strcmp(name, "vkCreateDevice") == 0) return reinterpret_cast<PFN_vkVoidFunction>(CreateDevice);
    if (std::strcmp(name, "vkGetDeviceProcAddr") == 0) return reinterpret_cast<PFN_vkVoidFunction>(BotwFpv_GetDeviceProcAddr);
    if (std::strcmp(name, "vkDestroyDevice") == 0) return reinterpret_cast<PFN_vkVoidFunction>(DestroyDevice);
    if (const auto function = overlay::replacement(name)) return function;
    if (!instance) return nullptr;
    PFN_vkGetInstanceProcAddr next = nullptr;
    {
        std::scoped_lock lock(s_mutex);
        const auto it = s_instances.find(keyOf(instance));
        if (it != s_instances.end()) next = it->second.getProcAddr;
    }
    return next ? next(instance, name) : nullptr;
}

extern "C" __declspec(dllexport) VKAPI_ATTR VkResult VKAPI_CALL BotwFpv_Negotiate(VkNegotiateLayerInterface* version) {
    if (!version || version->sType != LAYER_NEGOTIATE_INTERFACE_STRUCT || version->loaderLayerInterfaceVersion < 2) {
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    version->loaderLayerInterfaceVersion = 2;
    version->pfnGetInstanceProcAddr = BotwFpv_GetInstanceProcAddr;
    version->pfnGetDeviceProcAddr = BotwFpv_GetDeviceProcAddr;
    version->pfnGetPhysicalDeviceProcAddr = nullptr;

    // Cemu keeps pointers to our hooks: never let the Vulkan loader unload this DLL.
    HMODULE self;
    GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_PIN,
        reinterpret_cast<LPCWSTR>(&BotwFpv_Negotiate), &self);
    return VK_SUCCESS;
}
