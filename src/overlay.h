#pragma once
#include <vulkan/vulkan.h>
#include <vulkan/vk_layer.h>

// Draws the flight display and the options menu over the picture right before it is shown.
namespace overlay {
void deviceCreated(VkInstance instance, VkPhysicalDevice gpu, VkDevice device, PFN_vkGetInstanceProcAddr getInstanceProc,
    PFN_vkGetDeviceProcAddr getDeviceProc, PFN_vkSetDeviceLoaderData setLoaderData);
void deviceDestroyed(VkDevice device);

// The Vulkan function to call instead of `name`, null when the overlay isn't interested.
PFN_vkVoidFunction replacement(const char* name);
}
