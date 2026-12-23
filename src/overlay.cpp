#include "overlay.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

#include "hooks.h"
#include "log.h"
#include "panel.h"
#include "shaders.h"

namespace {
#define DEVICE_FUNCTIONS(X) \
    X(CreateSwapchainKHR) X(DestroySwapchainKHR) X(GetSwapchainImagesKHR) X(QueuePresentKHR) X(GetDeviceQueue) X(GetDeviceQueue2) \
    X(CreateCommandPool) X(DestroyCommandPool) X(AllocateCommandBuffers) X(BeginCommandBuffer) X(EndCommandBuffer) \
    X(CmdPipelineBarrier) X(CmdCopyBufferToImage) X(QueueSubmit) X(CreateFence) X(DestroyFence) X(WaitForFences) X(ResetFences) \
    X(CreateSemaphore) X(DestroySemaphore) X(CreateBuffer) X(DestroyBuffer) X(GetBufferMemoryRequirements) \
    X(AllocateMemory) X(FreeMemory) X(BindBufferMemory) X(MapMemory) \
    X(CreateImage) X(DestroyImage) X(GetImageMemoryRequirements) X(BindImageMemory) X(CreateImageView) X(DestroyImageView) \
    X(CreateRenderPass) X(DestroyRenderPass) X(CreateFramebuffer) X(DestroyFramebuffer) X(CreateShaderModule) X(DestroyShaderModule) \
    X(CreateDescriptorSetLayout) X(DestroyDescriptorSetLayout) X(CreateDescriptorPool) X(DestroyDescriptorPool) \
    X(AllocateDescriptorSets) X(UpdateDescriptorSets) X(CreatePipelineLayout) X(DestroyPipelineLayout) \
    X(CreateGraphicsPipelines) X(DestroyPipeline) X(CmdBeginRenderPass) X(CmdEndRenderPass) X(CmdBindPipeline) \
    X(CmdBindDescriptorSets) X(CmdPushConstants) X(CmdSetViewport) X(CmdSetScissor) X(CmdDraw)

constexpr uint32_t kMostPictures = 8; // drone, its shadow, five blocks of flight display, menu

struct Picture { // to show at this place, from the top left corner
    const Panel* panel;
    int32_t x, y;
};

struct Texture {
    VkImage image = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkDescriptorSet set = VK_NULL_HANDLE;
    int width = 0, height = 0;
};

struct Frame { // one per swapchain image
    VkImageView view = VK_NULL_HANDLE;
    VkFramebuffer target = VK_NULL_HANDLE;
    VkCommandBuffer commands = VK_NULL_HANDLE;
    VkFence fence = VK_NULL_HANDLE;
    VkSemaphore done = VK_NULL_HANDLE;
    VkBuffer buffer = VK_NULL_HANDLE; // the pictures on their way to the textures
    VkDeviceMemory memory = VK_NULL_HANDLE;
    void* mapped = nullptr;
    VkDeviceSize size = 0;
    Texture textures[kMostPictures];
};

struct Swapchain {
    VkExtent2D extent{};
    VkFormat format = VK_FORMAT_UNDEFINED;
    bool usable = false;
    bool failed = false;
    uint32_t family = 0;
    VkCommandPool pool = VK_NULL_HANDLE;
    VkRenderPass pass = VK_NULL_HANDLE;
    VkDescriptorSetLayout setLayout = VK_NULL_HANDLE;
    VkDescriptorPool sets = VK_NULL_HANDLE;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    VkPipeline pipeline = VK_NULL_HANDLE;
    std::vector<Frame> frames;

    bool srgb() const { return format == VK_FORMAT_B8G8R8A8_SRGB || format == VK_FORMAT_R8G8B8A8_SRGB; }
    // The window's picture turns colours into sRGB by itself: the textures must do the opposite when read.
    VkFormat textureFormat() const { return srgb() ? VK_FORMAT_B8G8R8A8_SRGB : VK_FORMAT_B8G8R8A8_UNORM; }
};

struct Device {
    VkDevice handle = VK_NULL_HANDLE;
    VkPhysicalDevice gpu = VK_NULL_HANDLE;
    PFN_vkSetDeviceLoaderData setLoaderData = nullptr;
    PFN_vkGetPhysicalDeviceSurfaceCapabilitiesKHR surfaceCapabilities = nullptr;
    VkPhysicalDeviceMemoryProperties memory{};
#define DECLARE(name) PFN_vk##name name = nullptr;
    DEVICE_FUNCTIONS(DECLARE)
#undef DECLARE
    std::map<VkQueue, uint32_t> queues; // and their family
    std::map<VkSwapchainKHR, Swapchain> swapchains;
};

std::mutex s_mutex;
std::map<void*, std::shared_ptr<Device>> s_devices;
std::vector<Menu::Line> s_lines;
Panel s_panel;
int s_paintedFor = 0;
Hud s_hud;
std::chrono::steady_clock::time_point s_hudTime;

std::shared_ptr<Device> find(const void* handle) {
    std::scoped_lock lock(s_mutex);
    const auto it = s_devices.find(*static_cast<void* const*>(handle));
    return it != s_devices.end() ? it->second : nullptr;
}

void destroyTexture(Device& d, Texture& t) {
    if (t.view) d.DestroyImageView(d.handle, t.view, nullptr);
    if (t.image) d.DestroyImage(d.handle, t.image, nullptr);
    if (t.memory) d.FreeMemory(d.handle, t.memory, nullptr);
    t = { .set = t.set };
}

void destroyFrames(Device& d, Swapchain& chain) {
    for (Frame& f : chain.frames) {
        if (f.fence) d.WaitForFences(d.handle, 1, &f.fence, VK_TRUE, 1000000000);
        if (f.fence) d.DestroyFence(d.handle, f.fence, nullptr);
        if (f.done) d.DestroySemaphore(d.handle, f.done, nullptr);
        if (f.buffer) d.DestroyBuffer(d.handle, f.buffer, nullptr);
        if (f.memory) d.FreeMemory(d.handle, f.memory, nullptr);
        for (Texture& t : f.textures) destroyTexture(d, t);
        if (f.target) d.DestroyFramebuffer(d.handle, f.target, nullptr);
        if (f.view) d.DestroyImageView(d.handle, f.view, nullptr);
    }
    chain.frames.clear();
    if (chain.pipeline) d.DestroyPipeline(d.handle, chain.pipeline, nullptr);
    if (chain.layout) d.DestroyPipelineLayout(d.handle, chain.layout, nullptr);
    if (chain.sets) d.DestroyDescriptorPool(d.handle, chain.sets, nullptr);
    if (chain.setLayout) d.DestroyDescriptorSetLayout(d.handle, chain.setLayout, nullptr);
    if (chain.pass) d.DestroyRenderPass(d.handle, chain.pass, nullptr);
    if (chain.pool) d.DestroyCommandPool(d.handle, chain.pool, nullptr);
    chain.pipeline = VK_NULL_HANDLE;
    chain.layout = VK_NULL_HANDLE;
    chain.sets = VK_NULL_HANDLE;
    chain.setLayout = VK_NULL_HANDLE;
    chain.pass = VK_NULL_HANDLE;
    chain.pool = VK_NULL_HANDLE;
}

// Draws one see-through picture over what the game rendered.
bool createPipeline(Device& d, Swapchain& chain, uint32_t frames) {
    VkAttachmentDescription screen{};
    screen.format = chain.format;
    screen.samples = VK_SAMPLE_COUNT_1_BIT;
    screen.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
    screen.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    screen.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    screen.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    screen.initialLayout = screen.finalLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
    const VkAttachmentReference reference{ 0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL };
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &reference;
    VkSubpassDependency before{};
    before.srcSubpass = VK_SUBPASS_EXTERNAL;
    before.srcStageMask = before.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    before.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    VkRenderPassCreateInfo pass{ VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO };
    pass.attachmentCount = 1;
    pass.pAttachments = &screen;
    pass.subpassCount = 1;
    pass.pSubpasses = &subpass;
    pass.dependencyCount = 1;
    pass.pDependencies = &before;
    if (d.CreateRenderPass(d.handle, &pass, nullptr, &chain.pass) != VK_SUCCESS) return false;

    const VkDescriptorSetLayoutBinding binding{ 0, VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr };
    VkDescriptorSetLayoutCreateInfo setLayout{ VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO };
    setLayout.bindingCount = 1;
    setLayout.pBindings = &binding;
    const VkDescriptorPoolSize room{ VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, frames * kMostPictures };
    VkDescriptorPoolCreateInfo sets{ VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO };
    sets.maxSets = frames * kMostPictures;
    sets.poolSizeCount = 1;
    sets.pPoolSizes = &room;
    const VkPushConstantRange corner{ VK_SHADER_STAGE_FRAGMENT_BIT, 0, 8 };
    VkPipelineLayoutCreateInfo layout{ VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO };
    layout.setLayoutCount = 1;
    layout.pSetLayouts = &chain.setLayout;
    layout.pushConstantRangeCount = 1;
    layout.pPushConstantRanges = &corner;
    if (d.CreateDescriptorSetLayout(d.handle, &setLayout, nullptr, &chain.setLayout) != VK_SUCCESS
        || d.CreateDescriptorPool(d.handle, &sets, nullptr, &chain.sets) != VK_SUCCESS
        || d.CreatePipelineLayout(d.handle, &layout, nullptr, &chain.layout) != VK_SUCCESS) return false;

    VkPipelineShaderStageCreateInfo stages[2]{};
    const auto stage = [&](int index, VkShaderStageFlagBits kind, const uint32_t* code, size_t size) {
        VkShaderModuleCreateInfo module{ VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO };
        module.codeSize = size;
        module.pCode = code;
        stages[index].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[index].stage = kind;
        stages[index].pName = "main";
        return d.CreateShaderModule(d.handle, &module, nullptr, &stages[index].module) == VK_SUCCESS;
    };
    bool ready = stage(0, VK_SHADER_STAGE_VERTEX_BIT, kVertexShader, sizeof kVertexShader)
        && stage(1, VK_SHADER_STAGE_FRAGMENT_BIT, kFragmentShader, sizeof kFragmentShader);

    const VkPipelineVertexInputStateCreateInfo vertices{ VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO };
    VkPipelineInputAssemblyStateCreateInfo assembly{ VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO };
    assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{ VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO };
    viewport.viewportCount = viewport.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo raster{ VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO };
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.lineWidth = 1;
    VkPipelineMultisampleStateCreateInfo samples{ VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO };
    samples.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineColorBlendAttachmentState mix{};
    mix.blendEnable = VK_TRUE;
    mix.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    mix.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    mix.srcAlphaBlendFactor = VK_BLEND_FACTOR_ZERO;
    mix.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    mix.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    VkPipelineColorBlendStateCreateInfo blend{ VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO };
    blend.attachmentCount = 1;
    blend.pAttachments = &mix;
    const VkDynamicState changing[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
    VkPipelineDynamicStateCreateInfo dynamic{ VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO };
    dynamic.dynamicStateCount = 2;
    dynamic.pDynamicStates = changing;
    VkGraphicsPipelineCreateInfo pipeline{ VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO };
    pipeline.stageCount = 2;
    pipeline.pStages = stages;
    pipeline.pVertexInputState = &vertices;
    pipeline.pInputAssemblyState = &assembly;
    pipeline.pViewportState = &viewport;
    pipeline.pRasterizationState = &raster;
    pipeline.pMultisampleState = &samples;
    pipeline.pColorBlendState = &blend;
    pipeline.pDynamicState = &dynamic;
    pipeline.layout = chain.layout;
    pipeline.renderPass = chain.pass;
    ready = ready && d.CreateGraphicsPipelines(d.handle, VK_NULL_HANDLE, 1, &pipeline, nullptr, &chain.pipeline) == VK_SUCCESS;
    for (const auto& s : stages) {
        if (s.module) d.DestroyShaderModule(d.handle, s.module, nullptr);
    }
    return ready;
}

bool createView(Device& d, VkImage image, VkFormat format, VkImageView& view) {
    VkImageViewCreateInfo info{ VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO };
    info.image = image;
    info.viewType = VK_IMAGE_VIEW_TYPE_2D;
    info.format = format;
    info.subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 };
    return d.CreateImageView(d.handle, &info, nullptr, &view) == VK_SUCCESS;
}

bool createFrames(Device& d, VkSwapchainKHR handle, Swapchain& chain, uint32_t family) {
    uint32_t count = 0;
    if (d.GetSwapchainImagesKHR(d.handle, handle, &count, nullptr) != VK_SUCCESS || count == 0) return false;
    std::vector<VkImage> images(count);
    if (d.GetSwapchainImagesKHR(d.handle, handle, &count, images.data()) != VK_SUCCESS) return false;
    if (!createPipeline(d, chain, count)) return false;

    VkCommandPoolCreateInfo pool{ VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO };
    pool.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    pool.queueFamilyIndex = family;
    if (d.CreateCommandPool(d.handle, &pool, nullptr, &chain.pool) != VK_SUCCESS) return false;
    chain.family = family;
    chain.frames.resize(count);
    for (uint32_t i = 0; i < count; ++i) {
        Frame& f = chain.frames[i];
        VkCommandBufferAllocateInfo allocate{ VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO };
        allocate.commandPool = chain.pool;
        allocate.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        allocate.commandBufferCount = 1;
        VkFenceCreateInfo fence{ VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
        fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        const VkSemaphoreCreateInfo semaphore{ VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO };
        if (d.AllocateCommandBuffers(d.handle, &allocate, &f.commands) != VK_SUCCESS
            || d.setLoaderData(d.handle, f.commands) != VK_SUCCESS // the loader doesn't know objects made by layers
            || d.CreateFence(d.handle, &fence, nullptr, &f.fence) != VK_SUCCESS
            || d.CreateSemaphore(d.handle, &semaphore, nullptr, &f.done) != VK_SUCCESS
            || !createView(d, images[i], chain.format, f.view)) {
            return false;
        }
        VkFramebufferCreateInfo target{ VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO };
        target.renderPass = chain.pass;
        target.attachmentCount = 1;
        target.pAttachments = &f.view;
        target.width = chain.extent.width;
        target.height = chain.extent.height;
        target.layers = 1;
        if (d.CreateFramebuffer(d.handle, &target, nullptr, &f.target) != VK_SUCCESS) return false;
        for (Texture& t : f.textures) {
            VkDescriptorSetAllocateInfo set{ VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO };
            set.descriptorPool = chain.sets;
            set.descriptorSetCount = 1;
            set.pSetLayouts = &chain.setLayout;
            if (d.AllocateDescriptorSets(d.handle, &set, &t.set) != VK_SUCCESS) return false;
        }
    }
    return true;
}

VkDeviceMemory allocateMemory(Device& d, const VkMemoryRequirements& needs, VkMemoryPropertyFlags wanted) {
    VkDeviceMemory memory = VK_NULL_HANDLE;
    for (uint32_t type = 0; type < d.memory.memoryTypeCount; ++type) {
        if (!(needs.memoryTypeBits & 1u << type) || (d.memory.memoryTypes[type].propertyFlags & wanted) != wanted) continue;
        VkMemoryAllocateInfo allocate{ VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO };
        allocate.allocationSize = needs.size;
        allocate.memoryTypeIndex = type;
        return d.AllocateMemory(d.handle, &allocate, nullptr, &memory) == VK_SUCCESS ? memory : VK_NULL_HANDLE;
    }
    return VK_NULL_HANDLE;
}

// Only call once the frame's fence is signaled.
bool resizeTexture(Device& d, Texture& t, VkFormat format, int width, int height) {
    if (t.view && t.width == width && t.height == height) return true;
    destroyTexture(d, t);
    VkImageCreateInfo image{ VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO };
    image.imageType = VK_IMAGE_TYPE_2D;
    image.format = format;
    image.extent = { static_cast<uint32_t>(width), static_cast<uint32_t>(height), 1 };
    image.mipLevels = image.arrayLayers = 1;
    image.samples = VK_SAMPLE_COUNT_1_BIT;
    image.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    if (d.CreateImage(d.handle, &image, nullptr, &t.image) != VK_SUCCESS) return false;
    VkMemoryRequirements needs;
    d.GetImageMemoryRequirements(d.handle, t.image, &needs);
    t.memory = allocateMemory(d, needs, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (!t.memory || d.BindImageMemory(d.handle, t.image, t.memory, 0) != VK_SUCCESS || !createView(d, t.image, format, t.view)) return false;
    t.width = width;
    t.height = height;
    const VkDescriptorImageInfo source{ VK_NULL_HANDLE, t.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL };
    VkWriteDescriptorSet write{ VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET };
    write.dstSet = t.set;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
    write.pImageInfo = &source;
    d.UpdateDescriptorSets(d.handle, 1, &write, 0, nullptr);
    return true;
}

bool reserve(Device& d, Frame& f, VkDeviceSize size) {
    if (f.size >= size) return true;
    if (f.buffer) d.DestroyBuffer(d.handle, f.buffer, nullptr);
    if (f.memory) d.FreeMemory(d.handle, f.memory, nullptr);
    f.buffer = VK_NULL_HANDLE;
    f.memory = VK_NULL_HANDLE;
    f.size = 0;
    VkBufferCreateInfo buffer{ VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO };
    buffer.size = size;
    buffer.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
    if (d.CreateBuffer(d.handle, &buffer, nullptr, &f.buffer) != VK_SUCCESS) return false;
    VkMemoryRequirements needs;
    d.GetBufferMemoryRequirements(d.handle, f.buffer, &needs);
    f.memory = allocateMemory(d, needs, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    if (!f.memory || d.BindBufferMemory(d.handle, f.buffer, f.memory, 0) != VK_SUCCESS
        || d.MapMemory(d.handle, f.memory, 0, VK_WHOLE_SIZE, 0, &f.mapped) != VK_SUCCESS) return false;
    f.size = size;
    return true;
}

// Submits the drawing. The window's picture is then ready when the returned semaphore is signaled; null = nothing was submitted.
VkSemaphore draw(Device& d, VkQueue queue, Swapchain& chain, uint32_t imageIndex, const std::vector<Picture>& pictures, const VkPresentInfoKHR& present) {
    Frame& f = chain.frames[imageIndex];
    VkDeviceSize size = 0;
    for (const Picture& p : pictures) size += p.panel->pixels.size() * 4;
    if (d.WaitForFences(d.handle, 1, &f.fence, VK_TRUE, 1000000000) != VK_SUCCESS || !reserve(d, f, size)) {
        return VK_NULL_HANDLE;
    }
    VkCommandBufferBeginInfo begin{ VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO };
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    if (d.BeginCommandBuffer(f.commands, &begin) != VK_SUCCESS) return VK_NULL_HANDLE;

    VkDeviceSize offset = 0;
    for (size_t i = 0; i < pictures.size(); ++i) {
        const Panel& panel = *pictures[i].panel;
        Texture& t = f.textures[i];
        if (!resizeTexture(d, t, chain.textureFormat(), panel.width, panel.height)) {
            chain.failed = true;
            return VK_NULL_HANDLE;
        }
        std::memcpy(static_cast<uint8_t*>(f.mapped) + offset, panel.pixels.data(), panel.pixels.size() * 4);
        VkImageMemoryBarrier barrier{ VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER };
        barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.image = t.image;
        barrier.subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 };
        barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        d.CmdPipelineBarrier(f.commands, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &barrier);
        VkBufferImageCopy copy{};
        copy.bufferOffset = offset;
        copy.imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 };
        copy.imageExtent = { static_cast<uint32_t>(panel.width), static_cast<uint32_t>(panel.height), 1 };
        d.CmdCopyBufferToImage(f.commands, f.buffer, t.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
        barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        d.CmdPipelineBarrier(f.commands, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1, &barrier);
        offset += panel.pixels.size() * 4;
    }

    VkRenderPassBeginInfo pass{ VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO };
    pass.renderPass = chain.pass;
    pass.framebuffer = f.target;
    pass.renderArea.extent = chain.extent;
    d.CmdBeginRenderPass(f.commands, &pass, VK_SUBPASS_CONTENTS_INLINE);
    d.CmdBindPipeline(f.commands, VK_PIPELINE_BIND_POINT_GRAPHICS, chain.pipeline);
    const VkViewport viewport{ 0, 0, static_cast<float>(chain.extent.width), static_cast<float>(chain.extent.height), 0, 1 };
    d.CmdSetViewport(f.commands, 0, 1, &viewport);
    for (size_t i = 0; i < pictures.size(); ++i) {
        const Picture& p = pictures[i];
        const int32_t left = std::max(0, p.x), top = std::max(0, p.y);
        const int32_t right = std::min<int32_t>(p.x + p.panel->width, chain.extent.width), bottom = std::min<int32_t>(p.y + p.panel->height, chain.extent.height);
        if (right <= left || bottom <= top) continue;
        const VkRect2D area{ { left, top }, { static_cast<uint32_t>(right - left), static_cast<uint32_t>(bottom - top) } };
        const int32_t corner[2] = { p.x, p.y };
        d.CmdSetScissor(f.commands, 0, 1, &area);
        d.CmdBindDescriptorSets(f.commands, VK_PIPELINE_BIND_POINT_GRAPHICS, chain.layout, 0, 1, &f.textures[i].set, 0, nullptr);
        d.CmdPushConstants(f.commands, chain.layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof corner, corner);
        d.CmdDraw(f.commands, 3, 1, 0, 0);
    }
    d.CmdEndRenderPass(f.commands);
    if (d.EndCommandBuffer(f.commands) != VK_SUCCESS) return VK_NULL_HANDLE;

    const std::vector<VkPipelineStageFlags> stages(present.waitSemaphoreCount, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT);
    VkSubmitInfo submit{ VK_STRUCTURE_TYPE_SUBMIT_INFO };
    submit.waitSemaphoreCount = present.waitSemaphoreCount;
    submit.pWaitSemaphores = present.pWaitSemaphores;
    submit.pWaitDstStageMask = stages.data();
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &f.commands;
    submit.signalSemaphoreCount = 1;
    submit.pSignalSemaphores = &f.done;
    d.ResetFences(d.handle, 1, &f.fence);
    if (d.QueueSubmit(queue, 1, &submit, f.fence) != VK_SUCCESS) {
        chain.failed = true; // the fence will never be signaled
        return VK_NULL_HANDLE;
    }
    return f.done;
}

VKAPI_ATTR void VKAPI_CALL GetDeviceQueue(VkDevice device, uint32_t family, uint32_t index, VkQueue* queue) {
    const auto d = find(device);
    d->GetDeviceQueue(device, family, index, queue);
    std::scoped_lock lock(s_mutex);
    d->queues[*queue] = family;
}

VKAPI_ATTR void VKAPI_CALL GetDeviceQueue2(VkDevice device, const VkDeviceQueueInfo2* info, VkQueue* queue) {
    const auto d = find(device);
    d->GetDeviceQueue2(device, info, queue);
    std::scoped_lock lock(s_mutex);
    d->queues[*queue] = info->queueFamilyIndex;
}

VKAPI_ATTR VkResult VKAPI_CALL CreateSwapchainKHR(VkDevice device, const VkSwapchainCreateInfoKHR* info, const VkAllocationCallbacks* allocator, VkSwapchainKHR* swapchain) {
    const auto d = find(device);
    VkSwapchainCreateInfoKHR changed = *info;
    VkSurfaceCapabilitiesKHR surface{};
    if (d->surfaceCapabilities && d->surfaceCapabilities(d->gpu, info->surface, &surface) == VK_SUCCESS) {
        changed.imageUsage |= surface.supportedUsageFlags & VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    }
    const VkResult result = d->CreateSwapchainKHR(device, &changed, allocator, swapchain);
    if (result != VK_SUCCESS) {
        return result;
    }
    Swapchain chain;
    chain.extent = info->imageExtent;
    chain.format = info->imageFormat;
    chain.usable = (changed.imageUsage & VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT) != 0 && d->setLoaderData
        && (chain.srgb() || info->imageFormat == VK_FORMAT_B8G8R8A8_UNORM || info->imageFormat == VK_FORMAT_R8G8B8A8_UNORM);
    logLine("Window picture %ux%u, format %d%s", chain.extent.width, chain.extent.height, info->imageFormat,
        chain.usable ? "" : ": the menu and the flight display can't be drawn on it");
    std::scoped_lock lock(s_mutex);
    d->swapchains[*swapchain] = std::move(chain);
    return result;
}

VKAPI_ATTR void VKAPI_CALL DestroySwapchainKHR(VkDevice device, VkSwapchainKHR swapchain, const VkAllocationCallbacks* allocator) {
    const auto d = find(device);
    {
        std::scoped_lock lock(s_mutex);
        const auto it = d->swapchains.find(swapchain);
        if (it != d->swapchains.end()) {
            destroyFrames(*d, it->second);
            d->swapchains.erase(it);
        }
    }
    d->DestroySwapchainKHR(device, swapchain, allocator);
}

VKAPI_ATTR VkResult VKAPI_CALL QueuePresentKHR(VkQueue queue, const VkPresentInfoKHR* info) {
    const auto d = find(queue);
    std::vector<Menu::Line> lines = pollMenu();
    HudData hud;
    const bool showHud = pollHud(hud);
    DroneView view;
    const bool showDrone = pollDrone(view);
    if ((lines.empty() && !showHud && !showDrone) || info->swapchainCount != 1) {
        return d->QueuePresentKHR(queue, info);
    }
    VkPresentInfoKHR changed = *info;
    VkSemaphore done = VK_NULL_HANDLE;
    {
        std::scoped_lock lock(s_mutex);
        const auto chain = d->swapchains.find(info->pSwapchains[0]);
        const auto family = d->queues.find(queue);
        if (chain != d->swapchains.end() && family != d->queues.end() && chain->second.usable && !chain->second.failed) {
            Swapchain& c = chain->second;
            if (c.frames.empty() && !createFrames(*d, info->pSwapchains[0], c, family->second)) {
                c.failed = true;
            }
            if (!c.failed && c.family == family->second && info->pImageIndices[0] < c.frames.size()) {
                const int screen = static_cast<int>(std::min(c.extent.height, c.extent.width * 9 / 16));
                const int width = static_cast<int>(c.extent.width), height = static_cast<int>(c.extent.height);
                std::vector<Picture> pictures;
                std::vector<Placed> blocks;
                blocks.reserve(kMostPictures); // pictures point to them
                const auto add = [&](Placed&& block) {
                    if (block.panel.pixels.empty()) return;
                    blocks.push_back(std::move(block));
                    pictures.push_back({ &blocks.back().panel, blocks.back().x, blocks.back().y });
                };
                if (showDrone) { // over the game's picture, which keeps its shape in the window
                    const int across = screen * 16 / 9;
                    for (const auto& draw : { drawDroneShadow, drawDrone }) {
                        Placed block = draw(view, across, screen);
                        block.x += (width - across) / 2;
                        block.y += (height - screen) / 2;
                        add(std::move(block));
                    }
                }
                if (showHud) {
                    const auto now = std::chrono::steady_clock::now();
                    const float passed = std::chrono::duration<float>(now - s_hudTime).count();
                    s_hudTime = now;
                    if (passed > 0.5f) s_hud.reset(); // it was away
                    s_hud.update(hud, passed);
                    for (Placed& block : s_hud.paint(width, height)) add(std::move(block));
                }
                if (!lines.empty()) {
                    if (lines != s_lines || screen != s_paintedFor) {
                        s_panel = paintPanel(lines, screen);
                        s_lines = std::move(lines);
                        s_paintedFor = screen;
                    }
                    if (!s_panel.pixels.empty()) pictures.push_back({ &s_panel, showDrone ? screen / 27 : (width - s_panel.width) / 2, (height - s_panel.height) / 2 });
                }
                if (!pictures.empty()) done = draw(*d, queue, c, info->pImageIndices[0], pictures, *info);
            }
            if (c.failed) {
                logLine("The menu and the flight display can't be drawn, Vulkan refused");
            }
        }
    }
    if (done) {
        changed.waitSemaphoreCount = 1;
        changed.pWaitSemaphores = &done;
    }
    return d->QueuePresentKHR(queue, &changed);
}
}

void overlay::deviceCreated(VkInstance instance, VkPhysicalDevice gpu, VkDevice device, PFN_vkGetInstanceProcAddr getInstanceProc,
    PFN_vkGetDeviceProcAddr getDeviceProc, PFN_vkSetDeviceLoaderData setLoaderData) {
    auto d = std::make_shared<Device>();
    d->handle = device;
    d->gpu = gpu;
    d->setLoaderData = setLoaderData;
    d->surfaceCapabilities = reinterpret_cast<PFN_vkGetPhysicalDeviceSurfaceCapabilitiesKHR>(getInstanceProc(instance, "vkGetPhysicalDeviceSurfaceCapabilitiesKHR"));
    reinterpret_cast<PFN_vkGetPhysicalDeviceMemoryProperties>(getInstanceProc(instance, "vkGetPhysicalDeviceMemoryProperties"))(gpu, &d->memory);
#define LOAD(name) d->name = reinterpret_cast<PFN_vk##name>(getDeviceProc(device, "vk" #name));
    DEVICE_FUNCTIONS(LOAD)
#undef LOAD
    std::scoped_lock lock(s_mutex);
    s_devices[*reinterpret_cast<void**>(device)] = std::move(d);
}

void overlay::deviceDestroyed(VkDevice device) {
    std::scoped_lock lock(s_mutex);
    const auto it = s_devices.find(*reinterpret_cast<void**>(device));
    if (it != s_devices.end()) {
        for (auto& [handle, chain] : it->second->swapchains) destroyFrames(*it->second, chain);
        s_devices.erase(it);
    }
}

PFN_vkVoidFunction overlay::replacement(const char* name) {
#define REPLACE(function) if (std::strcmp(name, "vk" #function) == 0) return reinterpret_cast<PFN_vkVoidFunction>(function);
    REPLACE(QueuePresentKHR)
    REPLACE(CreateSwapchainKHR)
    REPLACE(DestroySwapchainKHR)
    REPLACE(GetDeviceQueue)
    REPLACE(GetDeviceQueue2)
#undef REPLACE
    return nullptr;
}
