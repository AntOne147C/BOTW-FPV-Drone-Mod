#include "overlay.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

#include "hooks.h"
#include "log.h"
#include "panel.h"
#include "profile.h"
#include "recorder.h"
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
    X(CmdBindDescriptorSets) X(CmdPushConstants) X(CmdSetViewport) X(CmdSetScissor) X(CmdDraw) \
    X(CmdDrawIndexed) X(CmdBlitImage) X(CmdCopyImageToBuffer) X(DeviceWaitIdle) X(CmdBeginRenderingKHR) X(CmdEndRenderingKHR)

constexpr uint32_t kMostPictures = 20; // drone and what Link wears, their shadow, sights, blocks of flight display, menu, video being recorded

struct Picture { // to show at this place, from the top left corner
    const Panel* panel;
    int32_t x, y;
    const Depths* depths = nullptr; // hidden by the world, see Placed
};

// What kDeepShader reads, see tools/make_shaders.py
struct DeepConstants {
    int32_t x, y, shown, unused = 0;
    float left, top, scaleX, scaleY;    // of the game's picture in the window, and to its depth picture
    float lastX, lastY, a, b;
    float middle, range, before, after;
    float sharp;
};

struct Texture {
    VkImage image = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkDescriptorSet set = VK_NULL_HANDLE;
    int width = 0, height = 0;
    uint64_t version = 0; // of the picture it has
};

// What the pictures of one frame need
struct Room {
    VkBuffer buffer = VK_NULL_HANDLE; // the pictures on their way to the textures
    VkDeviceMemory memory = VK_NULL_HANDLE;
    void* mapped = nullptr;
    VkDeviceSize size = 0;
    std::vector<Texture> textures;
    VkFence fence = VK_NULL_HANDLE;
};

struct Frame : Room { // one per swapchain image
    VkImageView view = VK_NULL_HANDLE;
    VkFramebuffer target = VK_NULL_HANDLE;
    VkCommandBuffer commands = VK_NULL_HANDLE;
    VkSemaphore done = VK_NULL_HANDLE;
};

// The window's picture turns colours into sRGB by itself: the textures must do the opposite when read.
bool isSrgb(VkFormat format) { return format == VK_FORMAT_B8G8R8A8_SRGB || format == VK_FORMAT_R8G8B8A8_SRGB; }
VkFormat textureFormat(VkFormat target) { return isSrgb(target) ? VK_FORMAT_B8G8R8A8_SRGB : VK_FORMAT_B8G8R8A8_UNORM; }

// Draws see-through pictures on others of one format
struct Pen {
    VkRenderPass pass = VK_NULL_HANDLE;
    VkDescriptorSetLayout setLayout = VK_NULL_HANDLE;
    VkDescriptorPool sets = VK_NULL_HANDLE;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    VkPipeline pipeline = VK_NULL_HANDLE, deepPipeline = VK_NULL_HANDLE;
};

struct Swapchain {
    VkExtent2D extent{};
    VkFormat format = VK_FORMAT_UNDEFINED;
    bool usable = false;
    bool readable = false; // can be copied to a video
    bool failed = false;
    std::vector<VkImage> images;
    uint32_t family = 0;
    VkCommandPool pool = VK_NULL_HANDLE;
    Pen pen;
    std::vector<Frame> frames;

    bool srgb() const { return isSrgb(format); }
};

// The depth pictures the game draws with, to find the one of the world: things in front of the drone hide it.
struct DepthPicture {
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkExtent2D extent{};
    uint32_t draws = 0; // since the last picture shown
    VkImageView ours = VK_NULL_HANDLE;
};
// The one of the world
struct WorldDepth {
    VkImage image = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkExtent2D extent{};
    float nearest = 1, farthest = 25000; // m
    float left = 0, top = 0, width = 0, height = 0; // where the game's picture is in the window
};
// Cemu does all its drawing, and shows it, from a single thread. Its pictures may come and go from another one.
struct DepthTracker {
    std::mutex mutex; // when both are needed, after s_mutex
    std::unordered_map<VkImage, DepthPicture> images;
    VkImage world = VK_NULL_HANDLE; // the one of the world, once it was found
    std::unordered_map<VkImageView, VkImage> views;
    std::unordered_map<VkFramebuffer, VkImage> targets;
    VkImage drawnOn = VK_NULL_HANDLE; // by the render pass being recorded
    uint32_t draws = 0;               // in it
};

// The game draws the world on its last picture at once, then its interface over it: texts, hearts, buttons, map. The drone
// goes in between, so that they pass in front of it as they do for Link. It is drawn among Cemu's own commands, which must
// not notice: what they had set is set again after.
struct GamePicture {
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkExtent2D extent{};
    VkImageView ours = VK_NULL_HANDLE;
    VkFramebuffer target = VK_NULL_HANDLE;
};
struct UnderInterface {
    static constexpr uint32_t kRooms = 4, kPictures = 8;
    enum class State { Free, Drawn, Sent }; // Drawn: in commands Cemu still has to send
    struct Slot : Room { State state = State::Free; };

    std::mutex mutex; // when both are needed, after s_mutex
    std::unordered_map<VkImage, GamePicture> images; // the ones shaped like the screen
    std::unordered_map<VkImageView, VkImage> views;
    std::unordered_map<VkFramebuffer, VkImage> targets;
    // All that follows is only for the thread that draws
    VkImage on = VK_NULL_HANDLE;       // drawn on now, if it is one of them
    VkImage last = VK_NULL_HANDLE;     // drawn on last
    VkImage shown = VK_NULL_HANDLE;    // the one the window showed
    uint32_t same = 0, draws = 0;      // pictures in a row it was that one, what was drawn on it since
    bool done = false;                 // nothing more to do before the next picture
    bool drawn = false, drone = false; // its part of this one is there, and the drone itself is seen
    VkSwapchainKHR window = VK_NULL_HANDLE;
    uint32_t otherWindow = 1000;       // pictures since another one was shown
    Pen pen;
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkFormat windowFormat = VK_FORMAT_UNDEFINED;
    VkFormat textures = VK_FORMAT_UNDEFINED;
    bool failed = false;
    Slot slots[kRooms];

    // What Cemu's commands have set
    template <class T, uint32_t kMost> struct Few { // they are set thousands of times per picture: nothing is allocated
        T values[kMost];
        uint32_t count = 0;
        void assign(const T* from, uint32_t many) {
            count = std::min(many, kMost); // Cemu never has as many
            std::copy(from, from + count, values);
        }
    };
    struct Sets { VkPipelineLayout layout; uint32_t first; Few<VkDescriptorSet, 8> sets; Few<uint32_t, 32> offsets; };
    struct Constants { VkPipelineLayout layout; VkShaderStageFlags stages; uint32_t offset; Few<uint8_t, 256> bytes; };
    VkCommandBuffer commands = VK_NULL_HANDLE;
    VkPipeline pipeline = VK_NULL_HANDLE;
    std::vector<Sets> sets;
    std::vector<Constants> constants;
    VkViewport viewport{};
    VkRect2D scissor{};
    bool hasViewport = false, hasScissor = false;
    // and the pass they are in
    bool dynamic = false;
    VkRenderPassBeginInfo pass{};
    VkRenderingInfo rendering{};
    std::vector<VkRenderingAttachmentInfo> colors;
    VkRenderingAttachmentInfo depth{}, stencil{};

    void use(VkCommandBuffer now) {
        if (now == commands) return;
        commands = now;
        forget();
    }
    void forget() {
        pipeline = VK_NULL_HANDLE;
        sets.clear();
        constants.clear();
        hasViewport = hasScissor = false;
    }
};

// A picture on its way to the video
struct Shot {
    Texture picture;
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    void* mapped = nullptr;
    VkFence fence = VK_NULL_HANDLE;
    std::atomic<bool> busy = false; // until the recorder is done with it
};
struct Film {
    std::array<Shot, 6> shots;
    int width = 0, height = 0;
    long long last = 0; // time of the last picture taken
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
    DepthTracker depth;
    UnderInterface under;
    Film film;
};
Recorder& s_recorder = *new Recorder; // finished with the device, never destroyed: its thread may still use it
bool s_wasReady = false;

std::mutex s_mutex;
std::map<void*, std::shared_ptr<Device>> s_devices;
std::vector<Menu::Line> s_lines;
Panel s_panel, s_map; // the menu, and its page of the buttons and keys
uint64_t s_mapLook = 0;
int s_paintedFor = 0;
HudPainter& s_hud = *new HudPainter; // never destroyed: its thread uses it

std::shared_ptr<Device> find(const void* handle) {
    std::scoped_lock lock(s_mutex);
    const auto it = s_devices.find(*static_cast<void* const*>(handle));
    return it != s_devices.end() ? it->second : nullptr;
}

// The same, for functions called thousands of times per picture.
Device& quickFind(const void* handle) {
    static thread_local void* key = nullptr;
    static thread_local std::shared_ptr<Device> device;
    if (key != *static_cast<void* const*>(handle)) {
        device = find(handle);
        key = *static_cast<void* const*>(handle);
    }
    return *device;
}

void destroyTexture(Device& d, Texture& t) {
    if (t.view) d.DestroyImageView(d.handle, t.view, nullptr);
    if (t.image) d.DestroyImage(d.handle, t.image, nullptr);
    if (t.memory) d.FreeMemory(d.handle, t.memory, nullptr);
    t = { .set = t.set };
}

void destroyRoom(Device& d, Room& room) {
    if (room.fence) d.DestroyFence(d.handle, room.fence, nullptr);
    if (room.buffer) d.DestroyBuffer(d.handle, room.buffer, nullptr);
    if (room.memory) d.FreeMemory(d.handle, room.memory, nullptr);
    for (Texture& t : room.textures) destroyTexture(d, t);
    room = {};
}

void destroyPen(Device& d, Pen& pen) {
    if (pen.pipeline) d.DestroyPipeline(d.handle, pen.pipeline, nullptr);
    if (pen.deepPipeline) d.DestroyPipeline(d.handle, pen.deepPipeline, nullptr);
    if (pen.layout) d.DestroyPipelineLayout(d.handle, pen.layout, nullptr);
    if (pen.sets) d.DestroyDescriptorPool(d.handle, pen.sets, nullptr);
    if (pen.setLayout) d.DestroyDescriptorSetLayout(d.handle, pen.setLayout, nullptr);
    if (pen.pass) d.DestroyRenderPass(d.handle, pen.pass, nullptr);
    pen = {};
}

void destroyFrames(Device& d, Swapchain& chain) {
    for (Frame& f : chain.frames) {
        if (f.fence) d.WaitForFences(d.handle, 1, &f.fence, VK_TRUE, 1000000000);
        destroyRoom(d, f);
        if (f.done) d.DestroySemaphore(d.handle, f.done, nullptr);
        if (f.target) d.DestroyFramebuffer(d.handle, f.target, nullptr);
        if (f.view) d.DestroyImageView(d.handle, f.view, nullptr);
    }
    chain.frames.clear();
    destroyPen(d, chain.pen);
    if (chain.pool) d.DestroyCommandPool(d.handle, chain.pool, nullptr);
    chain.pool = VK_NULL_HANDLE;
}

// `between`: the layout of what is drawn on, before and after. `rooms` have so many `pictures` each.
bool createPen(Device& d, Pen& pen, VkFormat format, VkImageLayout between, uint32_t rooms, uint32_t pictures) {
    VkAttachmentDescription screen{};
    screen.format = format;
    screen.samples = VK_SAMPLE_COUNT_1_BIT;
    screen.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
    screen.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    screen.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    screen.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    screen.initialLayout = screen.finalLayout = between;
    const VkAttachmentReference reference{ 0, between == VK_IMAGE_LAYOUT_GENERAL ? between : VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL };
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
    if (d.CreateRenderPass(d.handle, &pass, nullptr, &pen.pass) != VK_SUCCESS) return false;

    const VkDescriptorSetLayoutBinding bindings[] = { { 0, VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr },
        { 1, VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr } }; // the picture, the depth of the world
    VkDescriptorSetLayoutCreateInfo setLayout{ VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO };
    setLayout.bindingCount = 2;
    setLayout.pBindings = bindings;
    const VkDescriptorPoolSize room{ VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, rooms * pictures * 2 };
    VkDescriptorPoolCreateInfo sets{ VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO };
    sets.maxSets = rooms * pictures;
    sets.poolSizeCount = 1;
    sets.pPoolSizes = &room;
    const VkPushConstantRange constants{ VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(DeepConstants) };
    VkPipelineLayoutCreateInfo layout{ VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO };
    layout.setLayoutCount = 1;
    layout.pSetLayouts = &pen.setLayout;
    layout.pushConstantRangeCount = 1;
    layout.pPushConstantRanges = &constants;
    if (d.CreateDescriptorSetLayout(d.handle, &setLayout, nullptr, &pen.setLayout) != VK_SUCCESS
        || d.CreateDescriptorPool(d.handle, &sets, nullptr, &pen.sets) != VK_SUCCESS
        || d.CreatePipelineLayout(d.handle, &layout, nullptr, &pen.layout) != VK_SUCCESS) return false;

    VkPipelineShaderStageCreateInfo stages[3]{};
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
        && stage(1, VK_SHADER_STAGE_FRAGMENT_BIT, kFragmentShader, sizeof kFragmentShader)
        && stage(2, VK_SHADER_STAGE_FRAGMENT_BIT, kDeepShader, sizeof kDeepShader);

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
    // The last two are Cemu's: not used here, but a pipeline that fixed them would undo what it had set
    const VkDynamicState changing[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR, VK_DYNAMIC_STATE_BLEND_CONSTANTS, VK_DYNAMIC_STATE_DEPTH_BIAS };
    VkPipelineDynamicStateCreateInfo dynamic{ VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO };
    dynamic.dynamicStateCount = 4;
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
    pipeline.layout = pen.layout;
    pipeline.renderPass = pen.pass;
    ready = ready && d.CreateGraphicsPipelines(d.handle, VK_NULL_HANDLE, 1, &pipeline, nullptr, &pen.pipeline) == VK_SUCCESS;
    const VkPipelineShaderStageCreateInfo deepStages[] = { stages[0], stages[2] };
    pipeline.pStages = deepStages;
    ready = ready && d.CreateGraphicsPipelines(d.handle, VK_NULL_HANDLE, 1, &pipeline, nullptr, &pen.deepPipeline) == VK_SUCCESS;
    for (const auto& s : stages) {
        if (s.module) d.DestroyShaderModule(d.handle, s.module, nullptr);
    }
    return ready;
}

bool createView(Device& d, VkImage image, VkFormat format, VkImageView& view, VkImageAspectFlags aspect = VK_IMAGE_ASPECT_COLOR_BIT) {
    VkImageViewCreateInfo info{ VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO };
    info.image = image;
    info.viewType = VK_IMAGE_VIEW_TYPE_2D;
    info.format = format;
    info.subresourceRange = { aspect, 0, 1, 0, 1 };
    return d.CreateImageView(d.handle, &info, nullptr, &view) == VK_SUCCESS;
}

bool createRoom(Device& d, const Pen& pen, Room& room, uint32_t pictures) {
    VkFenceCreateInfo fence{ VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
    fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
    if (d.CreateFence(d.handle, &fence, nullptr, &room.fence) != VK_SUCCESS) return false;
    room.textures.resize(pictures);
    for (Texture& t : room.textures) {
        VkDescriptorSetAllocateInfo set{ VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO };
        set.descriptorPool = pen.sets;
        set.descriptorSetCount = 1;
        set.pSetLayouts = &pen.setLayout;
        if (d.AllocateDescriptorSets(d.handle, &set, &t.set) != VK_SUCCESS) return false;
    }
    return true;
}

bool createTarget(Device& d, const Pen& pen, VkImageView view, VkExtent2D extent, VkFramebuffer& out) {
    VkFramebufferCreateInfo target{ VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO };
    target.renderPass = pen.pass;
    target.attachmentCount = 1;
    target.pAttachments = &view;
    target.width = extent.width;
    target.height = extent.height;
    target.layers = 1;
    return d.CreateFramebuffer(d.handle, &target, nullptr, &out) == VK_SUCCESS;
}

bool createFrames(Device& d, VkSwapchainKHR handle, Swapchain& chain, uint32_t family) {
    uint32_t count = 0;
    if (d.GetSwapchainImagesKHR(d.handle, handle, &count, nullptr) != VK_SUCCESS || count == 0) return false;
    std::vector<VkImage> images(count);
    if (d.GetSwapchainImagesKHR(d.handle, handle, &count, images.data()) != VK_SUCCESS) return false;
    if (!createPen(d, chain.pen, chain.format, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, count, kMostPictures)) return false;
    chain.images = images;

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
        const VkSemaphoreCreateInfo semaphore{ VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO };
        if (d.AllocateCommandBuffers(d.handle, &allocate, &f.commands) != VK_SUCCESS
            || d.setLoaderData(d.handle, f.commands) != VK_SUCCESS // the loader doesn't know objects made by layers
            || !createRoom(d, chain.pen, f, kMostPictures)
            || d.CreateSemaphore(d.handle, &semaphore, nullptr, &f.done) != VK_SUCCESS
            || !createView(d, images[i], chain.format, f.view)
            || !createTarget(d, chain.pen, f.view, chain.extent, f.target)) {
            return false;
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

bool reserve(Device& d, Room& f, VkDeviceSize size) {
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

void destroyFilm(Device& d) {
    for (Shot& s : d.film.shots) {
        destroyTexture(d, s.picture);
        if (s.buffer) d.DestroyBuffer(d.handle, s.buffer, nullptr);
        if (s.memory) d.FreeMemory(d.handle, s.memory, nullptr);
        if (s.fence) d.DestroyFence(d.handle, s.fence, nullptr);
        s.buffer = VK_NULL_HANDLE;
        s.memory = VK_NULL_HANDLE;
        s.fence = VK_NULL_HANDLE;
        s.mapped = nullptr;
        s.busy = false;
    }
    d.film.width = d.film.height = 0;
}

// Only while nothing is being recorded.
bool createFilm(Device& d, VkFormat format, int width, int height) {
    if (d.film.width == width && d.film.height == height) return true;
    d.DeviceWaitIdle(d.handle);
    destroyFilm(d);
    for (Shot& s : d.film.shots) {
        VkImageCreateInfo image{ VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO };
        image.imageType = VK_IMAGE_TYPE_2D;
        image.format = format;
        image.extent = { static_cast<uint32_t>(width), static_cast<uint32_t>(height), 1 };
        image.mipLevels = image.arrayLayers = 1;
        image.samples = VK_SAMPLE_COUNT_1_BIT;
        image.usage = VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        VkMemoryRequirements needs;
        if (d.CreateImage(d.handle, &image, nullptr, &s.picture.image) != VK_SUCCESS) return false;
        d.GetImageMemoryRequirements(d.handle, s.picture.image, &needs);
        s.picture.memory = allocateMemory(d, needs, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (!s.picture.memory || d.BindImageMemory(d.handle, s.picture.image, s.picture.memory, 0) != VK_SUCCESS) return false;
        VkBufferCreateInfo buffer{ VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO };
        buffer.size = static_cast<VkDeviceSize>(width) * height * 4;
        buffer.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        if (d.CreateBuffer(d.handle, &buffer, nullptr, &s.buffer) != VK_SUCCESS) return false;
        d.GetBufferMemoryRequirements(d.handle, s.buffer, &needs);
        constexpr VkMemoryPropertyFlags kSeen = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
        s.memory = allocateMemory(d, needs, kSeen | VK_MEMORY_PROPERTY_HOST_CACHED_BIT); // much faster to read
        if (!s.memory) s.memory = allocateMemory(d, needs, kSeen);
        const VkFenceCreateInfo fence{ VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
        if (!s.memory || d.BindBufferMemory(d.handle, s.buffer, s.memory, 0) != VK_SUCCESS
            || d.MapMemory(d.handle, s.memory, 0, VK_WHOLE_SIZE, 0, &s.mapped) != VK_SUCCESS
            || d.CreateFence(d.handle, &fence, nullptr, &s.fence) != VK_SUCCESS) return false;
    }
    d.film.width = width;
    d.film.height = height;
    return true;
}

// The game's part of the window, 16:9
VkRect2D gameArea(const Swapchain& chain) {
    const uint32_t height = std::min(chain.extent.height, chain.extent.width * 9 / 16), width = height * 16 / 9;
    return { { static_cast<int32_t>(chain.extent.width - width) / 2, static_cast<int32_t>(chain.extent.height - height) / 2 }, { width, height } };
}

Filmed s_filmed = Filmed::Everything; // in the video being made

// Starts and stops the video. Returns where to put the picture of this frame, null = nowhere.
Shot* pollFilm(Device& d, Swapchain& chain) {
    using Wish = RadioActions::Wish;
    const Wish wish = takeRecordWish();
    const bool running = s_recorder.busy();
    if (!running) filming(false);
    if (running && (wish == Wish::Swap || wish == Wish::Off)) {
        s_recorder.stop();
        filming(false);
    } else if (!running && (wish == Wish::Swap || wish == Wish::On)) {
        const VkRect2D area = gameArea(chain);
        const int width = static_cast<int>(std::min(1920u, area.extent.width)) / 32 * 32, height = width / 32 * 18; // both even
        const std::wstring path = newVideoFile();
        s_recorder.finish();
        if (!chain.readable || width < 320 || path.empty()
            || !createFilm(d, chain.srgb() ? VK_FORMAT_B8G8R8A8_SRGB : VK_FORMAT_B8G8R8A8_UNORM, width, height)) {
            recordingEnded(path, !chain.readable ? "the window can't be copied" : path.empty() ? "no Videos folder" : "no room on the graphics card");
            return nullptr;
        }
        s_recorder.start(path, width, height, [path](const std::string& error) { recordingEnded(path, error); });
        s_filmed = filming(true);
    }
    if (const bool ready = s_recorder.ready(); ready != s_wasReady) {
        s_wasReady = ready;
        if (ready) {
            recordingStarted();
            logLine("Video of %dx%d, %s", s_recorder.width(), s_recorder.height(), s_recorder.sound() ? "with sound" : "without sound");
        }
    }
    const long long now = Recorder::now();
    if (!s_recorder.ready() || now - d.film.last < 120000) return nullptr; // 60 per second are enough
    for (Shot& s : d.film.shots) {
        if (!s.busy) {
            d.film.last = now;
            return &s;
        }
    }
    return nullptr; // the encoder is late
}

// Copies the game's part of the window for the video.
void copyShot(Device& d, VkCommandBuffer commands, const Swapchain& chain, VkImage window, const Shot& shot) {
    const auto change = [&](VkImage image, VkImageLayout from, VkImageLayout to, VkAccessFlags before, VkAccessFlags after, VkPipelineStageFlags since, VkPipelineStageFlags until) {
        VkImageMemoryBarrier barrier{ VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER };
        barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.image = image;
        barrier.subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 };
        barrier.oldLayout = from;
        barrier.newLayout = to;
        barrier.srcAccessMask = before;
        barrier.dstAccessMask = after;
        d.CmdPipelineBarrier(commands, since, until, 0, 0, nullptr, 0, nullptr, 1, &barrier);
    };
    constexpr VkPipelineStageFlags kCopy = VK_PIPELINE_STAGE_TRANSFER_BIT;
    change(window, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, kCopy);
    change(shot.picture.image, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 0, VK_ACCESS_TRANSFER_WRITE_BIT, kCopy, kCopy);
    const VkRect2D area = gameArea(chain);
    VkImageBlit blit{};
    blit.srcSubresource = blit.dstSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 };
    blit.srcOffsets[0] = { area.offset.x, area.offset.y, 0 };
    blit.srcOffsets[1] = { area.offset.x + static_cast<int32_t>(area.extent.width), area.offset.y + static_cast<int32_t>(area.extent.height), 1 };
    blit.dstOffsets[1] = { d.film.width, d.film.height, 1 };
    d.CmdBlitImage(commands, window, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, shot.picture.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &blit, VK_FILTER_LINEAR);
    change(window, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_ACCESS_TRANSFER_READ_BIT, 0, kCopy, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT);
    change(shot.picture.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT, kCopy, kCopy);
    VkBufferImageCopy copy{};
    copy.imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 };
    copy.imageExtent = { static_cast<uint32_t>(d.film.width), static_cast<uint32_t>(d.film.height), 1 };
    d.CmdCopyImageToBuffer(commands, shot.picture.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, shot.buffer, 1, &copy);
    VkBufferMemoryBarrier read{ VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER };
    read.srcQueueFamilyIndex = read.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    read.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    read.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    read.buffer = shot.buffer;
    read.size = VK_WHOLE_SIZE;
    d.CmdPipelineBarrier(commands, kCopy, VK_PIPELINE_STAGE_HOST_BIT, 0, 0, nullptr, 1, &read, 0, nullptr);
}

// Submits the drawing. The first `filmed` pictures are also in the video, taken in `shot` if there is one. The window's picture is then ready when the returned semaphore is signaled; null = nothing was submitted.
// Cemu keeps its pictures in the general layout. Its next commands wait for ours to be done with them.
void takeGamePicture(Device& d, VkCommandBuffer commands, VkImage image, VkImageAspectFlags kind, VkPipelineStageFlags since, VkAccessFlags before, VkPipelineStageFlags until, VkAccessFlags after) {
    VkImageMemoryBarrier barrier{ VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER };
    barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.image = image;
    barrier.subresourceRange = { kind, 0, 1, 0, 1 };
    barrier.oldLayout = barrier.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    barrier.srcAccessMask = before;
    barrier.dstAccessMask = after;
    d.CmdPipelineBarrier(commands, since, until, 0, 0, nullptr, 0, nullptr, 1, &barrier);
}
void takeDepth(Device& d, VkCommandBuffer commands, const WorldDepth& world, bool take) {
    if (!world.view) return;
    constexpr VkPipelineStageFlags kStages = VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    if (take) takeGamePicture(d, commands, world.image, VK_IMAGE_ASPECT_DEPTH_BIT, kStages, VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, VK_ACCESS_SHADER_READ_BIT);
    else takeGamePicture(d, commands, world.image, VK_IMAGE_ASPECT_DEPTH_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, VK_ACCESS_SHADER_READ_BIT, kStages, VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
}

// Sends the pictures to the graphics card. Only once the room's fence is signaled.
bool upload(Device& d, VkCommandBuffer commands, Room& f, VkFormat format, const std::vector<Picture>& pictures) {
    VkDeviceSize size = 0;
    for (const Picture& p : pictures) size += p.panel->pixels.size() * 4;
    if (!reserve(d, f, size)) return false;
    VkDeviceSize offset = 0;
    for (size_t i = 0; i < pictures.size(); ++i) {
        const Panel& panel = *pictures[i].panel;
        Texture& t = f.textures[i];
        if (!resizeTexture(d, t, format, panel.width, panel.height)) return false;
        if (panel.version != 0 && t.version == panel.version) continue; // it is there already
        t.version = panel.version;
        std::memcpy(static_cast<uint8_t*>(f.mapped) + offset, panel.pixels.data(), panel.pixels.size() * 4);
        VkImageMemoryBarrier barrier{ VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER };
        barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.image = t.image;
        barrier.subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 };
        barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        d.CmdPipelineBarrier(commands, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &barrier);
        VkBufferImageCopy copy{};
        copy.bufferOffset = offset;
        copy.imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 };
        copy.imageExtent = { static_cast<uint32_t>(panel.width), static_cast<uint32_t>(panel.height), 1 };
        d.CmdCopyBufferToImage(commands, f.buffer, t.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
        barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        d.CmdPipelineBarrier(commands, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1, &barrier);
        offset += panel.pixels.size() * 4;
    }
    return true;
}

void show(Device& d, VkCommandBuffer commands, const Pen& pen, VkFramebuffer target, VkExtent2D extent, const Room& f, const std::vector<Picture>& pictures, size_t first, size_t end, const WorldDepth& world) {
    if (first == end) return;
    VkRenderPassBeginInfo pass{ VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO };
    pass.renderPass = pen.pass;
    pass.framebuffer = target;
    pass.renderArea.extent = extent;
    d.CmdBeginRenderPass(commands, &pass, VK_SUBPASS_CONTENTS_INLINE);
    const VkViewport viewport{ 0, 0, static_cast<float>(extent.width), static_cast<float>(extent.height), 0, 1 };
    d.CmdSetViewport(commands, 0, 1, &viewport);
    for (size_t i = first; i < end; ++i) {
        const Picture& p = pictures[i];
        const int32_t left = std::max(0, p.x), top = std::max(0, p.y);
        const int32_t shown = p.depths ? p.panel->width / 2 : p.panel->width;
        const int32_t right = std::min<int32_t>(p.x + shown, extent.width), bottom = std::min<int32_t>(p.y + p.panel->height, extent.height);
        if (right <= left || bottom <= top) continue;
        const VkRect2D area{ { left, top }, { static_cast<uint32_t>(right - left), static_cast<uint32_t>(bottom - top) } };
        const bool deep = p.depths && world.view;
        DeepConstants constants{ p.x, p.y, shown };
        if (deep) {
            constants.left = world.left;
            constants.top = world.top;
            constants.scaleX = world.extent.width / world.width;
            constants.scaleY = world.extent.height / world.height;
            constants.lastX = world.extent.width - 1.0f;
            constants.lastY = world.extent.height - 1.0f;
            constants.b = world.farthest / (world.farthest - world.nearest);
            constants.a = constants.b * world.nearest;
            constants.middle = p.depths->middle;
            constants.range = p.depths->range;
            constants.before = p.depths->before;
            constants.after = p.depths->after;
            constants.sharp = p.depths->sharp;
            const VkDescriptorImageInfo source{ VK_NULL_HANDLE, world.view, VK_IMAGE_LAYOUT_GENERAL };
            VkWriteDescriptorSet write{ VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET };
            write.dstSet = f.textures[i].set;
            write.dstBinding = 1;
            write.descriptorCount = 1;
            write.descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
            write.pImageInfo = &source;
            d.UpdateDescriptorSets(d.handle, 1, &write, 0, nullptr);
        }
        d.CmdBindPipeline(commands, VK_PIPELINE_BIND_POINT_GRAPHICS, deep ? pen.deepPipeline : pen.pipeline);
        d.CmdSetScissor(commands, 0, 1, &area);
        d.CmdBindDescriptorSets(commands, VK_PIPELINE_BIND_POINT_GRAPHICS, pen.layout, 0, 1, &f.textures[i].set, 0, nullptr);
        d.CmdPushConstants(commands, pen.layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof constants, &constants);
        d.CmdDraw(commands, 3, 1, 0, 0);
    }
    d.CmdEndRenderPass(commands);
}

VkSemaphore draw(Device& d, VkQueue queue, Swapchain& chain, uint32_t imageIndex, const std::vector<Picture>& pictures, size_t filmed, Shot* shot,
    const WorldDepth& world, const VkPresentInfoKHR& present) {
    TIMED("  draw");
    Frame& f = chain.frames[imageIndex];
    if (d.WaitForFences(d.handle, 1, &f.fence, VK_TRUE, 1000000000) != VK_SUCCESS) return VK_NULL_HANDLE;
    VkCommandBufferBeginInfo begin{ VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO };
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    if (d.BeginCommandBuffer(f.commands, &begin) != VK_SUCCESS) return VK_NULL_HANDLE;
    takeDepth(d, f.commands, world, true);
    if (!upload(d, f.commands, f, textureFormat(chain.format), pictures)) {
        chain.failed = true;
        return VK_NULL_HANDLE;
    }
    show(d, f.commands, chain.pen, f.target, chain.extent, f, pictures, 0, filmed, world);
    if (shot) copyShot(d, f.commands, chain, chain.images[imageIndex], *shot);
    show(d, f.commands, chain.pen, f.target, chain.extent, f, pictures, filmed, pictures.size(), world);
    takeDepth(d, f.commands, world, false);
    if (d.EndCommandBuffer(f.commands) != VK_SUCCESS) return VK_NULL_HANDLE;

    const std::vector<VkPipelineStageFlags> stages(present.waitSemaphoreCount, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT);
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
    if (shot) {
        d.ResetFences(d.handle, 1, &shot->fence);
        if (d.QueueSubmit(queue, 0, nullptr, shot->fence) == VK_SUCCESS) { // signaled after everything before it
            shot->busy = true;
            s_recorder.add({ static_cast<const uint8_t*>(shot->mapped), d.film.last,
                [&d, shot] { return d.WaitForFences(d.handle, 1, &shot->fence, VK_TRUE, 1000000000) == VK_SUCCESS; }, &shot->busy });
        }
    }
    return f.done;
}

bool hasDepth(VkFormat format) {
    return format == VK_FORMAT_D16_UNORM || format == VK_FORMAT_D32_SFLOAT || format == VK_FORMAT_X8_D24_UNORM_PACK32
        || format == VK_FORMAT_D24_UNORM_S8_UINT || format == VK_FORMAT_D32_SFLOAT_S8_UINT || format == VK_FORMAT_D16_UNORM_S8_UINT;
}

VKAPI_ATTR VkResult VKAPI_CALL CreateImage(VkDevice device, const VkImageCreateInfo* info, const VkAllocationCallbacks* allocator, VkImage* image) {
    Device& d = quickFind(device);
    VkImageCreateInfo changed = *info;
    const bool depth = hasDepth(info->format) && (info->usage & VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT) && info->samples == VK_SAMPLE_COUNT_1_BIT;
    if (depth) changed.usage |= VK_IMAGE_USAGE_SAMPLED_BIT;
    const VkResult result = d.CreateImage(device, &changed, allocator, image);
    if (depth && result == VK_SUCCESS) {
        std::scoped_lock lock(d.depth.mutex);
        d.depth.images[*image] = { info->format, { info->extent.width, info->extent.height } };
    }
    if (result == VK_SUCCESS && (info->usage & VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT) && info->samples == VK_SAMPLE_COUNT_1_BIT && info->imageType == VK_IMAGE_TYPE_2D
        && info->arrayLayers == 1 && info->extent.width >= 640 && std::fabs(static_cast<float>(info->extent.width) / static_cast<float>(info->extent.height) - 16.0f / 9) < 0.02f) {
        std::scoped_lock lock(d.under.mutex);
        d.under.images[*image] = { VK_FORMAT_UNDEFINED, { info->extent.width, info->extent.height } };
    }
    return result;
}

VKAPI_ATTR void VKAPI_CALL DestroyImage(VkDevice device, VkImage image, const VkAllocationCallbacks* allocator) {
    Device& d = quickFind(device);
    VkImageView ours = VK_NULL_HANDLE;
    {
        std::scoped_lock lock(d.depth.mutex);
        if (const auto it = d.depth.images.find(image); it != d.depth.images.end()) {
            ours = it->second.ours;
            d.depth.images.erase(it);
        }
        if (d.depth.drawnOn == image) d.depth.drawnOn = VK_NULL_HANDLE;
        if (d.depth.world == image) d.depth.world = VK_NULL_HANDLE;
    }
    GamePicture picture;
    {
        std::scoped_lock lock(d.under.mutex);
        if (const auto it = d.under.images.find(image); it != d.under.images.end()) {
            picture = it->second;
            d.under.images.erase(it);
        }
    }
    if (ours || picture.ours) d.DeviceWaitIdle(device); // may still be read
    if (ours) d.DestroyImageView(device, ours, nullptr);
    if (picture.target) d.DestroyFramebuffer(device, picture.target, nullptr);
    if (picture.ours) d.DestroyImageView(device, picture.ours, nullptr);
    d.DestroyImage(device, image, allocator);
}

VKAPI_ATTR VkResult VKAPI_CALL CreateImageView(VkDevice device, const VkImageViewCreateInfo* info, const VkAllocationCallbacks* allocator, VkImageView* view) {
    Device& d = quickFind(device);
    const VkResult result = d.CreateImageView(device, info, allocator, view);
    if (result == VK_SUCCESS) {
        std::scoped_lock lock(d.depth.mutex);
        if (d.depth.images.contains(info->image)) d.depth.views[*view] = info->image;
    }
    if (result == VK_SUCCESS) {
        std::scoped_lock lock(d.under.mutex);
        if (const auto picture = d.under.images.find(info->image); picture != d.under.images.end() && info->subresourceRange.baseMipLevel == 0) {
            d.under.views[*view] = info->image;
            if (picture->second.format == VK_FORMAT_UNDEFINED) picture->second.format = info->format;
        }
    }
    return result;
}

VKAPI_ATTR void VKAPI_CALL DestroyImageView(VkDevice device, VkImageView view, const VkAllocationCallbacks* allocator) {
    Device& d = quickFind(device);
    {
        std::scoped_lock lock(d.depth.mutex);
        d.depth.views.erase(view);
    }
    {
        std::scoped_lock lock(d.under.mutex);
        d.under.views.erase(view);
    }
    d.DestroyImageView(device, view, allocator);
}

VKAPI_ATTR VkResult VKAPI_CALL CreateFramebuffer(VkDevice device, const VkFramebufferCreateInfo* info, const VkAllocationCallbacks* allocator, VkFramebuffer* target) {
    Device& d = quickFind(device);
    const VkResult result = d.CreateFramebuffer(device, info, allocator, target);
    if (result == VK_SUCCESS && !(info->flags & VK_FRAMEBUFFER_CREATE_IMAGELESS_BIT)) {
        std::scoped_lock lock(d.depth.mutex);
        for (uint32_t i = 0; i < info->attachmentCount; ++i) {
            if (const auto view = d.depth.views.find(info->pAttachments[i]); view != d.depth.views.end()) d.depth.targets[*target] = view->second;
        }
    }
    if (result == VK_SUCCESS && !(info->flags & VK_FRAMEBUFFER_CREATE_IMAGELESS_BIT) && info->attachmentCount == 1) {
        std::scoped_lock lock(d.under.mutex);
        if (const auto view = d.under.views.find(info->pAttachments[0]); view != d.under.views.end()) d.under.targets[*target] = view->second;
    }
    return result;
}

VKAPI_ATTR void VKAPI_CALL DestroyFramebuffer(VkDevice device, VkFramebuffer target, const VkAllocationCallbacks* allocator) {
    Device& d = quickFind(device);
    {
        std::scoped_lock lock(d.depth.mutex);
        d.depth.targets.erase(target);
    }
    {
        std::scoped_lock lock(d.under.mutex);
        d.under.targets.erase(target);
    }
    d.DestroyFramebuffer(device, target, allocator);
}

// Cemu draws with render passes, or without when the driver allows it.
VKAPI_ATTR void VKAPI_CALL CmdBeginRenderPass(VkCommandBuffer commands, const VkRenderPassBeginInfo* info, VkSubpassContents contents) {
    Device& d = quickFind(commands);
    {
        std::scoped_lock lock(d.depth.mutex);
        const auto target = d.depth.targets.find(info->framebuffer);
        d.depth.drawnOn = target != d.depth.targets.end() ? target->second : VK_NULL_HANDLE;
        d.depth.draws = 0;
    }
    UnderInterface& under = d.under;
    under.use(commands);
    {
        std::scoped_lock lock(under.mutex);
        const auto target = under.targets.find(info->framebuffer);
        under.on = target != under.targets.end() ? target->second : VK_NULL_HANDLE;
    }
    if (under.on) {
        under.dynamic = false;
        under.pass = *info;
        under.pass.pNext = nullptr;
        under.pass.clearValueCount = 0;
        under.pass.pClearValues = nullptr;
    }
    d.CmdBeginRenderPass(commands, info, contents);
}

VKAPI_ATTR void VKAPI_CALL CmdBeginRenderingKHR(VkCommandBuffer commands, const VkRenderingInfo* info) {
    Device& d = quickFind(commands);
    {
        std::scoped_lock lock(d.depth.mutex);
        const auto view = info->pDepthAttachment ? d.depth.views.find(info->pDepthAttachment->imageView) : d.depth.views.end();
        d.depth.drawnOn = view != d.depth.views.end() ? view->second : VK_NULL_HANDLE;
        d.depth.draws = 0;
    }
    UnderInterface& under = d.under;
    under.use(commands);
    {
        std::scoped_lock lock(under.mutex);
        const auto view = info->colorAttachmentCount == 1 ? under.views.find(info->pColorAttachments[0].imageView) : under.views.end();
        under.on = view != under.views.end() ? view->second : VK_NULL_HANDLE;
    }
    if (under.on) {
        under.dynamic = true;
        under.rendering = *info;
        under.rendering.pNext = nullptr;
        const auto keep = [](VkRenderingAttachmentInfo attachment) { // it goes on with what is there
            attachment.pNext = nullptr;
            attachment.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
            return attachment;
        };
        under.colors.assign(1, keep(info->pColorAttachments[0]));
        under.rendering.pColorAttachments = under.colors.data();
        if (info->pDepthAttachment) under.depth = keep(*info->pDepthAttachment), under.rendering.pDepthAttachment = &under.depth;
        if (info->pStencilAttachment) under.stencil = keep(*info->pStencilAttachment), under.rendering.pStencilAttachment = &under.stencil;
    }
    d.CmdBeginRenderingKHR(commands, info);
}

void countDraws(DepthTracker& depth) {
    if (depth.draws == 0) return;
    std::scoped_lock lock(depth.mutex);
    if (const auto image = depth.images.find(depth.drawnOn); image != depth.images.end()) image->second.draws += depth.draws;
    depth.draws = 0;
}

VKAPI_ATTR void VKAPI_CALL CmdEndRenderPass(VkCommandBuffer commands) {
    Device& d = quickFind(commands);
    countDraws(d.depth);
    d.CmdEndRenderPass(commands);
}

VKAPI_ATTR void VKAPI_CALL CmdEndRenderingKHR(VkCommandBuffer commands) {
    Device& d = quickFind(commands);
    countDraws(d.depth);
    d.CmdEndRenderingKHR(commands);
}

DrawnAhead& s_ahead = *new DrawnAhead; // never destroyed: its thread uses it

// What is around the drone: its shadow, itself, its beams. `across` and `screen`: the size of the game's picture, which is
// at `left`, `top` on what is drawn on.
void addWorld(std::vector<Placed>& out, const DroneView& view, bool showDrone, const std::vector<BeamView>& beams, int left, int top, int across, int screen, WorldDepth& world) {
    world.left = static_cast<float>(left);
    world.top = static_cast<float>(top);
    world.width = static_cast<float>(across);
    world.height = static_cast<float>(screen);
    const auto add = [&](Placed block) {
        if (block.panel.pixels.empty()) return;
        block.x += left;
        block.y += top;
        out.push_back(std::move(block));
    };
    if (showDrone) {
        add(drawDroneShadow(view, across, screen));
        add(s_ahead.take(view, across, screen));
    }
    for (const BeamView& beam : beams) add(drawBeam(view, beam, across, screen));
}
Picture pictureOf(const Placed& placed) { return { &placed.panel, placed.x, placed.y, placed.deep ? &placed.depths : nullptr }; }

WorldDepth worldDepth(Device& d);

bool canBeDrawnOn(VkFormat format) {
    return format == VK_FORMAT_R8G8B8A8_UNORM || format == VK_FORMAT_B8G8R8A8_UNORM || format == VK_FORMAT_A2B10G10R10_UNORM_PACK32 || format == VK_FORMAT_A2R10G10B10_UNORM_PACK32 || isSrgb(format);
}

// Draws the drone on the game's last picture, where Cemu is about to draw the interface.
void drawUnder(Device& d, VkCommandBuffer commands) {
    TIMED("drawUnder");
    UnderInterface& under = d.under;
    under.done = true; // whatever happens, only once
    if (under.failed) return;
    GamePicture picture;
    {
        std::scoped_lock lock(under.mutex);
        const auto it = under.images.find(under.on);
        if (it == under.images.end()) return;
        picture = it->second;
    }
    if (!canBeDrawnOn(picture.format)) return;
    UnderInterface::Slot* slot = nullptr;
    for (auto& s : under.slots) {
        if (s.state == UnderInterface::State::Sent && d.WaitForFences(d.handle, 1, &s.fence, VK_TRUE, 0) == VK_SUCCESS) s.state = UnderInterface::State::Free;
        if (s.state == UnderInterface::State::Free) slot = &s;
    }
    if (slot == nullptr) return;
    // When the window turns colours into sRGB, the game's picture has them before that
    const VkFormat textures = textureFormat(isSrgb(picture.format) ? picture.format : under.windowFormat);
    if (under.format != picture.format || under.textures != textures) { // nothing is being drawn with the last one any more
        d.DeviceWaitIdle(d.handle);
        for (auto& s : under.slots) {
            if (s.state == UnderInterface::State::Drawn) return;
            destroyRoom(d, s);
            s.state = UnderInterface::State::Free;
        }
        destroyPen(d, under.pen);
        under.format = picture.format;
        under.textures = textures;
        bool ready = createPen(d, under.pen, picture.format, VK_IMAGE_LAYOUT_GENERAL, UnderInterface::kRooms, UnderInterface::kPictures);
        for (auto& s : under.slots) ready = ready && createRoom(d, under.pen, s, UnderInterface::kPictures);
        if (!ready) {
            under.failed = true;
            logLine("The drone can't be drawn under the game's interface, Vulkan refused");
            return;
        }
        std::scoped_lock lock(under.mutex); // these were made for the last one
        for (auto& [image, other] : under.images) {
            if (other.target) d.DestroyFramebuffer(d.handle, other.target, nullptr);
            other.target = VK_NULL_HANDLE;
        }
        logLine("The drone goes under the game's interface: picture of %ux%u, format %d", picture.extent.width, picture.extent.height, picture.format);
    }
    if (!picture.target || under.images[under.on].target == VK_NULL_HANDLE) {
        std::scoped_lock lock(under.mutex);
        GamePicture& kept = under.images[under.on];
        if ((!kept.ours && !createView(d, under.on, kept.format, kept.ours)) || !createTarget(d, under.pen, kept.ours, kept.extent, kept.target)) {
            under.failed = true;
            return;
        }
        picture = kept;
    }

    DroneView view;
    const bool showDrone = pollDrone(under.window, view, true);
    std::vector<BeamView> beams;
    pollBeams(view, beams); // from inside the drone too
    under.drawn = true;
    under.drone = showDrone;
    if (!showDrone && beams.empty()) return;
    WorldDepth world = view.alone ? WorldDepth{} : worldDepth(d);
    world.nearest = view.nearest;
    world.farthest = view.farthest;
    std::vector<Placed> blocks;
    addWorld(blocks, view, showDrone, beams, 0, 0, static_cast<int>(picture.extent.width), static_cast<int>(picture.extent.height), world);
    if (DroneView next = view; showDrone && pollNextDrone(next)) s_ahead.start(next, static_cast<int>(picture.extent.width), static_cast<int>(picture.extent.height));
    std::vector<Picture> pictures;
    for (const Placed& block : blocks) if (pictures.size() < UnderInterface::kPictures) pictures.push_back(pictureOf(block));
    if (pictures.empty()) return;

    // Out of Cemu's pass, then back into it
    under.dynamic ? d.CmdEndRenderingKHR(commands) : d.CmdEndRenderPass(commands);
    constexpr VkAccessFlags kDrawn = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    const auto takePicture = [&] { takeGamePicture(d, commands, under.on, VK_IMAGE_ASPECT_COLOR_BIT, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, kDrawn); };
    takePicture();
    takeDepth(d, commands, world, true);
    if (upload(d, commands, *slot, textures, pictures)) show(d, commands, under.pen, picture.target, picture.extent, *slot, pictures, 0, pictures.size(), world);
    else under.failed = true;
    slot->state = UnderInterface::State::Drawn;
    takeDepth(d, commands, world, false);
    takePicture();
    under.dynamic ? d.CmdBeginRenderingKHR(commands, &under.rendering) : d.CmdBeginRenderPass(commands, &under.pass, VK_SUBPASS_CONTENTS_INLINE);
    if (under.pipeline) d.CmdBindPipeline(commands, VK_PIPELINE_BIND_POINT_GRAPHICS, under.pipeline);
    for (const auto& s : under.sets) d.CmdBindDescriptorSets(commands, VK_PIPELINE_BIND_POINT_GRAPHICS, s.layout, s.first, s.sets.count, s.sets.values, s.offsets.count, s.offsets.values);
    for (const auto& c : under.constants) d.CmdPushConstants(commands, c.layout, c.stages, c.offset, c.bytes.count, c.bytes.values);
    if (under.hasViewport) d.CmdSetViewport(commands, 0, 1, &under.viewport);
    if (under.hasScissor) d.CmdSetScissor(commands, 0, 1, &under.scissor);
}

// Cemu is about to draw something. The first on the last picture is the world, what comes next is the interface.
void beforeDraw(Device& d, VkCommandBuffer commands) {
    UnderInterface& under = d.under;
    if (under.on == VK_NULL_HANDLE) return;
    under.last = under.on;
    if (under.on != under.shown || under.done) return;
    constexpr uint32_t kSure = 4; // pictures
    if (under.draws++ > 0 && under.same >= kSure && under.otherWindow > 100) drawUnder(d, commands);
}

// The picture is on its way to the window: the commands with the drone were sent too.
void underShown(Device& d, VkQueue queue, VkSwapchainKHR window) {
    UnderInterface& under = d.under;
    {
        std::scoped_lock lock(s_mutex);
        if (const auto chain = d.swapchains.find(window); chain != d.swapchains.end()) under.windowFormat = chain->second.format;
    }
    for (auto& s : under.slots) {
        if (s.state != UnderInterface::State::Drawn) continue;
        d.ResetFences(d.handle, 1, &s.fence);
        if (d.QueueSubmit(queue, 0, nullptr, s.fence) != VK_SUCCESS) { // signaled after everything before it
            under.failed = true;
            return;
        }
        s.state = UnderInterface::State::Sent;
    }
    under.otherWindow = window == under.window ? under.otherWindow + 1 : 0; // the GamePad's picture shown apart: which is which isn't known
    under.window = window;
    under.same = under.last != VK_NULL_HANDLE && under.last == under.shown ? under.same + 1 : 0;
    under.shown = under.last;
    under.last = VK_NULL_HANDLE;
    under.draws = 0;
    under.done = under.drawn = under.drone = false;
}

VKAPI_ATTR VkResult VKAPI_CALL BeginCommandBuffer(VkCommandBuffer commands, const VkCommandBufferBeginInfo* info) {
    Device& d = quickFind(commands);
    if (commands == d.under.commands) d.under.commands = VK_NULL_HANDLE; // starts afresh
    return d.BeginCommandBuffer(commands, info);
}

VKAPI_ATTR void VKAPI_CALL CmdBindPipeline(VkCommandBuffer commands, VkPipelineBindPoint point, VkPipeline pipeline) {
    Device& d = quickFind(commands);
    if (point == VK_PIPELINE_BIND_POINT_GRAPHICS) {
        d.under.use(commands);
        d.under.pipeline = pipeline;
    }
    d.CmdBindPipeline(commands, point, pipeline);
}

VKAPI_ATTR void VKAPI_CALL CmdBindDescriptorSets(VkCommandBuffer commands, VkPipelineBindPoint point, VkPipelineLayout layout, uint32_t first, uint32_t count, const VkDescriptorSet* sets, uint32_t offsetCount, const uint32_t* offsets) {
    Device& d = quickFind(commands);
    if (point == VK_PIPELINE_BIND_POINT_GRAPHICS) {
        d.under.use(commands);
        auto& all = d.under.sets;
        auto it = std::find_if(all.begin(), all.end(), [&](const auto& s) { return s.first == first; });
        if (it == all.end()) it = all.emplace(all.end());
        else if (it + 1 != all.end()) it = std::rotate(it, it + 1, all.end()); // the last one set, set last again
        it = all.end() - 1;
        it->layout = layout;
        it->first = first;
        it->sets.assign(sets, count);
        it->offsets.assign(offsets, offsetCount);
    }
    d.CmdBindDescriptorSets(commands, point, layout, first, count, sets, offsetCount, offsets);
}

VKAPI_ATTR void VKAPI_CALL CmdPushConstants(VkCommandBuffer commands, VkPipelineLayout layout, VkShaderStageFlags stages, uint32_t offset, uint32_t size, const void* values) {
    Device& d = quickFind(commands);
    d.under.use(commands);
    auto& all = d.under.constants;
    auto it = std::find_if(all.begin(), all.end(), [&](const auto& c) { return c.offset == offset && c.stages == stages; });
    if (it == all.end()) it = all.emplace(all.end());
    else if (it + 1 != all.end()) std::rotate(it, it + 1, all.end());
    it = all.end() - 1;
    it->layout = layout;
    it->stages = stages;
    it->offset = offset;
    it->bytes.assign(static_cast<const uint8_t*>(values), size);
    d.CmdPushConstants(commands, layout, stages, offset, size, values);
}

VKAPI_ATTR void VKAPI_CALL CmdSetViewport(VkCommandBuffer commands, uint32_t first, uint32_t count, const VkViewport* viewports) {
    Device& d = quickFind(commands);
    if (first == 0 && count > 0) {
        d.under.use(commands);
        d.under.viewport = viewports[0];
        d.under.hasViewport = true;
    }
    d.CmdSetViewport(commands, first, count, viewports);
}

VKAPI_ATTR void VKAPI_CALL CmdSetScissor(VkCommandBuffer commands, uint32_t first, uint32_t count, const VkRect2D* scissors) {
    Device& d = quickFind(commands);
    if (first == 0 && count > 0) {
        d.under.use(commands);
        d.under.scissor = scissors[0];
        d.under.hasScissor = true;
    }
    d.CmdSetScissor(commands, first, count, scissors);
}

VKAPI_ATTR void VKAPI_CALL CmdDraw(VkCommandBuffer commands, uint32_t vertices, uint32_t instances, uint32_t firstVertex, uint32_t firstInstance) {
    Device& d = quickFind(commands);
    ++d.depth.draws;
    beforeDraw(d, commands);
    d.CmdDraw(commands, vertices, instances, firstVertex, firstInstance);
}

VKAPI_ATTR void VKAPI_CALL CmdDrawIndexed(VkCommandBuffer commands, uint32_t indices, uint32_t instances, uint32_t firstIndex, int32_t offset, uint32_t firstInstance) {
    Device& d = quickFind(commands);
    ++d.depth.draws;
    beforeDraw(d, commands);
    d.CmdDrawIndexed(commands, indices, instances, firstIndex, offset, firstInstance);
}

// Once per picture shown. The world is by far what takes the most drawing, among the depth pictures shaped like the screen.
// Once found it stays the one, even in a small room where little is drawn, or when nothing new was: without it the drone
// would be in front of everything.
WorldDepth worldDepth(Device& d) {
    constexpr uint32_t kSurelyWorld = 100;
    std::scoped_lock lock(d.depth.mutex);
    VkImage most = VK_NULL_HANDLE;
    uint32_t draws = 0;
    for (auto& [image, picture] : d.depth.images) {
        const float shape = static_cast<float>(picture.extent.width) / static_cast<float>(std::max(1u, picture.extent.height));
        if (picture.draws > draws && picture.extent.width >= 640 && std::fabs(shape - 16.0f / 9) < 0.02f) {
            most = image;
            draws = picture.draws;
        }
        picture.draws = 0;
    }
    auto found = d.depth.images.find(d.depth.world);
    const auto twin = [&](const DepthPicture& a, const DepthPicture& b) { return a.format == b.format && a.extent.width == b.extent.width && a.extent.height == b.extent.height; };
    if (draws >= kSurelyWorld || (draws >= 20 && found != d.depth.images.end() && twin(found->second, d.depth.images[most]))) {
        d.depth.world = most;
        found = d.depth.images.find(most);
    }
    if (found == d.depth.images.end()) return {};
    DepthPicture& picture = found->second;
    if (!picture.ours && !createView(d, found->first, picture.format, picture.ours, VK_IMAGE_ASPECT_DEPTH_BIT)) return {};
    WorldDepth out;
    out.image = found->first;
    out.view = picture.ours;
    out.extent = picture.extent;
    return out;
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
        changed.imageUsage |= surface.supportedUsageFlags & (VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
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
    chain.readable = (changed.imageUsage & VK_IMAGE_USAGE_TRANSFER_SRC_BIT) != 0;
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
    TIMED("Present");
    WorldDepth world = [&] { TIMED("  worldDepth"); return worldDepth(*d); }();
    MenuPicture menu = [&] { TIMED("  pollMenu"); return pollMenu(); }();
    HudData hud;
    const bool showHud = [&] { TIMED("  pollHud"); return pollHud(hud); }();
    DroneView view;
    std::vector<BeamView> beams;
    bool showWorld = false;
    if (!d->under.drawn) { // the first pictures, or something unusual: over the interface
        showWorld = pollDrone(info->pSwapchains[0], view);
        pollBeams(view, beams); // from inside the drone too
    }
    const bool underDrone = d->under.drone;
    underShown(*d, queue, info->pSwapchains[0]);
    const bool showBeam = !beams.empty();
    if ((showWorld || showBeam) && !view.alone) {
        world.nearest = view.nearest;
        world.farthest = view.farthest;
    } else {
        world = {};
    }
    if (info->swapchainCount != 1) {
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
                Shot* const shot = pollFilm(*d, c);
                std::vector<Picture> pictures;
                std::vector<Placed> blocks;
                blocks.reserve(kMostPictures); // pictures point to them
                const auto add = [&](Placed&& block) {
                    if (block.panel.pixels.empty()) return;
                    blocks.push_back(std::move(block));
                    pictures.push_back(pictureOf(blocks.back()));
                };
                if (showWorld || showBeam) { // over the game's picture, which keeps its shape in the window
                    const int across = screen * 16 / 9;
                    std::vector<Placed> around;
                    addWorld(around, view, showWorld, beams, (width - across) / 2, (height - screen) / 2, across, screen, world);
                    for (Placed& block : around) add(std::move(block));
                }
                const std::shared_ptr<const HudPainter::Blocks> display = showHud ? s_hud.show(hud, width, height) : nullptr;
                size_t next = 0; // block of the display
                const auto addBlock = [&] {
                    const Shown& block = (*display)[next++];
                    pictures.push_back({ block.panel.get(), block.x, block.y });
                };
                if (s_filmed == Filmed::Sticks && display && !display->empty() && hud.stickView != StickView::Off) addBlock(); // they come first
                const size_t noDisplay = pictures.size();
                const int across = screen * 16 / 9;
                const auto addSight = [&](Placed sight) {
                    sight.x += (width - across) / 2;
                    sight.y += (height - screen) / 2;
                    add(std::move(sight));
                };
                if (LockData locked; pollLock(locked)) addSight(paintLock(locked, across, screen));
                if (AimData aim; pollAim(aim)) { TIMED("  aim"); addSight(paintAim(aim, across, screen)); }
                while (display && next < display->size()) addBlock();
                if (menu.keys) { // painted again when something is pressed
                    const uint64_t look = menu.keys->look();
                    if (look != s_mapLook || screen != s_paintedFor) {
                        TIMED("  key map");
                        s_map = paintKeyMap(*menu.keys, across, screen).panel;
                        s_map.version = newVersion();
                        s_mapLook = look;
                        s_paintedFor = screen;
                        s_lines.clear();
                    }
                    if (!s_map.pixels.empty()) pictures.push_back({ &s_map, (width - s_map.width) / 2, (height - s_map.height) / 2 });
                } else if (!menu.lines.empty()) {
                    if (menu.lines != s_lines || screen != s_paintedFor) {
                        s_panel = paintPanel(menu.lines, screen);
                        s_panel.version = newVersion();
                        s_lines = std::move(menu.lines);
                        s_paintedFor = screen;
                        s_mapLook = 0;
                    }
                    if (!s_panel.pixels.empty()) pictures.push_back({ &s_panel, showWorld || underDrone ? screen / 27 : (width - s_panel.width) / 2, (height - s_panel.height) / 2 });
                }
                const size_t filmed = s_filmed == Filmed::Everything ? pictures.size() : noDisplay;
                if (s_recorder.ready()) add(paintRecording(static_cast<int>(s_recorder.seconds()), width, height));
                if (!pictures.empty() || shot) done = draw(*d, queue, c, info->pImageIndices[0], pictures, filmed, shot, world, *info);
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
        s_recorder.finish();
        destroyFilm(*it->second);
        for (auto& [image, picture] : it->second->depth.images) {
            if (picture.ours) it->second->DestroyImageView(device, picture.ours, nullptr);
        }
        for (auto& [handle, chain] : it->second->swapchains) destroyFrames(*it->second, chain);
        UnderInterface& under = it->second->under;
        for (auto& [image, picture] : under.images) {
            if (picture.target) it->second->DestroyFramebuffer(device, picture.target, nullptr);
            if (picture.ours) it->second->DestroyImageView(device, picture.ours, nullptr);
        }
        for (auto& slot : under.slots) destroyRoom(*it->second, slot);
        destroyPen(*it->second, under.pen);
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
    REPLACE(CreateImage)
    REPLACE(DestroyImage)
    REPLACE(CreateImageView)
    REPLACE(DestroyImageView)
    REPLACE(CreateFramebuffer)
    REPLACE(DestroyFramebuffer)
    REPLACE(CmdBeginRenderPass)
    REPLACE(CmdEndRenderPass)
    REPLACE(CmdBeginRenderingKHR)
    REPLACE(CmdEndRenderingKHR)
    REPLACE(CmdDraw)
    REPLACE(CmdDrawIndexed)
    REPLACE(BeginCommandBuffer)
    REPLACE(CmdBindPipeline)
    REPLACE(CmdBindDescriptorSets)
    REPLACE(CmdPushConstants)
    REPLACE(CmdSetViewport)
    REPLACE(CmdSetScissor)
#undef REPLACE
    return nullptr;
}
