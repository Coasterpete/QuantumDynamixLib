#pragma once
#include <vulkan/vulkan.h>

inline void requireVk(VkResult result, const char* operation)
{
    if (result != VK_SUCCESS) { throw std::runtime_error(std::string(operation) + " returned " + std::to_string(result)); }
}

class VulkanBackend
{
    struct Buffer
    {
        VkBuffer handle{};
        VkDeviceMemory memory{};
        void* data{};
    };

    VkInstance instance{};
    VkPhysicalDevice physical{};
    VkDevice device{};
    VkPhysicalDeviceMemoryProperties memory{};
    VkQueue queue{};
    VkCommandPool commandPool{};
    VkCommandBuffer commands{};
    VkFence fence{};
    VkQueryPool timestamps{};
    VkDescriptorSetLayout setLayout{};
    VkDescriptorPool descriptors{};
    VkDescriptorSet bindings{};
    VkPipelineLayout layout{};
    VkShaderModule shader{};
    VkPipeline pipeline{};
    Buffer upload, input, output, readback;
    double periodMs{};
    uint64_t timestampMask{};
    uint32_t valueBytes;

public:
    VulkanBackend(const std::vector<uint32_t>& code, uint32_t bytes, bool fp64) : valueBytes(bytes)
    {
        try { Initialize(code, fp64); } catch (...) { Release(); throw; }
    }

    ~VulkanBackend() { Release(); }
    VulkanBackend(const VulkanBackend&) = delete;
    VulkanBackend& operator=(const VulkanBackend&) = delete;

    void* Upload() { return upload.data; }
    const void* Output() const { return readback.data; }

    Metrics Run(uint32_t count, bool copyInput, bool copyOutput)
    {
        auto start = Clock::now();
        requireVk(vkResetFences(device, 1, &fence), "vkResetFences");
        requireVk(vkResetCommandPool(device, commandPool, 0), "vkResetCommandPool");
        VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        requireVk(vkBeginCommandBuffer(commands, &begin), "vkBeginCommandBuffer");
        vkCmdResetQueryPool(commands, timestamps, 0, 4);
        auto timestamp = [&](uint32_t i) { vkCmdWriteTimestamp(commands, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, timestamps, i); };
        timestamp(0);
        if (copyInput)
        {
            Barrier(input.handle, VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
                VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT);
            VkBufferCopy content{0, 0, VkDeviceSize(modelValues + count) * valueBytes};
            vkCmdCopyBuffer(commands, upload.handle, input.handle, 1, &content);
            Barrier(input.handle, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT,
                VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
        }
        timestamp(1);
        Barrier(output.handle, VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_READ_BIT, VK_ACCESS_SHADER_WRITE_BIT,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
        vkCmdBindPipeline(commands, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
        vkCmdBindDescriptorSets(commands, VK_PIPELINE_BIND_POINT_COMPUTE, layout, 0, 1, &bindings, 0, nullptr);
        vkCmdPushConstants(commands, layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(count), &count);
        vkCmdDispatch(commands, (count + 63) / 64, 1, 1);
        timestamp(2);
        if (copyOutput)
        {
            Barrier(output.handle, VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT);
            VkBufferCopy content{0, 0, VkDeviceSize(3) * count * valueBytes};
            vkCmdCopyBuffer(commands, output.handle, readback.handle, 1, &content);
            Barrier(readback.handle, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_HOST_READ_BIT,
                VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT);
        }
        timestamp(3);
        requireVk(vkEndCommandBuffer(commands), "vkEndCommandBuffer");
        VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &commands;
        requireVk(vkQueueSubmit(queue, 1, &submit, fence), "vkQueueSubmit");
        auto submitted = Clock::now();
        requireVk(vkWaitForFences(device, 1, &fence, VK_TRUE, 30'000'000'000ull), "vkWaitForFences");
        auto done = Clock::now();
        std::array<uint64_t,4> ticks{};
        requireVk(vkGetQueryPoolResults(device, timestamps, 0, 4, sizeof(ticks), ticks.data(),
            sizeof(uint64_t), VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT), "vkGetQueryPoolResults");
        auto elapsed = [&](int a, int b) { return double((ticks[b] - ticks[a]) & timestampMask) * periodMs; };
        return {milliseconds(start, done), milliseconds(start, submitted), milliseconds(submitted, done),
            copyInput ? elapsed(0, 1) : 0, elapsed(1, 2), copyOutput ? elapsed(2, 3) : 0};
    }

private:
    void Initialize(const std::vector<uint32_t>& code, bool fp64)
    {
        VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
        app.pApplicationName = "M1 GPU Probe";
        app.apiVersion = VK_API_VERSION_1_2;
        VkInstanceCreateInfo create{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
        create.pApplicationInfo = &app;
        requireVk(vkCreateInstance(&create, nullptr, &instance), "vkCreateInstance");
        uint32_t count = 0;
        requireVk(vkEnumeratePhysicalDevices(instance, &count, nullptr), "Enumerate device count");
        std::vector<VkPhysicalDevice> adapters(count);
        requireVk(vkEnumeratePhysicalDevices(instance, &count, adapters.data()), "Enumerate devices");
        VkPhysicalDeviceProperties properties{};
        for (auto adapter : adapters)
        {
            vkGetPhysicalDeviceProperties(adapter, &properties);
            if (std::string(properties.deviceName).find("RTX 4070") != std::string::npos) { physical = adapter; break; }
        }
        if (!physical) { throw std::runtime_error("RTX 4070 was not enumerated by Vulkan"); }
        vkGetPhysicalDeviceMemoryProperties(physical, &memory);
        periodMs = properties.limits.timestampPeriod / 1e6;
        VkPhysicalDeviceFeatures supported{};
        vkGetPhysicalDeviceFeatures(physical, &supported);
        if (fp64 && !supported.shaderFloat64) { throw std::runtime_error("Vulkan shaderFloat64 is unavailable"); }

        vkGetPhysicalDeviceQueueFamilyProperties(physical, &count, nullptr);
        std::vector<VkQueueFamilyProperties> families(count);
        vkGetPhysicalDeviceQueueFamilyProperties(physical, &count, families.data());
        uint32_t family = 0;
        while (family < count && (!(families[family].queueFlags & VK_QUEUE_COMPUTE_BIT)
            || families[family].timestampValidBits == 0)) { family++; }
        if (family == count) { throw std::runtime_error("Vulkan has no timestamp-capable compute queue"); }
        uint32_t bits = families[family].timestampValidBits;
        timestampMask = bits == 64 ? std::numeric_limits<uint64_t>::max() : (uint64_t(1) << bits) - 1;

        float priority = 1;
        VkDeviceQueueCreateInfo queueInfo{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
        queueInfo.queueFamilyIndex = family;
        queueInfo.queueCount = 1;
        queueInfo.pQueuePriorities = &priority;
        VkPhysicalDeviceFeatures features{};
        features.shaderFloat64 = fp64 ? VK_TRUE : VK_FALSE;
        VkDeviceCreateInfo deviceInfo{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
        deviceInfo.queueCreateInfoCount = 1;
        deviceInfo.pQueueCreateInfos = &queueInfo;
        deviceInfo.pEnabledFeatures = &features;
        requireVk(vkCreateDevice(physical, &deviceInfo, nullptr, &device), "vkCreateDevice");
        vkGetDeviceQueue(device, family, 0, &queue);
        std::printf("# Vulkan device=%s shaderFloat64=%u timestamp_bits=%u\n", properties.deviceName, supported.shaderFloat64, bits);

        const VkDeviceSize inputBytes = VkDeviceSize(modelValues + maximumSamples) * valueBytes;
        const VkDeviceSize outputBytes = VkDeviceSize(3) * maximumSamples * valueBytes;
        Allocate(upload, inputBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true);
        Allocate(input, inputBytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
        Allocate(output, outputBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT, false);
        Allocate(readback, outputBytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, true);

        std::array<VkDescriptorSetLayoutBinding,2> slots{{
            {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr}}};
        VkDescriptorSetLayoutCreateInfo setCreate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
        setCreate.bindingCount = static_cast<uint32_t>(slots.size());
        setCreate.pBindings = slots.data();
        requireVk(vkCreateDescriptorSetLayout(device, &setCreate, nullptr, &setLayout), "vkCreateDescriptorSetLayout");
        VkDescriptorPoolSize poolSize{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2};
        VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
        pool.maxSets = 1;
        pool.poolSizeCount = 1;
        pool.pPoolSizes = &poolSize;
        requireVk(vkCreateDescriptorPool(device, &pool, nullptr, &descriptors), "vkCreateDescriptorPool");
        VkDescriptorSetAllocateInfo set{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        set.descriptorPool = descriptors;
        set.descriptorSetCount = 1;
        set.pSetLayouts = &setLayout;
        requireVk(vkAllocateDescriptorSets(device, &set, &bindings), "vkAllocateDescriptorSets");
        std::array<VkDescriptorBufferInfo,2> buffers{{{input.handle, 0, inputBytes}, {output.handle, 0, outputBytes}}};
        std::array<VkWriteDescriptorSet,2> writes{};
        for (uint32_t i = 0; i < writes.size(); i++)
        {
            writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[i].dstSet = bindings;
            writes[i].dstBinding = i;
            writes[i].descriptorCount = 1;
            writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            writes[i].pBufferInfo = &buffers[i];
        }
        vkUpdateDescriptorSets(device, static_cast<uint32_t>(writes.size()), writes.data(), 0, nullptr);
        VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(uint32_t)};
        VkPipelineLayoutCreateInfo pipelineLayout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        pipelineLayout.setLayoutCount = 1;
        pipelineLayout.pSetLayouts = &setLayout;
        pipelineLayout.pushConstantRangeCount = 1;
        pipelineLayout.pPushConstantRanges = &range;
        requireVk(vkCreatePipelineLayout(device, &pipelineLayout, nullptr, &layout), "vkCreatePipelineLayout");
        VkShaderModuleCreateInfo module{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
        module.codeSize = code.size() * sizeof(uint32_t);
        module.pCode = code.data();
        requireVk(vkCreateShaderModule(device, &module, nullptr, &shader), "vkCreateShaderModule");
        VkComputePipelineCreateInfo compute{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
        compute.layout = layout;
        compute.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        compute.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        compute.stage.module = shader;
        compute.stage.pName = "main";
        requireVk(vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &compute, nullptr, &pipeline), "vkCreateComputePipelines");

        VkCommandPoolCreateInfo commandPoolInfo{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
        commandPoolInfo.queueFamilyIndex = family;
        requireVk(vkCreateCommandPool(device, &commandPoolInfo, nullptr, &commandPool), "vkCreateCommandPool");
        VkCommandBufferAllocateInfo commandList{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        commandList.commandPool = commandPool;
        commandList.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        commandList.commandBufferCount = 1;
        requireVk(vkAllocateCommandBuffers(device, &commandList, &commands), "vkAllocateCommandBuffers");
        VkFenceCreateInfo fenceInfo{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        requireVk(vkCreateFence(device, &fenceInfo, nullptr, &fence), "vkCreateFence");
        VkQueryPoolCreateInfo query{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
        query.queryType = VK_QUERY_TYPE_TIMESTAMP;
        query.queryCount = 4;
        requireVk(vkCreateQueryPool(device, &query, nullptr, &timestamps), "vkCreateQueryPool");
    }

    void Allocate(Buffer& target, VkDeviceSize size, VkBufferUsageFlags usage, bool host, bool preferCached = false)
    {
        VkBufferCreateInfo buffer{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
        buffer.size = size;
        buffer.usage = usage;
        buffer.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        requireVk(vkCreateBuffer(device, &buffer, nullptr, &target.handle), "vkCreateBuffer");
        VkMemoryRequirements needs{};
        vkGetBufferMemoryRequirements(device, target.handle, &needs);
        VkMemoryPropertyFlags required = host ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
            : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
        auto find = [&](VkMemoryPropertyFlags flags)
        {
            uint32_t index = 0;
            while (index < memory.memoryTypeCount && (!(needs.memoryTypeBits & (1u << index))
                || (memory.memoryTypes[index].propertyFlags & flags) != flags)) { index++; }
            return index;
        };
        uint32_t type = preferCached ? find(required | VK_MEMORY_PROPERTY_HOST_CACHED_BIT) : find(required);
        if (type == memory.memoryTypeCount && preferCached) { type = find(required); }
        if (type == memory.memoryTypeCount) { throw std::runtime_error("Requested Vulkan memory type unavailable"); }
        if (preferCached) { std::printf("# Vulkan readback_memory_flags=0x%x\n", memory.memoryTypes[type].propertyFlags); }
        VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        allocation.allocationSize = needs.size;
        allocation.memoryTypeIndex = type;
        requireVk(vkAllocateMemory(device, &allocation, nullptr, &target.memory), "vkAllocateMemory");
        requireVk(vkBindBufferMemory(device, target.handle, target.memory, 0), "vkBindBufferMemory");
        if (host) { requireVk(vkMapMemory(device, target.memory, 0, VK_WHOLE_SIZE, 0, &target.data), "vkMapMemory"); }
    }

    void Barrier(VkBuffer target, VkAccessFlags before, VkAccessFlags after,
        VkPipelineStageFlags source, VkPipelineStageFlags destination)
    {
        VkBufferMemoryBarrier barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
        barrier.srcAccessMask = before;
        barrier.dstAccessMask = after;
        barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.buffer = target;
        barrier.size = VK_WHOLE_SIZE;
        vkCmdPipelineBarrier(commands, source, destination, 0, 0, nullptr, 1, &barrier, 0, nullptr);
    }

    void Release()
    {
        if (device)
        {
            vkDeviceWaitIdle(device);
            for (Buffer* buffer : {&upload, &input, &output, &readback})
            {
                if (buffer->data) { vkUnmapMemory(device, buffer->memory); }
                vkDestroyBuffer(device, buffer->handle, nullptr);
                vkFreeMemory(device, buffer->memory, nullptr);
            }
            vkDestroyQueryPool(device, timestamps, nullptr);
            vkDestroyFence(device, fence, nullptr);
            vkDestroyCommandPool(device, commandPool, nullptr);
            vkDestroyPipeline(device, pipeline, nullptr);
            vkDestroyShaderModule(device, shader, nullptr);
            vkDestroyPipelineLayout(device, layout, nullptr);
            vkDestroyDescriptorPool(device, descriptors, nullptr);
            vkDestroyDescriptorSetLayout(device, setLayout, nullptr);
            vkDestroyDevice(device, nullptr);
        }
        if (instance) { vkDestroyInstance(instance, nullptr); }
    }
};
