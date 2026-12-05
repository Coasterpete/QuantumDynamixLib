#pragma once
#include <d3d12.h>
#include <dxgi1_6.h>
#include <wrl/client.h>

using Microsoft::WRL::ComPtr;

inline void requireDx(HRESULT result, const char* operation)
{
    if (FAILED(result))
    {
        char status[32];
        std::snprintf(status, sizeof(status), "0x%08lx", static_cast<unsigned long>(result));
        throw std::runtime_error(std::string(operation) + " returned " + status);
    }
}

class DirectXBackend
{
    ComPtr<ID3D12Device> device;
    ComPtr<ID3D12CommandQueue> queue;
    ComPtr<ID3D12CommandAllocator> allocator;
    ComPtr<ID3D12GraphicsCommandList> commands;
    ComPtr<ID3D12Fence> fence;
    ComPtr<ID3D12RootSignature> root;
    ComPtr<ID3D12PipelineState> pipeline;
    ComPtr<ID3D12QueryHeap> timestamps;
    ComPtr<ID3D12Resource> upload, input, output, readback, timestampReadback;
    ULONGLONG nextFence = 0;
    UINT64 frequency{};
    HANDLE completed{};
    void* uploadData{};
    void* readbackData{};
    void* timestampData{};
    uint32_t valueBytes;

public:
    DirectXBackend(const std::vector<uint32_t>& code, uint32_t bytes, bool fp64) : valueBytes(bytes)
    {
        try { Initialize(code, fp64); } catch (...) { Release(); throw; }
    }

    ~DirectXBackend() { Release(); }
    DirectXBackend(const DirectXBackend&) = delete;
    DirectXBackend& operator=(const DirectXBackend&) = delete;

    void* Upload() { return uploadData; }
    const void* Output() const { return readbackData; }

    Metrics Run(uint32_t count, bool copyInput, bool copyOutput)
    {
        auto start = Clock::now();
        requireDx(allocator->Reset(), "Allocator Reset");
        requireDx(commands->Reset(allocator.Get(), pipeline.Get()), "Command list Reset");
        auto timestamp = [&](UINT i) { commands->EndQuery(timestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, i); };
        constexpr auto computeRead = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
        constexpr auto computeWrite = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
        timestamp(0);
        if (copyInput)
        {
            Transition(input.Get(), computeRead, D3D12_RESOURCE_STATE_COPY_DEST);
            commands->CopyBufferRegion(input.Get(), 0, upload.Get(), 0, uint64_t(modelValues + count) * valueBytes);
            Transition(input.Get(), D3D12_RESOURCE_STATE_COPY_DEST, computeRead);
        }
        timestamp(1);
        D3D12_RESOURCE_BARRIER uav{};
        uav.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV;
        uav.UAV.pResource = output.Get();
        commands->ResourceBarrier(1, &uav);
        commands->SetComputeRootSignature(root.Get());
        commands->SetComputeRoot32BitConstant(0, count, 0);
        commands->SetComputeRootShaderResourceView(1, input->GetGPUVirtualAddress());
        commands->SetComputeRootUnorderedAccessView(2, output->GetGPUVirtualAddress());
        commands->Dispatch((count + 63) / 64, 1, 1);
        timestamp(2);
        if (copyOutput)
        {
            Transition(output.Get(), computeWrite, D3D12_RESOURCE_STATE_COPY_SOURCE);
            commands->CopyBufferRegion(readback.Get(), 0, output.Get(), 0, uint64_t(3) * count * valueBytes);
            Transition(output.Get(), D3D12_RESOURCE_STATE_COPY_SOURCE, computeWrite);
        }
        timestamp(3);
        commands->ResolveQueryData(timestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, 0, 4, timestampReadback.Get(), 0);
        requireDx(commands->Close(), "Command list Close");
        ID3D12CommandList* list = commands.Get();
        queue->ExecuteCommandLists(1, &list);
        requireDx(queue->Signal(fence.Get(), ++nextFence), "Queue Signal");
        auto submitted = Clock::now();
        if (fence->GetCompletedValue() < nextFence)
        {
            requireDx(fence->SetEventOnCompletion(nextFence, completed), "SetEventOnCompletion");
            if (WaitForSingleObject(completed, 30000) != WAIT_OBJECT_0) { throw std::runtime_error("DX12 fence wait failed"); }
        }
        requireDx(device->GetDeviceRemovedReason(), "Device execution");
        auto done = Clock::now();
        const auto* ticks = static_cast<const uint64_t*>(timestampData);
        auto elapsed = [&](int a, int b) { return 1000.0 * double(ticks[b] - ticks[a]) / double(frequency); };
        return {milliseconds(start, done), milliseconds(start, submitted), milliseconds(submitted, done),
            copyInput ? elapsed(0, 1) : 0, elapsed(1, 2), copyOutput ? elapsed(2, 3) : 0};
    }

private:
    void Initialize(const std::vector<uint32_t>& code, bool fp64)
    {
        ComPtr<IDXGIFactory6> factory;
        requireDx(CreateDXGIFactory2(0, IID_PPV_ARGS(&factory)), "CreateDXGIFactory2");
        ComPtr<IDXGIAdapter1> adapter;
        DXGI_ADAPTER_DESC1 description{};
        for (UINT i = 0; ; i++)
        {
            HRESULT next = factory->EnumAdapterByGpuPreference(i, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE, IID_PPV_ARGS(&adapter));
            if (next == DXGI_ERROR_NOT_FOUND) { throw std::runtime_error("RTX 4070 was not enumerated by DXGI"); }
            requireDx(next, "EnumAdapterByGpuPreference");
            requireDx(adapter->GetDesc1(&description), "GetDesc1");
            if (std::wstring(description.Description).find(L"RTX 4070") != std::wstring::npos) { break; }
            adapter.Reset();
        }
        requireDx(D3D12CreateDevice(adapter.Get(), D3D_FEATURE_LEVEL_12_0, IID_PPV_ARGS(&device)), "D3D12CreateDevice");
        D3D12_FEATURE_DATA_D3D12_OPTIONS options{};
        requireDx(device->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS, &options, sizeof(options)), "D3D12 feature query");
        if (fp64 && !options.DoublePrecisionFloatShaderOps) { throw std::runtime_error("DX12 shader FP64 unavailable"); }
        std::printf("# DX12 device=%ls double_shader_ops=%d\n", description.Description, options.DoublePrecisionFloatShaderOps);

        D3D12_COMMAND_QUEUE_DESC queueDescription{};
        queueDescription.Type = D3D12_COMMAND_LIST_TYPE_COMPUTE;
        requireDx(device->CreateCommandQueue(&queueDescription, IID_PPV_ARGS(&queue)), "CreateCommandQueue");
        requireDx(queue->GetTimestampFrequency(&frequency), "GetTimestampFrequency");
        requireDx(device->CreateCommandAllocator(queueDescription.Type, IID_PPV_ARGS(&allocator)), "CreateCommandAllocator");
        requireDx(device->CreateCommandList(0, queueDescription.Type, allocator.Get(), nullptr, IID_PPV_ARGS(&commands)), "CreateCommandList");
        requireDx(commands->Close(), "Initial command list Close");
        requireDx(device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(&fence)), "CreateFence");
        completed = CreateEventW(nullptr, FALSE, FALSE, nullptr);
        if (!completed) { throw std::runtime_error("CreateEvent failed"); }

        const uint64_t inputBytes = uint64_t(modelValues + maximumSamples) * valueBytes;
        const uint64_t outputBytes = uint64_t(3) * maximumSamples * valueBytes;
        CreateBuffer(inputBytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, upload);
        CreateBuffer(inputBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, input);
        CreateBuffer(outputBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, output,
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
        CreateBuffer(outputBytes, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST, readback);
        CreateBuffer(4 * sizeof(uint64_t), D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST, timestampReadback);
        D3D12_RANGE noRead{0,0};
        requireDx(upload->Map(0, &noRead, &uploadData), "Map upload");
        requireDx(readback->Map(0, nullptr, &readbackData), "Map readback");
        requireDx(timestampReadback->Map(0, nullptr, &timestampData), "Map timestamp readback");

        D3D12_QUERY_HEAP_DESC timeQueries{};
        timeQueries.Type = D3D12_QUERY_HEAP_TYPE_TIMESTAMP;
        timeQueries.Count = 4;
        requireDx(device->CreateQueryHeap(&timeQueries, IID_PPV_ARGS(&timestamps)), "CreateQueryHeap");
        D3D12_ROOT_PARAMETER inputs[3]{};
        inputs[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
        inputs[0].Constants.Num32BitValues = 1;
        inputs[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
        inputs[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV;
        D3D12_ROOT_SIGNATURE_DESC signature{};
        signature.NumParameters = 3;
        signature.pParameters = inputs;
        ComPtr<ID3DBlob> blob, error;
        requireDx(D3D12SerializeRootSignature(&signature, D3D_ROOT_SIGNATURE_VERSION_1_0, &blob, &error), "Serialize root signature");
        requireDx(device->CreateRootSignature(0, blob->GetBufferPointer(), blob->GetBufferSize(), IID_PPV_ARGS(&root)), "CreateRootSignature");
        D3D12_COMPUTE_PIPELINE_STATE_DESC compute{};
        compute.pRootSignature = root.Get();
        compute.CS = {code.data(), code.size() * sizeof(uint32_t)};
        requireDx(device->CreateComputePipelineState(&compute, IID_PPV_ARGS(&pipeline)), "CreateComputePipelineState");
    }

    void CreateBuffer(uint64_t size, D3D12_HEAP_TYPE heapType, D3D12_RESOURCE_STATES state, ComPtr<ID3D12Resource>& result,
        D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE)
    {
        D3D12_HEAP_PROPERTIES heap{};
        heap.Type = heapType;
        heap.CreationNodeMask = heap.VisibleNodeMask = 1;
        D3D12_RESOURCE_DESC desc{};
        desc.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
        desc.Width = size;
        desc.Height = desc.DepthOrArraySize = desc.MipLevels = 1;
        desc.SampleDesc.Count = 1;
        desc.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
        desc.Flags = flags;
        requireDx(device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, state, nullptr, IID_PPV_ARGS(&result)),
            "CreateCommittedResource");
    }

    void Transition(ID3D12Resource* resource, D3D12_RESOURCE_STATES before, D3D12_RESOURCE_STATES after)
    {
        D3D12_RESOURCE_BARRIER transition{};
        transition.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
        transition.Transition = {resource, D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES, before, after};
        commands->ResourceBarrier(1, &transition);
    }

    void Release()
    {
        if (uploadData) { upload->Unmap(0, nullptr); }
        if (readbackData) { readback->Unmap(0, nullptr); }
        if (timestampData) { timestampReadback->Unmap(0, nullptr); }
        if (completed) { CloseHandle(completed); }
    }
};
