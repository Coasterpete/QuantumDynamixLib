using System.Runtime.InteropServices;
using Zenith.NET;
using DeviceBuffer = Zenith.NET.Buffer;

internal sealed unsafe class GpuBatch<T> : IDisposable where T : unmanaged
{
    private readonly GraphicsContext context;
    private readonly ComputePipeline pipeline;
    private readonly DeviceBuffer input;
    private readonly DeviceBuffer output;
    private readonly DeviceBuffer upload;
    private readonly DeviceBuffer readback;
    private readonly DeviceBuffer configuration;
    private readonly QueryHeap queries;
    private readonly int count;
    private readonly List<IDisposable> resources = [];

    internal ulong LogicalBytes { get; }

    internal GpuBatch(GraphicsContext context, ComputePipeline pipeline, int count, int degree, int controls,
        int components = 3, int? packedInputLength = null, uint extra = 0)
    {
        this.context = context;
        this.pipeline = pipeline;
        this.count = count;
        int inputLength = packedInputLength ?? checked(controls + degree + 1 + 4 * controls + count);
        uint inBytes = checked((uint)(inputLength * sizeof(T)));
        uint outBytes = checked((uint)(components * count * sizeof(T)));
        LogicalBytes = (ulong)(2 * inBytes + 2 * outBytes) + 256;
        try
        {
            input = Own(context.CreateBuffer(BufferDesc.StorageReadOnly(inBytes, (uint)sizeof(T))));
            BufferDesc outputDescription = BufferDesc.StorageReadWrite(outBytes, (uint)sizeof(T));
            outputDescription.Usages |= BufferUsages.TransferSrc;
            output = Own(context.CreateBuffer(outputDescription));
            upload = Own(context.CreateBuffer(BufferDesc.Staging(inBytes)));
            readback = Own(context.CreateBuffer(new()
            {
                SizeInBytes = outBytes,
                Usages = BufferUsages.TransferDst,
                Residency = MemoryResidency.CpuReadOnly
            }));
            configuration = Own(context.CreateBuffer(BufferDesc.Constant(256)));
            queries = Own(context.CreateQueryHeap(QueryHeapDesc.Timestamp(4)));
            Constants constants = new((uint)count, (uint)degree, (uint)controls, extra,
                input.StorageReadOnlyHandle, output.StorageReadWriteHandle);
            CommandBuffer command = context.ComputeQueue.CommandBuffer();
            command.Upload(configuration, 0, new() { Pointer = (nint)(&constants), SizeInBytes = (uint)sizeof(Constants) });
            command.Barrier(BarrierStages.Copy, BarrierStages.ComputeShading);
            command.Submit().Wait();
        }
        catch
        {
            Dispose();
            throw;
        }
    }

    internal void PackStaging(T[] values)
    {
        fixed (T* pointer = values)
            upload.Upload(0, new() { Pointer = (nint)pointer, SizeInBytes = (uint)(values.Length * sizeof(T)) });
    }

    internal void ReadResults(T[] values)
    {
        fixed (T* pointer = values)
            readback.Download(0, new() { Pointer = (nint)pointer, SizeInBytes = (uint)(values.Length * sizeof(T)) });
    }

    internal void Run(bool transfer)
    {
        CommandBuffer command = context.ComputeQueue.CommandBuffer();
        if (transfer)
        {
            command.Barrier(BarrierStages.ComputeShading, BarrierStages.Copy);
            command.WriteTimestamp(queries, 0);
            command.CopyBuffer(upload, 0, input, 0, input.Desc.SizeInBytes);
            command.Barrier(BarrierStages.Copy, BarrierStages.ComputeShading);
            command.WriteTimestamp(queries, 1);
        }
        else
        {
            command.Barrier(BarrierStages.Copy | BarrierStages.ComputeShading, BarrierStages.ComputeShading);
        }
        command.SetPipeline(pipeline);
        command.SetConstantBuffer(configuration, 0);
        command.Dispatch((uint)((count + 63) / 64), 1, 1);
        if (transfer)
        {
            command.WriteTimestamp(queries, 2);
            command.Barrier(BarrierStages.ComputeShading, BarrierStages.Copy);
            command.CopyBuffer(output, 0, readback, 0, output.Desc.SizeInBytes);
            command.WriteTimestamp(queries, 3);
        }
        command.Submit().Wait();
    }

    internal void CopyResidentOutput()
    {
        CommandBuffer command = context.ComputeQueue.CommandBuffer();
        command.Barrier(BarrierStages.ComputeShading, BarrierStages.Copy);
        command.CopyBuffer(output, 0, readback, 0, output.Desc.SizeInBytes);
        command.Submit().Wait();
    }

    internal (double Upload, double Dispatch, double Readback) DeviceTimes()
    {
        Span<ulong> result = stackalloc ulong[4];
        queries.GetResults(result, 0);
        return (Time(result[0], result[1]), Time(result[1], result[2]), Time(result[2], result[3]));
    }

    private double Time(ulong start, ulong end) => context.ComputeQueue.GetElapsedNanoseconds(start, end) / 1e6;

    private TResource Own<TResource>(TResource resource) where TResource : IDisposable
    {
        resources.Add(resource);
        return resource;
    }

    public void Dispose()
    {
        for (int index = resources.Count - 1; index >= 0; index--) resources[index].Dispose();
        resources.Clear();
    }

    [StructLayout(LayoutKind.Sequential)]
    private readonly record struct Constants(uint Count, uint Degree, uint ControlCount, uint Extra,
        ResourceHandle Input, ResourceHandle Output);
}
