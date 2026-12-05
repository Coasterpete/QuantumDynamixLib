#ifdef USE_DOUBLE
#define Real double
#define Real4 double4
#else
#define Real float
#define Real4 float4
#endif

struct Constants { uint count; };
#ifdef VULKAN
[[vk::push_constant]] ConstantBuffer<Constants> Config;
[[vk::binding(0, 0)]] StructuredBuffer<Real> Input;
[[vk::binding(1, 0)]] RWStructuredBuffer<Real> Output;
#else
ConstantBuffer<Constants> Config : register(b0);
StructuredBuffer<Real> Input : register(t0);
RWStructuredBuffer<Real> Output : register(u0);
#endif

static const uint ControlCount = 256;
static const uint Degree = 5;
static const uint KnotCount = ControlCount + Degree + 1;
static const uint Parameters = KnotCount + 4 * ControlCount;

[numthreads(64, 1, 1)]
void main(uint3 dispatchId : SV_DispatchThreadID)
{
    uint index = dispatchId.x;
    if (index >= Config.count) { return; }
    Real parameter = Input[Parameters + index];

    // The workload is clamped on [0,1]. Select the right span at interior knots.
    uint low = Degree;
    uint high = ControlCount;
    while (high - low > 1)
    {
        uint middle = low + (high - low) / 2;
        if (parameter >= Input[middle]) { low = middle; } else { high = middle; }
    }
    uint span = low;
    Real4 points[Degree + 1];
    [unroll] for (uint i = 0; i <= Degree; i++)
    {
        uint p = KnotCount + 4 * (span - Degree + i);
        points[i] = Real4(Input[p], Input[p + 1], Input[p + 2], Input[p + 3]);
    }

    // de Boor in homogeneous coordinates, followed by the rational projection.
    [unroll] for (uint level = 1; level <= Degree; level++)
    {
        [unroll] for (int i = Degree; i >= int(level); i--)
        {
            uint knot = span - Degree + i;
            Real left = Input[knot];
            Real right = Input[knot + Degree + 1 - level];
            Real alpha = (parameter - left) / (right - left);
            points[i] = (1 - alpha) * points[i - 1] + alpha * points[i];
        }
    }
    Real4 result = points[Degree];
    Output[3 * index] = result.x / result.w;
    Output[3 * index + 1] = result.y / result.w;
    Output[3 * index + 2] = result.z / result.w;
}
