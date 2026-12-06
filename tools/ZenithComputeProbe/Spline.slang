typedef REAL Real;
typedef ACCUM Accum;
typedef vector<Accum, 4> Point;

struct Constants
{
    uint Count;
    uint Degree;
    uint ControlCount;
    uint Extra;
    DescriptorHandle<StructuredBuffer<Real>> Input;
    DescriptorHandle<RWStructuredBuffer<Real>> Output;
};

ConstantBuffer<Constants> config;

uint FindSpan(StructuredBuffer<Real> knots, uint offset, uint degree, uint count, Accum parameter)
{
    uint low = degree;
    uint high = count;
    while (high - low > 1)
    {
        uint middle = low + (high - low) / 2;
        if (parameter >= knots[offset + middle]) low = middle;
        else high = middle;
    }
    return low;
}

Point BlendSpan(inout Point values[6], StructuredBuffer<Real> knots, uint offset,
    uint span, uint degree, Accum parameter, bool withDerivative, out Point derivative)
{
    Point rates[6];
    if (withDerivative)
        for (uint i = 0; i <= degree; i++) rates[i] = Point(0, 0, 0, 0);
    // De Boor recurrence on homogeneous controls. The right interior span owns a repeated knot.
    for (uint level = 1; level <= degree; level++)
    {
        for (int i = int(degree); i >= int(level); i--)
        {
            uint knot = offset + span - degree + i;
            Accum left = knots[knot];
            Accum width = Accum(knots[knot + degree + 1 - level]) - left;
            Accum fraction = width == Accum(0) ? Accum(0) : (parameter - left) / width;
            if (withDerivative)
            {
                Accum slope = width == Accum(0) ? Accum(0) : Accum(1) / width;
                rates[i] = (Accum(1) - fraction) * rates[i - 1] + fraction * rates[i]
                    + slope * (values[i] - values[i - 1]);
            }
            values[i] = (Accum(1) - fraction) * values[i - 1] + fraction * values[i];
        }
    }
    derivative = withDerivative ? rates[degree] : Point(0, 0, 0, 0);
    return values[degree];
}

void Evaluate(uint index, bool withDerivative)
{
    if (index >= config.Count) return;

    StructuredBuffer<Real> input = config.Input;
    RWStructuredBuffer<Real> output = config.Output;
    uint degree = config.Degree;
    uint controls = config.ControlCount;
    uint knotCount = controls + degree + 1;
    Accum parameter = input[knotCount + 4 * controls + index];
    uint span = FindSpan(input, 0, degree, controls, parameter);

    Point local[6];
    for (uint i = 0; i <= degree; i++)
    {
        uint first = knotCount + 4 * (span - degree + i);
        local[i] = Point(input[first], input[first + 1], input[first + 2], input[first + 3]);
    }

    Point rate;
    Point point = BlendSpan(local, input, 0, span, degree, parameter, withDerivative, rate);
    vector<Accum, 3> position = point.xyz / point.w;
    uint start = (withDerivative ? 6 : 3) * index;
    output[start] = Real(position.x);
    output[start + 1] = Real(position.y);
    output[start + 2] = Real(position.z);
    if (withDerivative)
    {
        vector<Accum, 3> tangent = (rate.xyz - position * rate.w) / point.w;
        output[start + 3] = Real(tangent.x);
        output[start + 4] = Real(tangent.y);
        output[start + 5] = Real(tangent.z);
    }
}

[shader("compute")]
[numthreads(64, 1, 1)]
void EvaluatePositions(uint3 invocation : SV_DispatchThreadID)
{
    Evaluate(invocation.x, false);
}

[shader("compute")]
[numthreads(64, 1, 1)]
void EvaluateDerivatives(uint3 invocation : SV_DispatchThreadID)
{
    Evaluate(invocation.x, true);
}

[shader("compute")]
[numthreads(64, 1, 1)]
void EvaluateBoxPairs(uint3 invocation : SV_DispatchThreadID)
{
    uint index = invocation.x;
    if (index >= config.Count) return;
    StructuredBuffer<Real> input = config.Input;
    RWStructuredBuffer<Real> output = config.Output;
    uint start = 12 * index;
    bool overlaps = true;
    for (uint axis = 0; axis < 3; axis++)
        overlaps = overlaps && input[start + axis] <= input[start + 9 + axis]
            && input[start + 6 + axis] <= input[start + 3 + axis];
    output[index] = overlaps ? Real(1) : Real(0);
}

[shader("compute")]
[numthreads(64, 1, 1)]
void EvaluateSurface(uint3 invocation : SV_DispatchThreadID)
{
    uint index = invocation.x;
    if (index >= config.Count) return;
    StructuredBuffer<Real> input = config.Input;
    RWStructuredBuffer<Real> output = config.Output;
    uint uDegree = config.Degree;
    uint uCount = config.ControlCount;
    uint vDegree = config.Extra & 0xff;
    uint vCount = config.Extra >> 8;
    uint vKnots = uCount + uDegree + 1;
    uint grid = vKnots + vCount + vDegree + 1;
    uint parameter = grid + 4 * uCount * vCount + 2 * index;
    Accum u = input[parameter];
    Accum v = input[parameter + 1];
    uint uSpan = FindSpan(input, 0, uDegree, uCount, u);
    uint vSpan = FindSpan(input, vKnots, vDegree, vCount, v);

    // The grid uses U-fast storage. Evaluate every participating U row in homogeneous
    // form and carry its U derivative through the V blend before rational projection.
    Point rowValues[6];
    Point rowUPartials[6];
    for (uint j = 0; j <= vDegree; j++)
    {
        Point local[6];
        for (uint i = 0; i <= uDegree; i++)
        {
            uint offset = grid + 4 * ((vSpan - vDegree + j) * uCount + uSpan - uDegree + i);
            local[i] = Point(input[offset], input[offset + 1], input[offset + 2], input[offset + 3]);
        }
        Point uPartial;
        rowValues[j] = BlendSpan(local, input, 0, uSpan, uDegree, u, true, uPartial);
        rowUPartials[j] = uPartial;
    }
    Point dV;
    Point unused;
    Point homogeneous = BlendSpan(rowValues, input, vKnots, vSpan, vDegree, v, true, dV);
    Point dU = BlendSpan(rowUPartials, input, vKnots, vSpan, vDegree, v, false, unused);
    vector<Accum, 3> position = homogeneous.xyz / homogeneous.w;
    vector<Accum, 3> uPartial = (dU.xyz - position * dU.w) / homogeneous.w;
    vector<Accum, 3> vPartial = (dV.xyz - position * dV.w) / homogeneous.w;
    uint result = 9 * index;
    output[result] = Real(position.x);
    output[result + 1] = Real(position.y);
    output[result + 2] = Real(position.z);
    output[result + 3] = Real(uPartial.x);
    output[result + 4] = Real(uPartial.y);
    output[result + 5] = Real(uPartial.z);
    output[result + 6] = Real(vPartial.x);
    output[result + 7] = Real(vPartial.y);
    output[result + 8] = Real(vPartial.z);
}
