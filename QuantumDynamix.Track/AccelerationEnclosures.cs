using QuantumDynamix.Math.Functions;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Track;

internal static class AccelerationEnclosures
{
    internal static AccelerationRange? ForBuiltIn(IScalarFunction segment, double start, double end) =>
        FunctionRanges.TryGet(ScalarFunctionBridge.Wrap(segment), new Interval(start, end)) is Interval range
            ? new(range.Low, range.High) : null;
}
