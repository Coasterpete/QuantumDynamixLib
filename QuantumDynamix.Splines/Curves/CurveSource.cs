using System.Linq;
using QuantumDynamix.Math;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Splines.Curves;

internal readonly record struct CurveSource(SplineDefinition Definition, Vector3d[] Points)
{
    internal SplineCurve3d Spatial() => new(Definition, Points);
    internal ScalarSpline Scalar() => new(Definition, Points.Select(point => point.X));

    internal Vector3d EditOrigin()
    {
        Vector3d candidate = Points[0];
        double x = candidate.X;
        double y = candidate.Y;
        double z = candidate.Z;
        foreach (Vector3d point in Points)
        {
            // A shift must itself preserve every supplied control at its original precision.
            if (point.X - x + x != point.X) { x = 0; }
            if (point.Y - y + y != point.Y) { y = 0; }
            if (point.Z - z + z != point.Z) { z = 0; }
        }
        return new(x, y, z);
    }

    internal SplineNet<HomogeneousPoint> Net(Vector3d origin = default)
    {
        double scale = Definition.Weights.Max();
        var controls = new HomogeneousPoint[Points.Length];
        for (int i = 0; i < controls.Length; i++)
        {
            controls[i] = HomogeneousPoint.FromPoint(Points[i] - origin, Definition.Weights[i] / scale);
        }
        return new(Definition.Degree, Definition.Knots.ToArray(), controls);
    }

    internal static CurveSource FromNet(SplineNet<HomogeneousPoint> net, bool periodic = false, Vector3d origin = default)
    {
        Vector3d[] points = net.Controls.Select(control => control.ToPoint() + origin).ToArray();
        double[] weights = net.Controls.Select(control => control.W).ToArray();
        if (weights.Min() / weights.Max() == 0)
        { throw new System.ArithmeticException("The edited weight ratios underflow binary64 precision."); }
        return new(new(net.Degree, net.Knots, weights, periodic), points);
    }
}
