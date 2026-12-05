using System;
using QuantumDynamix.Math;

namespace QuantumDynamix.Splines.Surfaces;

/// <summary>A pair of independent surface coordinates for batch evaluation.</summary>
/// <param name="U">The U coordinate in the U axis domain.</param>
/// <param name="V">The V coordinate in the V axis domain.</param>
public readonly record struct SurfaceParameter(double U, double V);

/// <summary>A surface position and the available analytic partial derivatives through total order two.</summary>
/// <remarks>Derivatives use the original U and V parameter scales. They are in metres divided by the corresponding parameter powers.</remarks>
public readonly struct SurfaceJet3d
{
    private readonly Vector3d u;
    private readonly Vector3d v;
    private readonly Vector3d uu;
    private readonly Vector3d uv;
    private readonly Vector3d vv;

    internal SurfaceJet3d(Vector3d position, Vector3d u, Vector3d v, Vector3d uu, Vector3d uv, Vector3d vv,
        int uOrder, int vOrder)
    {
        Position = position;
        this.u = u;
        this.v = v;
        this.uu = uu;
        this.uv = uv;
        this.vv = vv;
        UDerivativeOrder = uOrder;
        VDerivativeOrder = vOrder;
    }

    /// <summary>Gets the selected position in metres.</summary>
    public Vector3d Position { get; }

    /// <summary>Gets the largest available order along the U axis.</summary>
    public int UDerivativeOrder { get; }

    /// <summary>Gets the largest available order along the V axis.</summary>
    public int VDerivativeOrder { get; }

    /// <summary>Reports whether the specified pure or mixed partial is available at the selected limits.</summary>
    public bool HasDerivative(int uOrder, int vOrder) =>
        (uint)uOrder <= (uint)UDerivativeOrder && (uint)vOrder <= (uint)VDerivativeOrder && uOrder + vOrder <= 2;

    /// <summary>Returns the requested partial. Request explicit sides if the automatic derivative is unavailable.</summary>
    public Vector3d Derivative(int uOrder, int vOrder)
    {
        if ((uint)uOrder > 2 || (uint)vOrder > 2 || uOrder + vOrder > 2)
        { throw new ArgumentOutOfRangeException(nameof(uOrder), "Partial derivatives are available through total order two."); }
        if (!HasDerivative(uOrder, vOrder))
        { throw new InvalidOperationException("The partial is unavailable at this knot. Request an explicit side."); }
        return (uOrder, vOrder) switch
        {
            (0, 0) => Position,
            (1, 0) => u,
            (0, 1) => v,
            (2, 0) => uu,
            (1, 1) => uv,
            _ => vv
        };
    }
}
