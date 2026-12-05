using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using QuantumDynamix.Math;

namespace QuantumDynamix.Geometry;

/// <summary>Stable identity of one geometry component within a caller-authored region.</summary>
public readonly record struct GeometryChunkId(string Region, string Component, int Part = 0);

/// <summary>Texture coordinates with dimensionless U and V.</summary>
public readonly record struct MeshUv(double U, double V);

/// <summary>Tangent direction and bitangent sign, with bitangent = sign × (normal cross tangent).</summary>
public readonly record struct MeshTangent(Vector3d Direction, int Handedness);

/// <summary>One FP64 vertex with optional normal, tangent, UV, and linear RGB attributes.</summary>
public readonly record struct MeshVertex3d(Vector3d Position, Vector3d? Normal = null, MeshTangent? Tangent = null,
    MeshUv? TextureCoordinate = null, Vector3d? Color = null);

/// <summary>Three counterclockwise vertex indices as viewed from the normal side, plus a caller-defined material group.</summary>
public readonly record struct MeshTriangle(int A, int B, int C, int MaterialGroup = 0);

/// <summary>Mesh diagnostics. Open boundary edges are valid for an open mesh.</summary>
public readonly record struct MeshValidation(int DegenerateTriangles, int BoundaryEdges, int NonManifoldEdges,
    int InconsistentWindingEdges, int UnresolvedTriangles)
{
    /// <summary>Indicates regular triangles and consistent manifold incidence, permitting intentional open edges.</summary>
    public bool IsValidOpenMesh => DegenerateTriangles == 0 && NonManifoldEdges == 0
        && InconsistentWindingEdges == 0 && UnresolvedTriangles == 0;
}

/// <summary>Immutable indexed FP64 triangles in a right-handed coordinate system, with positions in metres.</summary>
public sealed class TriangleMesh3d
{
    private readonly MeshVertex3d[] vertices;
    private readonly MeshTriangle[] triangles;

    /// <summary>Copies vertex and triangle data and validates index and attribute ranges.</summary>
    public TriangleMesh3d(IEnumerable<MeshVertex3d> vertices, IEnumerable<MeshTriangle> triangles,
        GeometryChunkId? chunkId = null)
        : this(Copy(vertices), Copy(triangles), chunkId) { }

    internal TriangleMesh3d(MeshVertex3d[] vertices, MeshTriangle[] triangles, GeometryChunkId? chunkId)
    {
        this.vertices = vertices;
        this.triangles = triangles;
        ChunkId = chunkId;
        Vertices = Array.AsReadOnly(vertices);
        Triangles = Array.AsReadOnly(triangles);
        AxisAlignedBox3d? box = null;
        foreach (var v in vertices)
        {
            if (v.Normal == Vector3d.Zero || v.Tangent is MeshTangent t
                && (t.Direction == Vector3d.Zero || t.Handedness is not (-1 or 1) || !v.Normal.HasValue)
                || v.TextureCoordinate is MeshUv uv && (!double.IsFinite(uv.U) || !double.IsFinite(uv.V)))
            { throw new ArgumentException("Vertex attributes must be finite with valid directions and handedness."); }
            var point = new AxisAlignedBox3d(v.Position, v.Position);
            box = box?.Union(point) ?? point;
        }
        Bounds = box;
        foreach (var triangle in triangles)
        {
            if ((uint)triangle.A >= (uint)vertices.Length || (uint)triangle.B >= (uint)vertices.Length ||
                (uint)triangle.C >= (uint)vertices.Length)
            { throw new ArgumentOutOfRangeException(nameof(triangles), "A triangle index is outside the mesh."); }
        }
    }

    /// <summary>Gets the immutable vertex buffer.</summary>
    public IReadOnlyList<MeshVertex3d> Vertices { get; }

    /// <summary>Gets the immutable triangle index and material buffer.</summary>
    public IReadOnlyList<MeshTriangle> Triangles { get; }

    /// <summary>Gets the vertex bounds, or null for an empty mesh.</summary>
    public AxisAlignedBox3d? Bounds { get; }

    /// <summary>Gets the caller or generator's chunk identity, if supplied.</summary>
    public GeometryChunkId? ChunkId { get; }

    /// <summary>Checks zero-area triangles, edge incidence, and winding. Intentional seams can use separate indices.</summary>
    public MeshValidation Validate()
    {
        var edges = new Dictionary<(int Low, int High), (int Count, int Balance)>();
        int degenerate = 0;
        int unresolved = 0;
        foreach (var t in triangles)
        {
            try
            {
                Vector3d a = vertices[t.B].Position - vertices[t.A].Position;
                Vector3d b = vertices[t.C].Position - vertices[t.A].Position;
                if (a == Vector3d.Zero || b == Vector3d.Zero || Vector3d.Cross(a.Normalized(), b.Normalized()) == Vector3d.Zero)
                { degenerate++; continue; }
            }
            catch (ArithmeticException) { unresolved++; continue; }
            catch (ArgumentOutOfRangeException) { unresolved++; continue; }
            Add(t.A, t.B);
            Add(t.B, t.C);
            Add(t.C, t.A);
        }
        return new(degenerate, edges.Values.Count(x => x.Count == 1), edges.Values.Count(x => x.Count > 2),
            edges.Values.Count(x => x.Count == 2 && x.Balance != 0), unresolved);

        void Add(int a, int b)
        {
            var key = a < b ? (a, b) : (b, a);
            var value = edges.GetValueOrDefault(key);
            edges[key] = (value.Count + 1, value.Balance + (a < b ? 1 : -1));
        }
    }

    /// <summary>Reverses all triangle and normal orientations, preserving vertex positions and material groups.</summary>
    public TriangleMesh3d ReverseWinding() => new(vertices.Select(v => v with
    {
        Normal = v.Normal.HasValue ? -v.Normal.Value : null,
        Tangent = v.Tangent is MeshTangent t ? t with { Handedness = -t.Handedness } : null
    }).ToArray(), triangles.Select(t => new MeshTriangle(t.A, t.C, t.B, t.MaterialGroup)).ToArray(), ChunkId);

    /// <summary>Converts positions to FP32 relative to a caller-chosen FP64 origin, reporting a conservative error bound.</summary>
    public LocalMeshBuffer ToLocalFloat32(Vector3d origin)
    {
        var positions = new Vector3[vertices.Length];
        double upper = 0;
        for (int i = 0; i < positions.Length; i++)
        {
            Vector3d p = vertices[i].Position;
            Vector3d relative = p - origin;
            Vector3 floatPoint = new((float)relative.X, (float)relative.Y, (float)relative.Z);
            if (!float.IsFinite(floatPoint.X) || !float.IsFinite(floatPoint.Y) || !float.IsFinite(floatPoint.Z))
            { throw new ArithmeticException("A local position exceeds the finite FP32 range."); }
            positions[i] = floatPoint;
            EnclosedVector residual = EnclosedVector.Point(p) - EnclosedVector.Point(origin) -
                EnclosedVector.Point(new(floatPoint.X, floatPoint.Y, floatPoint.Z));
            upper = System.Math.Max(upper, residual.Norm().High);
        }
        return new(this, origin, Array.AsReadOnly(positions), upper);
    }

    private static T[] Copy<T>(IEnumerable<T> source)
    {
        ArgumentNullException.ThrowIfNull(source);
        return source.ToArray();
    }
}

/// <summary>Immutable local FP32 positions with authoritative FP64 mesh and attributes retained separately.</summary>
public sealed class LocalMeshBuffer
{
    internal LocalMeshBuffer(TriangleMesh3d source, Vector3d origin, IReadOnlyList<Vector3> positions, double upperBound)
    { Source = source; Origin = origin; Positions = positions; RoundingErrorUpperBound = upperBound; }

    /// <summary>Gets the authoritative FP64 mesh, indices, and attributes.</summary>
    public TriangleMesh3d Source { get; }

    /// <summary>Gets the FP64 world-space origin.</summary>
    public Vector3d Origin { get; }

    /// <summary>Gets the local FP32 positions in the same index order as the source.</summary>
    public IReadOnlyList<Vector3> Positions { get; }

    /// <summary>Gets the conservative maximum position representation error in metres, before application-side transforms.</summary>
    public double RoundingErrorUpperBound { get; }
}
