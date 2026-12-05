# QuantumDynamixLib Alpha 2
Advanced computational geometry developer reference

## Sampling curves and meshing surfaces

Reference both matching SDK DLLs from a .NET 10 project. The application uses the public types in QuantumDynamixLib.dll and deploys QuantumDynamix.Mathematics.dll alongside it. Keep the XML files for IntelliSense. These examples are independent Program.cs files.

Spatial coordinates are in metres in a right-handed frame. Parameters remain in their authored units. Use `ArcLengthMap` and `SampleStations` when spacing should follow traveled length.

~~~csharp
using System;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Splines.Surfaces;

Vector3d[] arcPoints = [new(2, 0, 0), new(2, 2, 0), new(0, 2, 0)];
double w = Math.Sqrt(0.5);
var arc = SplineCurve3d.Clamped(arcPoints, 2, [1, w, 1]);
var polyline = SplineTessellation.Tessellate(arc, new(0.01));
Console.WriteLine($"{polyline.Stop}. Edges {polyline.Edges.Count}");

var cylinder = new SplineSurface3d(
    SplineSurfaceAxis.Clamped(3, 2), SplineSurfaceAxis.Clamped(2, 1),
    [..arcPoints, new Vector3d(2, 0, 3), new Vector3d(2, 2, 3),
     new Vector3d(0, 2, 3)], [1, w, 1, 1, w, 1]);
var surface = SplineTessellation.Tessellate(cylinder, new(0.02));
if (surface.Mesh is TriangleMesh3d mesh)
    Console.WriteLine($"{mesh.Triangles.Count} triangles");
~~~

Check `Stop` and unresolved regions before using a result as certified geometry. Keep sided limits at full knots. A surface triangle certificate covers points between mesh vertices. A normal-angle limit also requires regular normals throughout the cell. Open mesh boundaries and duplicated UV seams can be intentional.

## Track geometry and FP32 transfer

Station coordinates are heartline metres. Section coordinates are X forward, Y left, and Z up. This custom section combines two rail boundaries, a box spine, and an instanced tie. Bank and rail offsets come from the physical geometry. The same style can use other authored profiles or repeated components.

~~~csharp
using System;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Math.Functions;
using QuantumDynamix.Splines.Curves;
using QuantumDynamix.Track;

var path = SplineCurve3d.Clamped([Vector3d.Zero, new(20, 0, 0)], 1);
var heart = new HeartlineTrack(path, Vector3d.UnitZ,
    TrackOffsetProfile.Constant(default, 21));
var section = new RailCrossSection([TrackProfiles.Circle(0.1)]);
RailDefinition Rail(string id, double y) => new(id,
    TrackOffsetProfile.Constant(new(0, y, 0), 21), section,
    new CustomFunction(0, 21, (_, _) => new(0)));
var physical = new RailGeometry(heart, new([Rail("L", 1), Rail("R", -1)]),
    new(1e-8, 1e-7, 1e-7, 1e-7, 1e-10, 1e-8));

var tie = new TriangleMesh3d(
    [new(new(0, -1.2, 0)), new(new(0.2, -1.2, 0)),
     new(new(0, 1.2, 0)), new(new(0.2, 1.2, 0))],
    [new(0, 1, 2), new(1, 3, 2)]);
var style = new TrackMeshDefinition([new("left", "L"), new("right", "R"),
    new("spine", profile: TrackProfiles.Box(0.5, 0.6))],
    [new("ties", tie, 2.5, localOffset: new(0, 0, -0.2))]);
var session = new TrackMeshSession();
var result = session.Build(1, physical, style,
    [new("main", 0, physical.HeartlineLength)], new(new(0.01), 1, 0.02));
if (result.Snapshot is TrackMeshSnapshot snapshot)
    foreach (var chunk in snapshot.Chunks)
        if (chunk.Mesh is TriangleMesh3d mesh)
            Console.WriteLine(mesh.ToLocalFloat32(Vector3d.Zero)
                .RoundingErrorUpperBound);
~~~

Use increasing revisions and stable IDs. Supply an immutable input revision only when its geometry and callbacks are frozen. A track sweep has observed error by default. Uncertified cells remain visible in diagnostics. Keep the source FP64 mesh and use an origin near the geometry when creating local FP32 buffers.

## Measurements, spatial queries, and clearance

The BVH indexes conservative boxes. It supplies candidate IDs and nearest-box bounds. Use the narrow-phase query to establish distances to spline geometry. A complete closest-point search supplies lower and upper bounds whose gap meets the requested distance tolerance.

~~~csharp
using System;
using System.Linq;
using QuantumDynamix.Geometry;
using QuantumDynamix.Math;
using QuantumDynamix.Splines.Curves;

var curve = SplineCurve3d.Clamped([Vector3d.Zero, new(10, 0, 0)], 1);
var bounds = SplineMeasurements.Bounds(curve);
var index = new SpatialIndex3d<GeometryRegion>(bounds.Regions
    .Select((r, i) => new SpatialItem<GeometryRegion>(i, r.Bounds, r.Region)));
var support = new ClearanceObstacle("support",
    new(new(2, 2, 0), new(3, 3, 1)));

Span<long> candidates = stackalloc long[8];
var overlaps = index.QueryOverlaps(support.SolidBox.Expand(3), candidates);
var closest = SplineProximity.ClosestPoint(curve, new(3, 2, 0), 1e-6);
Console.WriteLine($"{overlaps.Total} candidate spans. Gap {closest.UpperBound}");

var sweep = new ClearanceSweep("track", curve, ClearanceEnvelope.Sphere(0.5));
var result = GeometricClearance.Screen(sweep, support, new(0.2, 0.01, 1e-6));
Console.WriteLine($"{result.Status}. Margin at least {result.MarginLowerBound}");
~~~

Integration error for length and area is estimated. The toleranced intersection APIs retain possible roots and distinguish exact proofs from proximity witnesses. Check `UnresolvedRegions` before using partial search results. Static clearance uses conservative full-span sweep bounds and explicit per-pair exclusions. Its uncertainty allowance is in metres. It does not qualify articulated motion or certify safety.

Public API entry points

- SplineCurveEditing and AffineTransform3d for immutable editing and transforms.
- SplineSurfaceAxis, SplineSurface3d, and SurfaceGeometry for tensor splines.
- SplineTessellation, TriangleMesh3d, and TrackMeshSession for geometry.
- SplineMeasurements, SpatialIndex3d<T>, SplineProximity, and GeometricClearance for analysis.
