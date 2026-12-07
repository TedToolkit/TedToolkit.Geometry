using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class MeshEditGeometryTests
{
    private static readonly double[] Placement =
        [-2, .25, 0, 0, .5, 3, .125, 0, 0, .75, 1.5, 0, 4, -1, 7, 1];
    private static readonly double[] Tiny =
        [1e-8, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
    private static readonly double[] ZeroColumn =
        [0, 2, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
    private static readonly double[] ZeroRow =
        [0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
    private static readonly Coordinate3 Point = new(2, 4, 6);
    private static readonly Coordinate3 Shape = new(8, 2, 4);
    private static readonly Coordinate3 Reference = new(4, 2, 2);

    [Test]
    public async Task Should_match_native_weighted_shape_delta_affine_units_and_winding()
    {
        var native = await ReadNative();
        await Assert.That(MeshEditOperations.TryDeform(Point, Shape, Reference, .5, out var moved)).IsTrue();
        await Assert.That(MeshEditOperations.TryDeform(Point, Shape, Reference, -.75, out var opposite)).IsTrue();
        await Assert.That(MeshEditOperations.TryPlace(Placement, Point, .01, out var placed)).IsTrue();
        await Assert.That(MeshEditOperations.TryReversesWinding(Placement, 1e-6, out var reverse)).IsTrue();
        await Assert.That(MeshEditOperations.TryReversesWinding(Tiny, 1e-8, out var preserve)).IsTrue();
        await SplineSpaceTests.Match([.. Values(moved), .. Values(opposite), .. Values(placed), Flag(reverse), Flag(preserve)],
            native["mesh-placement"], "affine mesh placement");
        await Assert.That(moved).IsEqualTo(new Coordinate3(4, 4, 7));
        await Assert.That(placed).IsEqualTo(new Coordinate3(.02, .16, .165));
    }

    [Test]
    public async Task Should_match_native_inclusive_plane_snaps_crossings_and_strict_mirror_seam()
    {
        var native = await ReadNative();
        var negative = MeshEditOperations.SnapToPlane(new(-.001, 2, 3), MeshCoordinateAxis.X, .001);
        var positive = MeshEditOperations.SnapToPlane(new(.001, 2, 3), MeshCoordinateAxis.X, .001);
        var outside = MeshEditOperations.SnapToPlane(new(.002, 2, 3), MeshCoordinateAxis.X, .001);
        await Assert.That(MeshEditOperations.TryGetPlaneCrossing(new(-1, 2, 3), new(3, 6, 3), MeshCoordinateAxis.X, out var acrossX)).IsTrue();
        await Assert.That(MeshEditOperations.TryGetPlaneCrossing(new(3, 6, 1), new(1, 2, -3), MeshCoordinateAxis.Z, out var acrossZ)).IsTrue();
        await SplineSpaceTests.Match([.. Values(negative), .. Values(positive), .. Values(outside),
            .. Values(acrossX), .. Values(acrossZ)], native["mesh-plane-points"], "mesh plane intersections");
        var inside = MeshEditOperations.Mirror(new(2, -.0009, 4), MeshCoordinateAxis.Y, .001);
        var boundary = MeshEditOperations.Mirror(new(2, -.001, 4), MeshCoordinateAxis.Y, .001);
        var invalid = MeshEditOperations.Mirror(new(2, -1, 4), (MeshCoordinateAxis)3, .001);
        await SplineSpaceTests.Match([.. Values(inside.Point), Flag(inside.Merged), .. Values(boundary.Point), Flag(boundary.Merged),
            .. Values(invalid.Point), Flag(invalid.Merged)], native["mesh-mirror"], "mesh mirror seam");
        await Assert.That(acrossX.X).IsEqualTo(0);
        await Assert.That(acrossZ.Z).IsEqualTo(0);
        await Assert.That(negative).IsEqualTo(positive);
        await Assert.That(inside.Point.Y).IsEqualTo(0);
        await Assert.That(boundary.Merged).IsFalse();
    }

    [Test]
    public async Task Should_match_native_thresholds_and_measure_the_distances_in_a_sheared_frame()
    {
        var native = await ReadNative();
        var transform = Transform3d.FromRowVectorMatrix(Placement);
        var values = new double[6];
        const double distance = .005;
        for (var i = 0; i < 3; i++)
        {
            var axis = (MeshCoordinateAxis)i;
            await Assert.That(MeshEditOperations.TryGetMirrorSeamLimit(Placement, axis, distance, out var seam)).IsTrue();
            await Assert.That(MeshEditOperations.TryGetPlaneSnapLimit(Placement, axis, distance, out var snap)).IsTrue();
            values[2 * i] = seam;
            values[2 * i + 1] = snap;

            var positive = i switch { 0 => new Point3d(seam, 0, 0), 1 => new(0, seam, 0), _ => new(0, 0, seam) };
            var negative = MeshEditGeometry3d.Mirror(positive, axis, seam).Point;
            var pair = transform.Transform(positive).OffsetFrom(transform.Transform(negative)).Length;
            await Assert.That(Math.Abs(pair - distance)).IsLessThan(1e-12);
            var direction = new Vector3d(Placement[i], Placement[4 + i], Placement[8 + i]);
            var variation = transform.Transform(direction.Scale(distance / direction.Length));
            var actualSnap = i switch { 0 => variation.X, 1 => variation.Y, _ => variation.Z };
            await Assert.That(Math.Abs(actualSnap - snap)).IsLessThan(1e-12);
        }
        await SplineSpaceTests.Match(values, native["mesh-affine-thresholds"], "affine plane thresholds");
    }

    [Test]
    public async Task Should_match_native_mesh_input_refusals()
    {
        var native = await ReadNative();
        await SplineSpaceTests.Match([
            Flag(!MeshEditOperations.TryReversesWinding(Tiny, 1e-7, out _)),
            Flag(!MeshEditOperations.TryReversesWinding(Placement, double.NaN, out _)),
            Flag(!MeshEditOperations.TryReversesWinding(ZeroRow, 1e-7, out _)),
            Flag(!MeshEditOperations.TryDeform(Point, Shape, Reference, double.NaN, out _)),
            Flag(!MeshEditOperations.TryPlace(Placement, Point, double.MaxValue, out _)),
            Flag(!MeshEditOperations.TryGetPlaneCrossing(new(0, 1, 0), new(0, 2, 0), MeshCoordinateAxis.X, out _)),
            Flag(!MeshEditOperations.TryGetPlaneCrossing(new(0, 1, 0), new(0, 2, 0), (MeshCoordinateAxis)3, out _)),
            Flag(!MeshEditOperations.TryGetPlaneSnapLimit(Placement, MeshCoordinateAxis.X, double.NaN, out _)),
            Flag(!MeshEditOperations.TryGetPlaneSnapLimit(Placement, MeshCoordinateAxis.X, -1, out _)),
            Flag(!MeshEditOperations.TryGetPlaneSnapLimit(Placement, (MeshCoordinateAxis)3, 0, out _)),
            Flag(!MeshEditOperations.TryGetPlaneSnapLimit(ZeroColumn, MeshCoordinateAxis.X, .005, out _)),
            Flag(!MeshEditOperations.TryGetMirrorSeamLimit(ZeroRow, MeshCoordinateAxis.X, .005, out _)),
        ], native["mesh-refusals"], "mesh input refusals");
    }

    private static double[] Values(Coordinate3 p) => [p.X, p.Y, p.Z];
    private static double Flag(bool value) => value ? 1 : 0;
    internal static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("mesh_edit_and_polyline_runs", "TEDTOOLKIT_MESH_EDIT_AND_POLYLINE_RUNS_REFERENCE");
}
