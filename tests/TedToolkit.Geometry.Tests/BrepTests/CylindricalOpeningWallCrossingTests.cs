using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class CylindricalOpeningWallCrossingTests
{
    [Test]
    [Arguments(-2)]
    [Arguments(2)]
    public async Task Should_bound_where_each_inset_planar_wall_meets_a_tangent_half_cylinder(double y)
    {
        var source = CreateStadium();
        var record = BrepConverter.ToRecordWithRadialUses(source);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record);
        var opening = new BrepFaceId(Array.FindIndex(body.Faces.ToArray(), face =>
            face.Surface.RecognizeAnalyticSupport(0) is CylinderSurface3d { Frame.Origin.X: > 5 }));
        var edge = body.GetFaceEdgeIds(opening).Single(id =>
        {
            var shared = body.GetEdge(id);
            var first = shared.Curve.Evaluate(shared.Interval.Min);
            var last = shared.Curve.Evaluate(shared.Interval.Max);
            return Math.Abs(first.Y - y) < 1e-8 && Math.Abs(last.Z - first.Z) > 1;
        });

        await Assert.That(body.IsManifoldSolid).IsTrue();
        var crossing = BrepOperations.GetCylindricalOpeningWallCrossing(record, opening, edge, .5);
        await Assert.That(crossing).IsNotNull();
        await Assert.That(crossing!.Value).IsGreaterThanOrEqualTo(Math.Sqrt(2));
        await Assert.That(crossing.Value).IsEqualTo(Math.Sqrt(2)).Within(1e-8);
        await Assert.That(body.GetCylindricalOpeningWallCrossing(opening, edge, 2)).IsNull();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_extend_both_planar_walls_until_they_meet_the_cylindrical_opening(bool transform)
    {
        const double radius = 2;
        const double length = 8;
        const double height = 3;
        const double wall = .5;
        var source = CreateStadium();
        var opening = new BrepFaceId(Array.FindIndex(source.Faces.ToArray(), face =>
            face.Surface.RecognizeAnalyticSupport(0) is CylinderSurface3d { Frame.Origin.X: > 5 }));
        if (transform)
            source = source.Transform(new(new(11, -3, 8), new(0, 1, 0), new(0, 0, 1)));
        var body = BrepConverter.ToRecordWithRadialUses(source);
        var result = BrepOperations.ShellWithHistory(body, -wall, [opening]);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var shell = BrepConverter.ToKernel(result.Body);
        result.History.ValidateCounts(new(shell.Faces.Length, shell.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);

        var inner = radius - wall;
        var outerArea = 2 * radius * length + Math.PI * radius * radius;
        var openEndArea = inner * Math.Sqrt(radius * radius - inner * inner) + radius * radius * Math.Asin(inner / radius);
        var cavityArea = Math.PI * inner * inner / 2 + 2 * inner * length + openEndArea;
        await Assert.That(shell.IsManifoldSolid).IsTrue();
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(shell.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(shell.GetVolume(1e-8)).IsEqualTo(height * outerArea - (height - 2 * wall) * cavityArea).Within(1e-5);
        await Assert.That(result.History.Faces.Count(face =>
            face.Origins.Contains(BrepHistoryFaceOrigin.Face(0, opening.Index)))).IsEqualTo(1);
        await Assert.That(result.History.Faces.Count(face => face.Origins.Any(origin => origin.Kind == BrepHistoryFaceOriginKind.Offset)))
            .IsEqualTo(5);
        if (!transform)
        {
            var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(result.Body,
                new BrepTessellationOptions(.03, maximumEdgeLength: 2)));
            await Assert.That(mesh.OpenEdges).IsEqualTo(0);
            await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        }
    }

    [Test]
    [Arguments(30d, false)]
    [Arguments(75d, true)]
    public async Task Should_require_room_before_the_end_of_a_partial_cylinder(double sweepDegrees, bool clears)
    {
        const double radius = 2;
        var arc = new CircularArc3d(new Circle3d(Frame3d.Identity, radius), -Math.PI / 2,
            (sweepDegrees - 90) * Math.PI / 180).ToBSplineCurve();
        var first = arc.Evaluate(arc.DomainStart);
        var end = arc.Evaluate(arc.DomainEnd);
        Point3d corner = new(-4, -radius, 0);
        var body = BrepPrimitives.CreateLinearSweep(
        [
            new LineSegment3d(corner, first).ToBSplineCurve(), arc,
            new LineSegment3d(end, corner).ToBSplineCurve(),
        ], new(0, 0, 1), 3);
        var opening = new BrepFaceId(Array.FindIndex(body.Faces.ToArray(), face =>
            face.Surface.RecognizeAnalyticSupport(0) is CylinderSurface3d));
        var rim = body.GetFaceEdgeIds(opening).Single(id =>
        {
            var edge = body.GetEdge(id);
            var point = edge.Curve.Evaluate(edge.Interval.Min);
            var other = edge.Curve.Evaluate(edge.Interval.Max);
            return double.Hypot(point.X - first.X, point.Y - first.Y) < 1e-8 && Math.Abs(point.Z - other.Z) > 1;
        });
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();

        var reach = BrepOperations.GetCylindricalOpeningWallCrossing(record, opening, rim, .5);
        if (clears)
            await Assert.That(reach ?? double.NaN).IsEqualTo(Math.Sqrt(2)).Within(1e-8);
        else
            await Assert.That(reach).IsNull();
    }

    private static Brep CreateStadium()
    {
        const double length = 8;
        const double radius = 2;
        var right = new Circle3d(Frame3d.Identity.Translate(new(length, 0, 0)), radius);
        var left = new Circle3d(Frame3d.Identity, radius);
        return BrepPrimitives.CreateLinearSweep(
        [
            new LineSegment3d(new(0, -radius, 0), new(length, -radius, 0)).ToBSplineCurve(),
            new CircularArc3d(right, -Math.PI / 2, Math.PI / 2).ToBSplineCurve(),
            new LineSegment3d(new(length, radius, 0), new(0, radius, 0)).ToBSplineCurve(),
            new CircularArc3d(left, Math.PI / 2, 3 * Math.PI / 2).ToBSplineCurve(),
        ], new(0, 0, 1), 3);
    }
}
