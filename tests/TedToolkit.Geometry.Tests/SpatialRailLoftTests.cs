using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SpatialRailLoftTests
{
    [Test]
    public async Task Should_find_spatial_anchors_inside_a_curved_guide_with_an_authored_parameter_domain()
    {
        var rail = new BSplineCurve(2, [new(0, 0, 0), new(1, 0, 5), new(0, 0, 10)], [2, 2, 2, 9, 9, 9]);
        var locations = new[] { 3.33, 5.71, 8.09 };
        var sections = locations.Select(u => MakeSection(rail.Evaluate(u), planar: false)).ToArray();
        const double tolerance = .011;
        var result = BrepOperations.CreateSpatialRailLoft(sections, [CurveConverter.ToRecord(rail)], new(tolerance, MaximumWires: 65));
        var body = BrepConverter.ToKernel(result.Body, validateTopology: true);

        await Assert.That(result.RailBounds.Length).IsEqualTo(1);
        await Assert.That(result.RailBounds[0]).IsLessThanOrEqualTo(tolerance);
        for (var i = 0; i <= 12; i++)
        {
            var point = rail.Evaluate(double.Lerp(locations[0], locations[^1], i / 12d));
            var gap = double.PositiveInfinity;
            foreach (var face in body.Faces.ToArray())
                if (face.Surface.TryDropPoint(point, out var foot))
                    gap = Math.Min(gap, foot.Distance);
            await Assert.That(gap).IsLessThanOrEqualTo(result.RailBounds[0] + 1e-7);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_skin_portable_planar_ends_and_a_noncoplanar_section_with_ordered_or_reversed_guides(bool reverse)
    {
        var first = new LineSegment3d(new(0, 0, 0), new(0, 0, 10));
        var last = new LineSegment3d(new(10, 0, 0), new(10, 0, 10));
        if (reverse)
            first = new(first.End, first.Start);
        const double tolerance = .006;
        var result = BrepOperations.CreateSpatialRailLoft(
            [Section(0, planar: true), Section(5, planar: false), Section(10, planar: true)],
            [CurveConverter.ToRecord(first), CurveConverter.ToRecord(last)], new(tolerance, MaximumWires: 65));
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result.Body, validateTopology: true);

        await Assert.That(body.Faces.Length).IsEqualTo(3);
        await Assert.That(result.RailBounds.Length).IsEqualTo(2);
        await Assert.That(result.RailBounds.All(value => value >= 0 && value <= tolerance)).IsTrue();
        var samples = new[] { first, last };
        for (var r = 0; r < samples.Length; r++)
        for (var j = 0; j <= 8; j++)
        {
            var point = samples[r].Evaluate(j / 8d);
            var closest = double.PositiveInfinity;
            foreach (var face in body.Faces.ToArray())
                if (face.Surface.TryDropPoint(point, out var foot))
                    closest = Math.Min(closest, foot.Distance);
            await Assert.That(closest).IsLessThanOrEqualTo(result.RailBounds[r] + 1e-8);
        }
    }

    [Test]
    public async Task Should_refuse_a_missed_spatial_section_and_a_nonmonotone_rail_order()
    {
        var passing = CurveConverter.ToRecord(new LineSegment3d(new(0, 0, 0), new(0, 0, 10)));
        var missing = CurveConverter.ToRecord(new LineSegment3d(new(20, 0, 0), new(20, 0, 10)));
        await Assert.That(() => BrepOperations.CreateSpatialRailLoft([Section(0, false), Section(10, false)], [missing], new(.006)))
            .Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.CreateSpatialRailLoft([Section(0, false), Section(10, false), Section(5, false)],
            [passing], new(.006))).Throws<ArgumentException>();
    }

    private static SpatialRailLoftSectionRecord Section(double z, bool planar) => MakeSection(new(0, 0, z), planar);

    private static SpatialRailLoftSectionRecord MakeSection(Point3d anchor, bool planar)
    {
        Point3d[] points =
        [
            anchor,
            anchor.Along(new(3, 1, planar ? 0 : .75), 1),
            anchor.Along(new(7, -1, planar ? 0 : -.35), 1),
            anchor.Along(new(10, 0, 0), 1),
        ];
        ImmutableArray<CurveRecord> curves = [.. Enumerable.Range(0, points.Length - 1)
            .Select(i => CurveConverter.ToRecord(new LineSegment3d(points[i], points[i + 1])))];
        return new(curves, planar ? new(new(anchor.X, anchor.Y, anchor.Z), new(0, 0, 1)) : null);
    }
}
