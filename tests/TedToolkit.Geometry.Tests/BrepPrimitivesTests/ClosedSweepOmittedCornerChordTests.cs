using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class ClosedSweepOmittedCornerChordTests
{
    private const double HalfWidth = 1.999999;
    private static readonly Vector3d Axis = new(0, 0, 1);

    /// <summary>Covers the omitted inner corner chords and retains the analytic walls and their material volume.</summary>
    [Test]
    public async Task Should_cover_the_eight_omitted_corner_endpoints_of_a_closed_capless_sweep()
    {
        var body = BrepPrimitives.CreateSegmentedSweep(Section(), RoundedRectangle(), capEnds: false).Body;
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((32, 60, 28));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(2 * HalfWidth * (104 + 4 * Math.PI)).Within(1e-8);
        await Assert.That(body.Tolerance).IsEqualTo(Brep.DefaultTolerance);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var vertices = body.Vertices.ToArray();
        var covered = vertices.Where(vertex => vertex.Tolerance > 2e-6).ToArray();
        await Assert.That(covered.Length).IsEqualTo(8);
        var quarterChordZone = 2.2 * (2 - HalfWidth) * Math.Sqrt(2);
        foreach (var vertex in covered)
        {
            await Assert.That(vertex.Tolerance).IsEqualTo(quarterChordZone).Within(5e-13);
            var axisGap = double.Hypot(Math.Abs(vertex.Point.X) - 18, Math.Abs(vertex.Point.Y) - 8);
            await Assert.That(axisGap).IsLessThanOrEqualTo(2 - HalfWidth + 1e-13);
        }

        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(rebuilt.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    /// <summary>Leaves the result untouched when the closing seam contains an unrelated gap.</summary>
    [Test]
    public async Task Should_refuse_an_unrelated_gap_at_the_straight_terminal_seam()
    {
        const double seamGap = 5e-10;
        var body = BrepPrimitives.CreateSegmentedSweep(Section(), RoundedRectangle(seamGap), capEnds: false).Body;
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsFalse();

        var gaps = validation.ToleranceGaps!.Issues.ToArray();
        await Assert.That(gaps.Any(gap => Math.Abs(gap.Distance - seamGap) <= 1e-13)).IsTrue();
        await Assert.That(gaps.Any(gap => gap.Distance > 1e-6)).IsTrue();
        await Assert.That(body.Vertices.ToArray().Max(vertex => vertex.Tolerance)).IsLessThan(2e-6);
    }

    private static ICurve3d[] Section()
    {
        Point3d outer = new(0, -10 - HalfWidth, 0);
        Point3d inner = new(0, -10 + HalfWidth, 0);
        Point3d upperInner = inner with { Z = 1 };
        Point3d upperOuter = outer with { Z = 1 };
        return
        [
            new LineSegment3d(outer, inner), new LineSegment3d(inner, upperInner),
            new LineSegment3d(upperInner, upperOuter), new LineSegment3d(upperOuter, outer)
        ];
    }

    private static SweepPathSegment[] RoundedRectangle(double terminalX = 0)
    {
        // Adapts a_closed_sweep_whose_inner_edge_lies_on_the_corner_centres_is_a_solid
        // in solidcore-ops/tests/sweep.rs with a positive radius within the omitted corner band.
        return
        [
            Line(new(0, -10, 0), new(18, -10, 0)),
            Arc(new(18, -10, 0), new(18, -8, 0)),
            Line(new(20, -8, 0), new(20, 8, 0)),
            Arc(new(20, 8, 0), new(18, 8, 0)),
            Line(new(18, 10, 0), new(-18, 10, 0)),
            Arc(new(-18, 10, 0), new(-18, 8, 0)),
            Line(new(-20, 8, 0), new(-20, -8, 0)),
            Arc(new(-20, -8, 0), new(-18, -8, 0)),
            Line(new(-18, -10, 0), new(terminalX, -10, 0))
        ];
    }

    private static SweepPathSegment Line(Point3d start, Point3d end) => new(new LineSegment3d(start, end));

    private static SweepPathSegment Arc(Point3d start, Point3d center) =>
        new(new SweepPathRotation(start, center, Axis, Math.PI / 2));
}
