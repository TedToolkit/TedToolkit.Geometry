using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TangentLoftToPointTests
{
    private static readonly SegmentRecord[] Square =
    [
        new(new(0, 0, 0), new(10, 0, 0)), new(new(10, 0, 0), new(10, 10, 0)),
        new(new(10, 10, 0), new(0, 10, 0)), new(new(0, 10, 0), new(0, 0, 0)),
    ];

    [Test]
    [Arguments(5d, 5d, 6d)]
    [Arguments(8d, 3d, 6d)]
    [Arguments(14d, 5d, -6d)]
    public async Task Should_preserve_volume_and_tip_tangency_when_the_apex_is_offset(double x, double y, double height)
    {
        var apex = new Point3d(x, y, height);
        var record = BrepOperations.LoftToPointTangent(Square, apex);
        var body = BrepConverter.ToKernel(record, validateTopology: true);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(5);
        await Assert.That(BrepOperations.Measure(record, 1e-8).Volume).IsEqualTo(400).Within(1e-5);
        foreach (var face in body.Faces.ToArray().Where(face => face.Plane is null))
        {
            var surface = face.Surface;
            var chart = surface.ActiveSurfaceBounds;
            var (u, v) = (chart.U, chart.V);
            (Point2d Tip, Point2d Base, bool MeridianU)[] sides =
            [
                (new(u.Min, v.Midpoint), new(u.Max, v.Midpoint), true),
                (new(u.Max, v.Midpoint), new(u.Min, v.Midpoint), true),
                (new(u.Midpoint, v.Min), new(u.Midpoint, v.Max), false),
                (new(u.Midpoint, v.Max), new(u.Midpoint, v.Min), false),
            ];
            var side = sides.Single(side => surface.Evaluate(side.Tip.X, side.Tip.Y).OffsetFrom(apex).Length < 1e-10);
            var atTip = surface.EvaluateWithDerivatives(side.Tip.X, side.Tip.Y);
            var atBase = surface.EvaluateWithDerivatives(side.Base.X, side.Base.Y);
            var tangentAtTip = side.MeridianU ? atTip.DerivativeU : atTip.DerivativeV;
            var tangentAtBase = side.MeridianU ? atBase.DerivativeU : atBase.DerivativeV;
            await Assert.That(atTip.Point.OffsetFrom(apex).Length).IsLessThan(1e-10);
            await Assert.That(Math.Abs(tangentAtTip.Z)).IsLessThan(1e-10);
            await Assert.That(double.Hypot(tangentAtBase.X, tangentAtBase.Y)).IsLessThan(1e-10);
        }
    }

    [Test]
    public async Task Should_share_the_meridian_seam_when_one_closed_curve_supplies_the_base()
    {
        var apex = new Point3d(0, 0, 5);
        var body = BrepPrimitives.CreateTangentLoftToPoint([new Circle3d(Frame3d.Identity, 5)], apex);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(2);
        await Assert.That(body.Edges.Length).IsEqualTo(2);
        await Assert.That(body.Vertices.Length).IsEqualTo(2);
        await Assert.That(BrepOperations.Measure(BrepConverter.ToRecord(body), 1e-8).Volume)
            .IsEqualTo(Math.PI * 125 * (2d / 3)).Within(1e-5);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_loft_rational_half_arcs_and_mixed_arc_segment_profiles(bool half)
    {
        var body = BrepPrimitives.CreateTangentLoftToPoint(ReadRoundSection(half), new(0, 0, 5));
        var record = BrepConverter.ToRecord(body);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(half ? 4 : 3);
        var expected = Math.PI * 125 * (half ? 1d / 3 : 2d / 3);
        await Assert.That(BrepOperations.Measure(record, 1e-8).Volume).IsEqualTo(expected).Within(1e-5);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_use_straight_rulings_and_preserve_the_planar_side_of_a_mixed_section(bool half)
    {
        var body = BrepPrimitives.CreateRuledLoftToPoint(ReadRoundSection(half), new(0, 0, 10));
        var record = BrepConverter.ToRecord(body);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(half ? 4 : 3);
        await Assert.That(body.Faces.ToArray().Count(face => face.Plane is not null)).IsEqualTo(half ? 2 : 1);
        var expected = Math.PI * 250 * (half ? 1d / 6 : 1d / 3);
        await Assert.That(BrepOperations.Measure(record, 1e-8).Volume).IsEqualTo(expected).Within(1e-5);
    }

    [Test]
    public async Task Should_exchange_a_ruled_loft_on_a_portable_polygon()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["loft-apex-square"];
        var record = BrepOperations.LoftToPointRuled(Square, new(5, 5, 6));
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var measured = BrepOperations.Measure(record, 1e-8);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Faces.ToArray().All(face => face.Plane is not null)).IsTrue();
        await Assert.That(measured.Volume).IsEqualTo(native[3]).Within(1e-7);
        await Assert.That(measured.SurfaceArea).IsEqualTo(native[4]).Within(1e-7);
    }

    [Test]
    public async Task Should_reject_coplanar_apices_and_open_sections()
    {
        await Assert.That(() => BrepOperations.LoftToPointTangent(Square, new(5, 5, 0))).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.LoftToPointTangent(Square.AsSpan(0, 3), new(5, 5, 6))).Throws<ArgumentException>();
    }

    private static ICurve3d[] ReadRoundSection(bool half)
    {
        var rim = new Circle3d(Frame3d.Identity, 5);
        return half
            ? [new CircularArc3d(rim, 0, Math.PI / 2), new CircularArc3d(rim, Math.PI / 2, Math.PI),
                new LineSegment3d(new(-5, 0, 0), new(5, 0, 0))]
            : [new CircularArc3d(rim, 0, Math.PI), new CircularArc3d(rim, Math.PI, Math.Tau)];
    }
}
