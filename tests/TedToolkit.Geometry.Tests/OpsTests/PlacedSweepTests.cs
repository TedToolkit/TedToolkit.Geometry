using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PlacedSweepTests
{
    private static readonly CircleRecord Section = new(new(0, .25, .1), new(0, 1, 0), new(0, 0, 1), .35);
    private static readonly Vector3d Up = new(0, 0, 1);

    [Test]
    [Arguments("straight-follow", SweepTransport.Follow, true)]
    [Arguments("straight-translate", SweepTransport.Translate, false)]
    [Arguments("straight-upright", SweepTransport.Upright, true)]
    [Arguments("weak-straight", SweepTransport.Follow, true)]
    [Arguments("arc-single", SweepTransport.Follow, true)]
    [Arguments("arc-pair", SweepTransport.Follow, true)]
    [Arguments("arc-closed", SweepTransport.Follow, true)]
    [Arguments("mixed", SweepTransport.Follow, true)]
    [Arguments("translate-spline", SweepTransport.Translate, true)]
    [Arguments("translate-mixed", SweepTransport.Translate, true)]
    [Arguments("translate-kink", SweepTransport.Translate, false)]
    [Arguments("follow-planar", SweepTransport.Follow, true)]
    [Arguments("follow-spatial", SweepTransport.Follow, true)]
    [Arguments("follow-closed", SweepTransport.Follow, true)]
    [Arguments("upright-spatial", SweepTransport.Upright, true)]
    [Arguments("upright-arc", SweepTransport.Upright, true)]
    public async Task Should_match_native_routes_body_and_placements(string name, SweepTransport transport, bool cap)
    {
        var native = await ReadRow(name);
        await Assert.That(native[0]).IsEqualTo(1d);
        var (record, placements, route) = BrepOperations.SweepPlaced([Section], Path(name), transport, cap,
            upDirection: transport == SweepTransport.Upright ? Up : null);
        await Assert.That(route).IsEqualTo((SweepRoute)(int)native[1]);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(cap);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[4]);
        var measures = BrepOperations.Measure(record, 1e-7);
        await Assert.That(measures.SurfaceArea).IsEqualTo(native[5]).Within(5e-5);
        await Assert.That(measures.Volume).IsEqualTo(native[6]).Within(5e-5);
        var bounds = body.GetBounds(BrepBoundsMode.Tight);
        await Assert.That(bounds.Min.OffsetFrom(new(native[7], native[8], native[9])).Length).IsLessThan(5e-6);
        await Assert.That(bounds.Max.OffsetFrom(new(native[10], native[11], native[12])).Length).IsLessThan(5e-6);

        var offset = 13;
        foreach (var pose in new[] { placements.Start, placements.Middle, placements.End })
            foreach (var value in new[] { pose.Origin.OffsetFrom(default), pose.XAxis, pose.YAxis, pose.ZAxis })
            {
                var vector = new Vector3d(native[offset], native[offset + 1], native[offset + 2]);
                await Assert.That(value.Subtract(vector).Length).IsLessThan(2e-11);
                offset += 3;
            }
        await Assert.That(offset).IsEqualTo(native.Length);
    }

    [Test]
    [Arguments("unproved-follow", SweepTransport.Follow, SweepPathCheck.Gap)]
    [Arguments("unproved-translate", SweepTransport.Translate, SweepPathCheck.Gap)]
    [Arguments("disjoint", SweepTransport.Follow, SweepPathCheck.Gap)]
    [Arguments("closure-gap", SweepTransport.Translate, SweepPathCheck.Open)]
    public async Task Should_report_the_unproved_or_missing_join(string name, SweepTransport transport, SweepPathCheck comparison)
    {
        var native = await ReadRow(name);
        await Assert.That(native[0]).IsEqualTo(0d);
        SweepPathException? failure = null;
        try
        {
            BrepOperations.SweepPlaced([Section], Path(name), transport, capEnds: false);
        }
        catch (SweepPathException exception)
        {
            failure = exception;
        }
        if (failure is null)
            throw new InvalidOperationException("Expected path validation to refuse the sweep.");
        await Assert.That(failure.Check).IsEqualTo(comparison);
        await Assert.That(failure.PieceIndex).IsEqualTo((int)native[2]);
        if (native[1] == 1)
        {
            await Assert.That(failure.Check).IsEqualTo((SweepPathCheck)(int)native[3]);
            await Assert.That(failure.Verdict).IsEqualTo(ToleranceVerdict.Undecided);
        }
    }

    [Test]
    public async Task Should_validate_the_up_direction_before_straight_dispatch()
    {
        var native = await ReadRow("straight-up-invalid");
        await Assert.That(native.SequenceEqual([0d, 0d])).IsTrue();
        Action invalid = () => BrepOperations.SweepPlaced([Section], Path("straight-up-invalid"), SweepTransport.Upright,
            upDirection: new(double.NaN, 0, 0));
        await Assert.That(invalid).Throws<ArgumentException>();
    }

    [Test]
    [Arguments("upright-start-parallel")]
    [Arguments("upright-interior-parallel")]
    public async Task Should_refuse_a_curved_upright_path_parallel_to_up(string name)
    {
        var native = await ReadRow(name);
        await Assert.That(native.SequenceEqual([0d, 3d])).IsTrue();
        Action invalid = () => BrepOperations.SweepPlaced([Section], Path(name), SweepTransport.Upright,
            capEnds: false, upDirection: new(1, 0, 0));
        await Assert.That(invalid).Throws<NotSupportedException>();
    }

    private static SweepCurveRange[] Path(string name) => name switch
    {
        "straight-follow" or "straight-translate" or "straight-upright" or "straight-up-invalid" =>
            [Line(new(10, 0, 0), new(12, 0, 0)), Line(new(12, 0, 0), new(15, 0, 0))],
        "weak-straight" => [Line(default, new(2, 1e-9, 0)), Line(new(2, 1e-9, 0), new(4, 0, 0))],
        "arc-single" or "upright-arc" => [Arc(0, 0, Math.PI / 2)],
        "arc-pair" => [Arc(0, 0, Math.PI / 2), Arc(0, Math.PI / 2, Math.PI)],
        "arc-closed" => [Arc(0, 0, Math.Tau)],
        "mixed" or "translate-mixed" => [Line(default, new(4, 0, 0)), Arc(4, 0, .75)],
        "translate-spline" or "follow-planar" => [Bezier(default, new(2, 1, .5), new(5, 3, 1))],
        "follow-spatial" or "upright-spatial" or "upright-start-parallel" => [Bezier(default, new(2, 0, 0), new(4, 2, 1), new(6, 3, 0))],
        "follow-closed" => [Bezier(default, new(4, 0, 0), new(6, 6, 2), new(-4, 6, 4), new(-4, 0, 0), default)],
        "upright-interior-parallel" => [Bezier(default, new(2, 1, 0), new(4, 0, 0))],
        "translate-kink" => [Line(default, new(2, 0, 0)), Line(new(2, 0, 0), new(4, 1, 0))],
        "unproved-follow" or "unproved-translate" => [Line(new(-2, 0, 0), default), Line(new(1e-9, 0, 0), new(2, 0, 0))],
        "disjoint" => [Line(default, new(2, 0, 0)), Line(new(2.01, 0, 0), new(4, 0, 0))],
        "closure-gap" => [new(new SplineCurveRecord(3, [default, new(2, 0, 0), new(2, 2, 0), new(5e-7, 0, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1], []), 0, 1)],
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static SweepCurveRange Arc(double x, double start, double end) =>
        new(new CircleRecord(new(x, 2, 0), new(0, -1, 0), new(1, 0, 0), 2), start, end);

    private static SweepCurveRange Line(Coordinate3 start, Coordinate3 end) => new(new SegmentRecord(start, end), 0, 1);

    private static SweepCurveRange Bezier(params Coordinate3[] points) => new(new SplineCurveRecord(points.Length - 1,
        [.. points], [.. Enumerable.Repeat(0d, points.Length), .. Enumerable.Repeat(1d, points.Length)], []), 0, 1);

    private static async Task<double[]> ReadRow(string name) => (await CurvatureSampleReference.Read())["sweep-placed-" + name];
}
