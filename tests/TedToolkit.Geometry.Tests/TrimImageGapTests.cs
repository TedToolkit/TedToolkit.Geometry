using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class TrimImageGapTests
{
    private static readonly PlanarSurface3d Plane = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly Bounds2d Domain = new(0, 0, 1, 1);

    [Test]
    [Arguments("speed", .0003, .0003008)]
    [Arguments("backtrack", .0001, .0001003)]
    [Arguments("short", .0001004987562112, .0001008)]
    [Arguments("drop-jump", .0002, .0004)]
    [Arguments("bow", .029154759, .0293)]
    public async Task Should_bound_both_directions_against_the_pinned_trim_image(string name, double physicalGap, double limit)
    {
        var native = (await CurvatureSampleReference.Read())[$"trim-image-gap-{name}"];
        var (curve, guide) = Fixture(name);
        var surface = Plane.CreatePatch(Domain);
        var certified = curve.TryBoundTrimImageGap(guide, surface, out var bound, resolution: 1e-9);
        await Assert.That(native[2]).IsEqualTo(1d);
        await Assert.That(certified).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(physicalGap - 1e-12);
        await Assert.That(bound).IsLessThanOrEqualTo(limit);
        if (name == "drop-jump")
            await Assert.That(bound).IsLessThanOrEqualTo(native[3]);
        else
            await Assert.That(bound).IsEqualTo(native[3]).Within(Math.Max(3e-7, limit - physicalGap));
        if (name == "speed")
        {
            var paired = curve.TryBoundLiftGap(guide, surface, out var countedSlip);
            await Assert.That(paired).IsTrue();
            await Assert.That(native[0]).IsEqualTo(1d);
            await Assert.That(countedSlip).IsEqualTo(native[1]).Within(.0001);
            await Assert.That(countedSlip).IsGreaterThan(100 * bound);
        }
    }

    [Test]
    public async Task Should_pair_bounded_intervals_in_their_own_units_and_refuse_an_empty_one()
    {
        var native = (await CurvatureSampleReference.Read())["trim-image-gap-empty"];
        var surface = Plane.CreatePatch(Domain);
        var source = new BSplineCurve(1, [new(.2, .5, .02), new(.8, .5, .02)], [2, 2, 5, 5]);
        var uv = new BSplineCurve2d(2, [new(.4, .5), new(.55, .5), new(.6, .5)], [10, 10, 10, 20, 20, 20]);
        var bound = source.TryBoundTrimImageGap(uv, surface, out var distance, sourceInterval: new(3, 4), sufficientBound: .02005);
        await Assert.That(bound).IsTrue();
        await Assert.That(distance).IsGreaterThanOrEqualTo(.02);
        await Assert.That(distance).IsLessThanOrEqualTo(.02005);
        await Assert.That(source.TryBoundTrimImageGap(uv, surface, out _, trimInterval: new(15))).IsEqualTo(native[2] == 1);
        await Assert.That(() => source.TryBoundTrimImageGap(uv, surface, out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_use_the_modeled_edge_and_retimed_uv_trim_after_record_exchange()
    {
        var rectangle = BrepPrimitives.CreatePlanarRectangle(Plane, Domain);
        var face = new BrepFaceId(0);
        var loop = rectangle.GetFace(face).Loops[0];
        var uses = rectangle.GetLoop(loop).Edges.ToArray();
        uses[0] = uses[0] with { ParameterCurve = new BSplineCurve(2, [new(0, 0, 0), new(.7, 0, 0), new(1, 0, 0)],
            [20, 20, 20, 40, 40, 40]) };
        var original = new Brep(rectangle.Vertices.ToArray(), rectangle.Edges.ToArray(), [new(uses)], rectangle.Faces.ToArray(),
            rectangle.Shells.ToArray(), rectangle.Regions.ToArray());
        var record = BrepConverter.ToRecord(original);
        var restored = BrepConverter.ToKernel(record);
        var found = BrepOperations.TryBoundEdgeTrimImageGap(record, face, 0, 0, out var gap, sufficientBound: 1e-5);
        await Assert.That(found).IsTrue();
        await Assert.That(gap).IsLessThanOrEqualTo(1e-5);
        var retained = restored.GetLoopTrim(new(face, false), loop, 0);
        await Assert.That(retained.ParameterCurve.DomainStart).IsEqualTo(20d);
        await Assert.That(retained.ParameterCurve.DomainEnd).IsEqualTo(40d);
    }

    private static (BSplineCurve Curve, BSplineCurve Uv) Fixture(string name)
    {
        var a = new Point3d(.2, .3, 0);
        var b = new Point3d(.7, .6, 0);
        var uv = Line(a, b);
        return name switch
        {
            "speed" => (Quadratic(a with { Z = .0003 }, new(.55, .51, .0003), b with { Z = .0003 }), uv),
            "bow" => (Line(a, b), Quadratic(a, new(.42, .5, 0), b)),
            "backtrack" => (Line(a with { Z = .0001 }, b with { Z = .0001 }),
                new(1, [a, new(a.X - 5e-10, a.Y - 3e-10, 0), b], [0, 0, 5e-7, 1, 1])),
            "short" => (Line(a with { Z = .0001 }, b with { Z = .0001 }),
                Line(a, b.Along(a.OffsetFrom(b), 1e-5 / a.OffsetFrom(b).Length))),
            _ => (new(1, [new(.2, .30018, 0), new(.200001, .3, 0), new(.7, .3, 0)], [0, 0, .001, 1, 1]),
                Line(new(.2, .3002, 0), new(.7, .3002, 0))),
        };
    }

    private static BSplineCurve Line(Point3d a, Point3d b) => new LineSegment3d(a, b).ToBSplineCurve();

    private static BSplineCurve Quadratic(Point3d a, Point3d b, Point3d c) => new(2, [a, b, c], [0, 0, 0, 1, 1, 1]);
}
