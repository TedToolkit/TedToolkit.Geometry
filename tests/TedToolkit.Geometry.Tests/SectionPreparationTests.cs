namespace TedToolkit.Geometry.Tests;

internal sealed class SectionPreparationTests
{
    [Test]
    [Arguments("upper-cap", .2, .15, .7, .85, false, 3)]
    [Arguments("lower-cap", 0, .85, .4, .1, true, 2)]
    [Arguments("one-leg-cap", .00000025, .15, 0, .9, true, 1)]
    [Arguments("empty-cap", 0, .5, 0, .5, true, 0)]
    public async Task Should_match_the_native_cap_path_and_keep_the_uv_lift(string name, double u, double v, double s, double t,
        bool atStart, int count)
    {
        var surface = Curtain(0, 1);
        var pieces = ExactRoundBuilder.CreateRoundEndCap(surface, new(u, v), new(s, t), atStart);
        var native = (await ReadNative())[name];
        await Assert.That(pieces.Length).IsEqualTo(count);
        await Assert.That(pieces.Length).IsEqualTo((int)native[0]);
        var offset = 1;
        foreach (var piece in pieces)
        {
            foreach (var parameter in new[] { 0d, .5, 1 })
            {
                var point = piece.Curve.Evaluate(parameter);
                var uv = piece.Parameters.Evaluate(parameter);
                await Assert.That(point.OffsetFrom(new(native[offset], native[offset + 1], native[offset + 2])).Length).IsLessThan(1e-7);
                await Assert.That(uv.X).IsEqualTo(native[offset + 3]).Within(1e-12);
                await Assert.That(uv.Y).IsEqualTo(native[offset + 4]).Within(1e-12);
                offset += 5;
            }
            await CheckCapLift(surface, piece);
        }
        await Assert.That(offset).IsEqualTo(native.Length);
    }

    [Test]
    public async Task Should_keep_the_exact_rational_cap_and_its_direction_at_both_ends()
    {
        var surface = Quarter(new(1, 0), new(0, 1));
        var a = new Point2d(.8, .1);
        var b = new Point2d(.4, .7);
        foreach (var lower in new[] { true, false })
        {
            var pieces = ExactRoundBuilder.CreateRoundEndCap(surface, a, b, lower);
            await Assert.That(pieces.Length).IsEqualTo(3);
            await Assert.That(pieces[0].Curve.Evaluate(0).OffsetFrom(surface.Evaluate(a.X, a.Y)).Length).IsLessThan(1e-12);
            await Assert.That(pieces[2].Curve.Evaluate(1).OffsetFrom(surface.Evaluate(b.X, b.Y)).Length).IsLessThan(1e-12);
            foreach (var piece in pieces)
                await CheckCapLift(surface, piece);
        }
    }

    [Test]
    [Arguments("open", .12)]
    [Arguments("cross-chart", .15)]
    [Arguments("closed", .43)]
    [Arguments("tangent", .01)]
    public async Task Should_match_pinned_refinement_on_open_closed_and_cross_chart_segments(string name, double turn)
    {
        var plane = new PlanarSurface3d(new(0, 0, .2), new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(-2, -2, 2, 2));
        var (first, input, closed) = TraceFixture(name, plane);
        var points = SurfaceIntersections.DensifyTrace(first, [plane], input, closed, turn);
        var native = (await ReadNative())[name];
        await Assert.That(points.Length).IsEqualTo((int)native[0]);
        await Assert.That(points.Length > input.Length).IsEqualTo(name != "tangent");

        var original = 0;
        for (var i = 0; i < points.Length; i++)
        {
            var point = points[i];
            var sample = point.Sample;
            if (original < input.Length && point == input[original])
                original++;
            var offset = 1 + 9 * i;
            await Assert.That(sample.Point.OffsetFrom(new(native[offset + 2], native[offset + 3], native[offset + 4])).Length).IsLessThan(1e-8);
            await Assert.That(point.FirstPatch).IsEqualTo((int)native[offset]);
            await Assert.That(point.SecondPatch).IsEqualTo((int)native[offset + 1]);
            await Assert.That(sample.FirstParameters.X).IsEqualTo(native[offset + 5]).Within(1e-8);
            await Assert.That(sample.FirstParameters.Y).IsEqualTo(native[offset + 6]).Within(1e-8);
            await Assert.That(sample.SecondParameters.X).IsEqualTo(native[offset + 7]).Within(1e-8);
            await Assert.That(sample.SecondParameters.Y).IsEqualTo(native[offset + 8]).Within(1e-8);
            await Assert.That(Lift(first[point.FirstPatch], sample.FirstParameters).OffsetFrom(sample.Point).Length).IsLessThan(2e-9);
            await Assert.That(Lift(plane, sample.SecondParameters).OffsetFrom(sample.Point).Length).IsLessThan(2e-9);
        }
        await Assert.That(original).IsEqualTo(input.Length);
        if (closed)
            await Assert.That(points[^1].Sample.Point.OffsetFrom(points[0].Sample.Point).Length).IsGreaterThan(1e-6);
    }

    private static async Task CheckCapLift(BSplineSurface surface, RoundEndCapSegment piece)
    {
        for (var i = 0; i <= 8; i++)
        {
            var f = i / 8d;
            var uv = piece.Parameters.Evaluate(f);
            await Assert.That(piece.Curve.Evaluate(f).OffsetFrom(surface.Evaluate(uv.X, uv.Y)).Length).IsLessThan(1e-11);
        }
    }

    private static (BSplineSurface[] First, SurfaceIntersectionTracePoint[] Trace, bool Closed) TraceFixture(string name, BSplineSurface plane)
    {
        if (name == "open")
            return ([Curtain(0, 1)], [Parabola(.1, 0), Parabola(.45, 0), Parabola(.9, 0)], false);
        if (name == "cross-chart")
            return ([Curtain(0, .5), Curtain(.5, 1)], [Parabola(.1, 0), Parabola(.9, 1)], false);
        if (name == "tangent")
            return ([plane], [Witness(new(.1, .2, .2), 0, .1, .2), Witness(new(.9, .8, .2), 0, .9, .8)], false);

        Point2d[] axes = [new(1, 0), new(0, 1), new(-1, 0), new(0, -1)];
        var patches = new BSplineSurface[4];
        var trace = new SurfaceIntersectionTracePoint[4];
        var diagonal = Math.Sqrt(.5);
        for (var i = 0; i < 4; i++)
        {
            var a = axes[i];
            var b = axes[(i + 1) % 4];
            patches[i] = Quarter(a, b);
            trace[i] = Witness(new(diagonal * (a.X + b.X), diagonal * (a.Y + b.Y), .2), i, .5, .2);
        }
        return (patches, trace, true);
    }

    private static SurfaceIntersectionTracePoint Parabola(double u, int patch) => Witness(new(u, u * u, .2), patch, u, .2);

    private static SurfaceIntersectionTracePoint Witness(Point3d point, int patch, double u, double v) =>
        new(new(point, new(u, v), new(point.X, point.Y)), patch, 0);

    private static BSplineSurface Curtain(double a, double b) =>
        ExtrudedQuadratic(new(a, a * a), new((a + b) / 2, a * b), new(b, b * b), a, b, []);

    private static BSplineSurface Quarter(Point2d a, Point2d b) =>
        ExtrudedQuadratic(a, new(a.X + b.X, a.Y + b.Y), b, 0, 1, [1, 1, Math.Sqrt(.5), Math.Sqrt(.5), 1, 1]);

    private static BSplineSurface ExtrudedQuadratic(Point2d a, Point2d mid, Point2d b, double start, double end, double[] weights) => new(2, 1,
        [new(a.X, a.Y, 0), new(a.X, a.Y, 1), new(mid.X, mid.Y, 0), new(mid.X, mid.Y, 1), new(b.X, b.Y, 0), new(b.X, b.Y, 1)],
        [start, start, start, end, end, end], [0, 0, 1, 1], weights);

    private static Point3d Lift(BSplineSurface surface, Point2d uv) =>
        surface.Evaluate(Math.Clamp(uv.X, surface.DomainU.Start, surface.DomainU.End), Math.Clamp(uv.Y, surface.DomainV.Start, surface.DomainV.End));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("section_preparation", "TEDTOOLKIT_SECTION_PREPARATION_REFERENCE");
}
