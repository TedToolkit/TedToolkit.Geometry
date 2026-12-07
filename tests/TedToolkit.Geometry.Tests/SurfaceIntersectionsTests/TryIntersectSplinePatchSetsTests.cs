namespace TedToolkit.Geometry.Tests;

internal sealed class TryIntersectSplinePatchSetsTests
{
    private const double Tolerance = 1e-7;

    /// <summary>Verifies connected chains, patch ownership, and both original chart lifts against the pinned collection solver.</summary>
    [Test]
    [Arguments("patch-set-open")]
    [Arguments("patch-set-open-swapped")]
    [Arguments("patch-set-circle")]
    [Arguments("patch-set-touch-dedup")]
    [Arguments("patch-set-tiny-loop")]
    [Arguments("patch-set-arc-dedup")]
    [Arguments("patch-set-empty")]
    [Arguments("patch-set-saddle")]
    public async Task Should_match_the_pinned_patch_sets_and_keep_each_chart_index(string name)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var (first, second) = Input(name);
        var tolerance = name == "patch-set-tiny-loop" ? 1e-6 : Tolerance;
        await Assert.That(SurfaceIntersections.TryIntersectSplinePatchSets(first, second, tolerance, out var intersection)).IsTrue();
        var actual = intersection!;
        await Assert.That(actual.Curves.Length).IsEqualTo((int)expected[0]);
        await Assert.That(actual.Points.Length).IsEqualTo((int)expected[1]);
        await Assert.That(actual.Junctions.Length).IsEqualTo((int)expected[2]);

        var column = 3;
        var unpaired = actual.Curves.ToArray().ToList();
        for (var i = 0; i < (int)expected[0]; i++)
        {
            var closed = expected[column++] == 1;
            var length = expected[column++];
            var ownerCount = (int)expected[column++];
            var expectedOwners = new HashSet<(int First, int Second)>();
            for (var j = 0; j < ownerCount; j++, column += 2)
                expectedOwners.Add(((int)expected[column], (int)expected[column + 1]));

            var points = new Point3d[9];
            for (var k = 0; k < points.Length; k++)
                points[k] = ReadPoint(expected, column + 9 * k);
            var target = unpaired.MinBy(curve => DistanceToTrace(curve, points[2]))!;
            unpaired.Remove(target);
            await Assert.That(target.IsClosed).IsEqualTo(closed);
            var pieces = target.Pieces.ToArray();
            var owners = pieces.Select(p => (p.FirstPatch, p.SecondPatch)).ToHashSet();
            await Assert.That(owners.SetEquals(expectedOwners)).IsTrue();
            await Assert.That(pieces.Sum(p => p.Trace.Curve.GetArcLength())).IsEqualTo(length).Within(.002 * length);

            for (var n = 1; n < pieces.Length; n++)
                await Assert.That(End(pieces[n - 1]).OffsetFrom(Start(pieces[n])).Length).IsLessThanOrEqualTo(tolerance / 4);
            if (closed)
                await Assert.That(End(pieces[^1]).OffsetFrom(Start(pieces[0])).Length).IsLessThanOrEqualTo(tolerance / 4);
            if (name is "patch-set-open" or "patch-set-open-swapped")
            {
                await Assert.That(Start(pieces[0]).OffsetFrom(points[0]).Length).IsLessThanOrEqualTo(Tolerance);
                await Assert.That(End(pieces[^1]).OffsetFrom(points[^1]).Length).IsLessThanOrEqualTo(Tolerance);
            }
            foreach (var piece in pieces)
            {
                var trace = piece.Trace;
                var range = Range(trace.Curve);
                if (name is "patch-set-circle" or "patch-set-tiny-loop")
                    await Assert.That(trace.Curve.Weights.IsEmpty).IsFalse();
                for (var k = 0; k <= 16; k++)
                {
                    var t = range.Evaluate(k / 16d);
                    await CheckLifts(first, second, Read(trace, piece.FirstPatch, piece.SecondPatch, t), tolerance);
                }
            }

            var spatialLimit = name == "patch-set-tiny-loop" ? 2e-9 : 4 * Tolerance;
            for (var k = 0; k < points.Length; k++, column += 9)
            {
                var a = (int)expected[column + 3];
                var b = (int)expected[column + 4];
                var nearest = Closest(pieces, points[k], (a, b));
                await Assert.That(nearest.HasValue).IsTrue();
                var hit = nearest!.Value;
                await Assert.That(hit.Gap).IsLessThanOrEqualTo(spatialLimit);
                if (name != "patch-set-tiny-loop")
                {
                    var sample = Read(hit.Piece.Trace, a, b, hit.Parameter).Sample;
                    var uv = Fraction(first[a].Surface.ActiveSurfaceBounds, sample.FirstParameters);
                    var st = Fraction(second[b].Surface.ActiveSurfaceBounds, sample.SecondParameters);
                    await Assert.That(uv.OffsetFrom(new(expected[column + 5], expected[column + 6])).Length)
                        .IsLessThanOrEqualTo(6e-7);
                    await Assert.That(st.OffsetFrom(new(expected[column + 7], expected[column + 8])).Length)
                        .IsLessThanOrEqualTo(6e-7);
                }
            }
        }

        foreach (var contact in actual.Points.ToArray())
        {
            await Assert.That(contact.Sample.Point.OffsetFrom(ReadPoint(expected, column)).Length).IsLessThanOrEqualTo(Tolerance);
            await CheckLifts(first, second, contact, tolerance);
            column += 9;
        }
        foreach (var junction in actual.Junctions.ToArray())
        {
            await Assert.That(junction.Sample.Point.OffsetFrom(ReadPoint(expected, column)).Length).IsLessThanOrEqualTo(Tolerance);
            await CheckLifts(first, second, junction, tolerance);
            column += 3;
        }
        await Assert.That(column).IsEqualTo(expected.Length);
    }

    /// <summary>Verifies collection argument checking and cancellation before tracing.</summary>
    [Test]
    public async Task Should_validate_patch_members_and_observe_cancellation()
    {
        var (a, b) = Input("patch-set-open");
        await Assert.That(() => SurfaceIntersections.TryIntersectSplinePatchSets([null!], b, Tolerance, out _))
            .Throws<ArgumentNullException>();
        await Assert.That(() => SurfaceIntersections.TryIntersectSplinePatchSets(a, b, 0, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceIntersections.TryIntersectSplinePatchSets(a, b, Tolerance, out _, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static async Task CheckLifts(PreparedSplineIntersectionPatch[] first, PreparedSplineIntersectionPatch[] second,
        SurfaceIntersectionTracePoint hit, double tolerance)
    {
        var a = first[hit.FirstPatch].Surface;
        var b = second[hit.SecondPatch].Surface;
        var point = hit.Sample;
        var boundsA = a.ActiveSurfaceBounds;
        var boundsB = b.ActiveSurfaceBounds;
        await Assert.That(boundsA.Contains(point.FirstParameters, 2e-12)).IsTrue();
        await Assert.That(boundsB.Contains(point.SecondParameters, 2e-12)).IsTrue();
        var uv = boundsA.Clamp(point.FirstParameters);
        var st = boundsB.Clamp(point.SecondParameters);
        await Assert.That(a.Evaluate(uv.X, uv.Y).OffsetFrom(point.Point).Length).IsLessThanOrEqualTo(tolerance);
        await Assert.That(b.Evaluate(st.X, st.Y).OffsetFrom(point.Point).Length).IsLessThanOrEqualTo(tolerance);
    }

    private static double DistanceToTrace(SplinePatchIntersectionCurve trace, Point3d point) =>
        Closest(trace.Pieces.ToArray(), point, null)?.Gap ?? double.PositiveInfinity;

    private static (SplinePatchIntersectionPiece Piece, double Parameter, double Gap)? Closest(
        SplinePatchIntersectionPiece[] pieces, Point3d point, (int First, int Second)? owners)
    {
        (SplinePatchIntersectionPiece Piece, double Parameter, double Gap)? best = null;
        foreach (var piece in pieces)
        {
            if (owners is { } required && required != (piece.FirstPatch, piece.SecondPatch))
                continue;
            var curve = piece.Trace.Curve;
            if (curve.DropPoint(point, new(), Range(curve)).Solution is { } hit &&
                (best is null || hit.Distance < best.Value.Gap))
                best = (piece, hit.Parameters.Min, hit.Distance);
        }
        return best;
    }

    private static SurfaceIntersectionTracePoint Read(FittedSplineIntersectionTrace trace, int a, int b, double parameter)
    {
        var u = trace.FirstParameters.Evaluate(parameter);
        var v = trace.SecondParameters.Evaluate(parameter);
        return new(new(trace.Curve.Evaluate(parameter), new(u.X, u.Y), new(v.X, v.Y)), a, b);
    }

    private static ParameterInterval Range(BSplineCurve curve) => new(curve.DomainStart, curve.DomainEnd);
    private static Point3d Start(SplinePatchIntersectionPiece piece) => piece.Trace.Curve.Evaluate(piece.Trace.Curve.DomainStart);
    private static Point3d End(SplinePatchIntersectionPiece piece) => piece.Trace.Curve.Evaluate(piece.Trace.Curve.DomainEnd);
    private static Point3d ReadPoint(double[] data, int at) => new(data[at], data[at + 1], data[at + 2]);
    private static Point2d Fraction(Bounds2d domain, Point2d uv) =>
        new((uv.X - domain.Min.X) / domain.Width, (uv.Y - domain.Min.Y) / domain.Height);

    internal static (PreparedSplineIntersectionPatch[] First, PreparedSplineIntersectionPatch[] Second) Input(string name)
    {
        PreparedSplineIntersectionPatch[] flat = [Horizontal(0, 6, 7), Horizontal(0, 0, 1), Horizontal(0, -1, 0)];
        PreparedSplineIntersectionPatch[] upright = [Vertical(-.35, .43), Vertical(-7, -6), Vertical(.43, 1), Vertical(-1, -.35)];
        PreparedSplineIntersectionPatch[] globe = [Sphere(Math.PI, Math.Tau), Sphere(0, Math.PI)];
        var full = Horizontal(0, -1, 1);
        return name switch
        {
            "patch-set-open" => (flat, upright),
            "patch-set-open-swapped" => (upright, flat),
            "patch-set-circle" => (globe, [Horizontal(.35, .13, 2), Horizontal(.35, -2, .13)]),
            "patch-set-touch-dedup" => (globe, [Horizontal(1, 0, 2), Horizontal(1, -2, 0)]),
            "patch-set-tiny-loop" => ([Sphere(0, Math.Tau)], [Horizontal(1 - 5e-15, -2, 2)]),
            "patch-set-arc-dedup" => ([full, full], [Vertical(-1, 1)]),
            "patch-set-empty" => ([full, full], []),
            "patch-set-saddle" => ([Paraboloid(-1, 0, 1, 2), Paraboloid(0, 1, 1, 2)], [Paraboloid(-1, 1, 2, 1)]),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static PreparedSplineIntersectionPatch Horizontal(double z, double start, double end) =>
        SurfaceIntersections.PrepareAnalyticIntersectionPatch(new(new(0, 0, z), new(1, 0, 0), new(0, 1, 0)),
            new(start, -2, end, 2));

    private static PreparedSplineIntersectionPatch Vertical(double start, double end) =>
        SurfaceIntersections.PrepareAnalyticIntersectionPatch(new(default, new(1, 0, 0), new(0, 0, 1)),
            new(start, -1, end, 1));

    private static PreparedSplineIntersectionPatch Sphere(double start, double end) =>
        SurfaceIntersections.PrepareAnalyticIntersectionPatch(SurfaceSplineForm.CreateOnOwnArcs(new SphereFaceLabel(Frame3d.Identity, 1),
            new(start, -Math.PI / 2, end, Math.PI / 2)));

    private static PreparedSplineIntersectionPatch Paraboloid(double start, double end, double sx, double sy)
    {
        double[] u = [start, (start + end) / 2, end];
        double[] uu = [start * start, start * end, end * end];
        double[] vv = [1, -1, 1];
        var controls = new Point3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            controls[i * 3 + j] = new(u[i], j - 1, sx * uu[i] + sy * vv[j]);
        return SurfaceIntersections.PrepareSplineIntersectionPatch(new BSplineSurface(2, 2, controls,
            [start, start, start, end, end, end], [-1, -1, -1, 1, 1, 1]));
    }
}
