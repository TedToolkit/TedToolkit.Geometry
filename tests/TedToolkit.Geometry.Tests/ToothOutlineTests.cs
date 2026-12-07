using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class ToothOutlineTests
{
    private const double HalfPi = Math.PI / 2;
    private const double QuarterPi = Math.PI / 4;
    private const double Tolerance = 1e-3;
    private static readonly Point2d[] Touching = [new(0, 0), new(1, 0), new(1, 1), new(2, 1), new(2, 2), new(1, 2), new(1, 1), new(0, 1)];
    private static readonly InvoluteHubProfile Hub = new(1.5, 20, 30, 2.35, 14, 15.9, .15);

    [Test]
    [Arguments("square")]
    [Arguments("rounded-square")]
    [Arguments("spline")]
    [Arguments("touching")]
    [Arguments("large-touching-ring")]
    public async Task Should_match_a_checked_repeated_outline(string key)
    {
        var outline = key switch
        {
            "square" => ToothOutline.Create(4, [Line(new(1, -1), new(1, 1))], Tolerance),
            "rounded-square" => ToothOutline.Create(4, [Line(new(1, -.6), new(1, .6)), Arc(new(.6, .6), .4, 0, HalfPi, ToothOutlineRole.Fillet)], 1e-5),
            "spline" => ToothOutline.Create(4, [ArcLikeSpline()], 1e-4),
            "touching" => ToothOutline.Create(1, Polygon(Touching), Tolerance),
            _ => CreateLargeTouchingRing(),
        };
        await Match(key, Describe(outline));
        await Assert.That(outline.GetPoints().Length).IsEqualTo(outline.ToothPoints.Length * outline.ToothCount);
        if (key == "square")
        {
            var turned = ToothOutline.SamplePoints(4, outline.ToothPieces.AsSpan(), Tolerance, .2);
            await Match("turned-square", [.. turned.SelectMany(Coordinates)]);
            await Assert.That(outline.GetPoints(.2).SequenceEqual(turned)).IsTrue();
        }
        if (key == "spline")
        {
            var spline = ((ToothOutlinePiece.Spline)outline.ToothPieces[0]).Curve;
            var points = outline.GetPoints();
            var maximum = 0d;
            for (var i = 0; i <= 1024; i++)
            {
                var sample = spline.Evaluate(i / 1024d);
                var distance = double.PositiveInfinity;
                for (var j = 0; j < outline.ToothPoints.Length; j++)
                    distance = Math.Min(distance, ToothCurveSampling.DistanceToChord(sample, points[j], points[j + 1]));
                maximum = Math.Max(maximum, distance);
            }
            await Assert.That(maximum).IsLessThanOrEqualTo(outline.Tolerance);
        }
    }

    [Test]
    public async Task Should_distinguish_crossings_open_joins_and_reverse_orientation()
    {
        Point2d[] clockwise = [new(1, 0), new(0, -1), new(-1, 0), new(0, 1)];
        Point2d[] cross = [new(2, 2), new(-1, -1), new(-1, 1), new(2, -2)];
        Point2d[] cornerOnCorner = [new(0, 0), new(2, 0), new(2, 2), new(1, 1), new(0, 2), new(0, 1), new(1, 1), new(1, 3), new(-1, 3), new(-1, 0)];
        Point2d[] cornerOnEdge = [new(0, 0), new(4, 0), new(4, 2), new(2, 0), new(2, -1), new(5, -1), new(5, 3), new(0, 3)];
        await Match("outline-refusals", [
            Refusal(() => ToothOutline.Create(1, Polygon(clockwise), Tolerance)), Refusal(() => ToothOutline.Create(1, Polygon(cross), Tolerance)),
            Refusal(() => ToothOutline.Create(1, Polygon(cornerOnCorner), Tolerance)), Refusal(() => ToothOutline.Create(1, Polygon(cornerOnEdge), Tolerance)),
            Refusal(() => ToothOutline.Create(4, [Line(new(1, -1), new(1, .9))], Tolerance)),
            Refusal(() => ToothOutline.Create(4, [Line(new(1, double.NaN), new(1, 1))], Tolerance)),
            Refusal(() => ToothOutline.Create(0, [Line(new(1, -1), new(1, 1))], Tolerance)),
            Refusal(() => ToothOutline.Create(4, [], Tolerance)),
        ]);
    }

    [Test]
    public async Task Should_reserve_a_share_of_the_chord_tolerance_for_the_closing_gap()
    {
        const double error = 4e-9;
        var good = CurvedWithGap(error / 128);
        var bad = CurvedWithGap(error / 8);
        var accepted = ToothOutline.Create(64, [good], error);
        await Match("curve-closing-gap", [0, Refusal(() => ToothOutline.Create(64, [bad], error)),
            Refusal(() => ToothOutline.SamplePoints(64, [bad], error)) == 3 ? 1 : 0]);
        var points = accepted.GetPoints();
        var end = Math.Tau / 64 - error / 128 / .1;
        var a = points[accepted.ToothPoints.Length - 1];
        var b = points[accepted.ToothPoints.Length];
        for (var i = 0; i <= 200; i++)
        {
            var point = a.Along(b.OffsetFrom(a), i / 200d);
            var actual = Circle(.1, Math.Min(end, Math.Atan2(point.Y, point.X)));
            await Assert.That(point.DistanceTo(actual)).IsLessThanOrEqualTo(error);
        }
    }

    [Test]
    [Arguments("rounded-hub")]
    [Arguments("sharp-hub")]
    [Arguments("cusp-hub")]
    public async Task Should_build_the_hub_outline_with_native_radii_and_corner_pieces(string key)
    {
        var profile = key switch
        {
            "sharp-hub" => Hub with { RootFilletRadius = 0 },
            "cusp-hub" => Hub with { MinorRadius = 15 * Math.Cos(double.DegreesToRadians(30)) },
            _ => Hub,
        };
        var outline = profile.CreateOutline(Tolerance);
        await Match(key, Describe(outline));
        await Assert.That(outline.MinimumRadius).IsEqualTo(profile.MinorRadius).Within(1e-10);
        await Assert.That(outline.MaximumRadius).IsEqualTo(profile.MajorRadius).Within(1e-10);
        for (var i = 1; i < outline.ToothPieces.Length; i++)
            await Assert.That(outline.ToothPieces[i - 1].End.DistanceTo(outline.ToothPieces[i].Start)).IsLessThan(1e-10);
        if (profile.RootFilletRadius > 0)
        {
            var round = (ToothOutlinePiece.Arc)outline.ToothPieces[1];
            var root = (ToothOutlinePiece.Arc)outline.ToothPieces[2];
            var roundTangent = round.End.OffsetFrom(round.Center);
            var rootTangent = root.Start.OffsetFrom(root.Center);
            await Assert.That(Math.Abs(roundTangent.Cross(rootTangent))).IsLessThan(1e-10);
        }
    }

    [Test]
    [Arguments("flat-tops")]
    [Arguments("wrapped-tops")]
    [Arguments("pointed-tops")]
    public async Task Should_match_the_closed_cutter_space_and_reverse_its_floor_pieces(string key)
    {
        var flat = CreateFlatTops();
        var section = key switch
        {
            "flat-tops" => flat.GetSpaceSection(-.1, 3),
            "wrapped-tops" => ToothOutline.GetSpaceSection(4, flat.ToothPieces, 2, -HalfPi - .1, 3),
            _ => ToothOutline.Create(4, [Line(new(2, 0), Circle(1, QuarterPi)), Line(Circle(1, QuarterPi), new(0, 2))], Tolerance)
                .GetSpaceSection(.1, 3),
        };
        await Match(key, [section.Pieces.Length, section.Floor.Length, section.MiddleAngle, section.StartAngle, section.EndAngle,
            section.ClearsNeighbours ? 1 : 0, .. Coordinates(section.StartCorner), .. Coordinates(section.EndCorner),
            .. section.Pieces.SelectMany(DescribePiece), .. section.Floor.SelectMany(DescribePiece)]);
        await Assert.That(section.ClearsNeighbours).IsEqualTo(key != "pointed-tops");
        await Assert.That(section.Pieces[^1].End.DistanceTo(section.Pieces[0].Start)).IsLessThan(1e-10);
        for (var i = 1; i < section.Pieces.Length; i++)
            await Assert.That(section.Pieces[i - 1].End.DistanceTo(section.Pieces[i].Start)).IsLessThan(1e-10);
        foreach (var spline in section.Floor.OfType<ToothOutlinePiece.Spline>())
        {
            var reversed = spline.Reverse();
            await Assert.That(spline.Start.DistanceTo(reversed.End)).IsLessThan(1e-12);
            await Assert.That(spline.End.DistanceTo(reversed.Start)).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_refuse_an_unknown_angle_small_radius_and_tops_without_a_space()
    {
        var flat = CreateFlatTops();
        var circle = ToothOutline.Create(4, [Arc(default, 2, 0, HalfPi, ToothOutlineRole.Tip)], Tolerance);
        await Match("space-refusals", [Refusal(() => flat.GetSpaceSection(double.NaN, 3)) == 10 ? 1 : 0,
            Refusal(() => flat.GetSpaceSection(0, 2)) == 20 ? 1 : 0, Refusal(() => circle.GetSpaceSection(0, 3)) == 12 ? 1 : 0]);
    }

    private static ToothOutline CreateFlatTops() => ToothOutline.Create(4,
    [
        Arc(default, 2, -.2, .2, ToothOutlineRole.Tip), Arc(default, 2, 0, .2, ToothOutlineRole.Tip),
        new ToothOutlinePiece.Spline(new(1, [Circle(2, .2), Circle(1, .4)], [0, 0, 1, 1]), ToothOutlineRole.Flank),
        Arc(default, 1, .4, HalfPi - .8, ToothOutlineRole.Root), Line(Circle(1, HalfPi - .4), Circle(2, HalfPi - .2)),
    ], Tolerance);

    private static ToothOutline CreateLargeTouchingRing()
    {
        var pitch = Math.Tau / 2_000;
        return ToothOutline.Create(2_000, [Arc(new(10, 0), 10 * Math.Sin(pitch / 2), -(HalfPi + pitch / 2), Math.PI + pitch, ToothOutlineRole.Tip)], 1e-4);
    }

    private static ToothOutlinePiece.Spline ArcLikeSpline()
    {
        const double k = .2652;
        var (s, c) = Math.SinCos(QuarterPi);
        return new(new(3, [new(1, 0), new(1, k), new(c + k * s, s - k * c), new(c - k * s, s + k * c), new(k, 1), new(0, 1)],
            [0, 0, 0, 0, .5, .5, 1, 1, 1, 1]), ToothOutlineRole.Flank);
    }

    private static ToothOutlinePiece.Polyline CurvedWithGap(double gap)
    {
        var end = Math.Tau / 64 - gap / .1;
        return new([.. Enumerable.Range(0, 257).Select(i => Circle(.1, end * i / 256))], ToothOutlineRole.Tip);
    }

    private static double[] Describe(ToothOutline outline)
    {
        var points = outline.GetPoints();
        var size = outline.ToothPoints.Length;
        var area = 0d;
        for (var i = 0; i < points.Length; i++)
        {
            var a = points[i];
            var b = points[(i + 1) % points.Length];
            area += a.X * b.Y - b.X * a.Y;
        }
        return [outline.ToothCount, size, points.Length, outline.PitchAngle, outline.MinimumRadius, outline.MaximumRadius, area / 2,
            .. Coordinates(points[0]), .. Coordinates(points[size / 2]), .. Coordinates(points[size - 1]),
            .. Coordinates(points[size % points.Length]), .. Coordinates(points[^1]), .. outline.ToothPieces.SelectMany(DescribePiece)];
    }

    private static double[] DescribePiece(ToothOutlinePiece piece)
    {
        double[] form = piece switch
        {
            ToothOutlinePiece.Arc arc => [0, arc.Center.X, arc.Center.Y, arc.Radius, arc.StartAngle, arc.Sweep],
            ToothOutlinePiece.Line => [1],
            ToothOutlinePiece.Polyline line => [2, line.Points.Length],
            ToothOutlinePiece.Spline spline => [3, spline.Curve.Degree],
            _ => throw new InvalidOperationException(),
        };
        return [(double)piece.Role, .. Coordinates(piece.Start), .. Coordinates(piece.End), .. form];
    }

    private static double Refusal(Action action)
    {
        try { action(); return 0; }
        catch (ToothOutlineException error) { return (int)error.Reason + 1; }
        catch (ArgumentOutOfRangeException) { return 20; }
    }

    private static ToothOutlinePiece[] Polygon(Point2d[] points) => [.. points.Select((point, i) => Line(point, points[(i + 1) % points.Length]))];
    private static ToothOutlinePiece.Line Line(Point2d a, Point2d b) => new(a, b, ToothOutlineRole.Flank);
    private static ToothOutlinePiece.Arc Arc(Point2d center, double radius, double start, double sweep, ToothOutlineRole role) => new(center, radius, start, sweep, role);
    private static Point2d Circle(double radius, double angle) => ToothCurveSampling.PointOnCircle(default, radius, angle);
    private static double[] Coordinates(Point2d point) => [point.X, point.Y];

    private static async Task Match(string key, double[] actual)
    {
        var native = await SolidCoreReference.ReadObservations("tooth_outlines", "TEDTOOLKIT_TOOTH_OUTLINES_REFERENCE");
        await SplineSpaceTests.Match(actual, native[key], key);
    }
}
