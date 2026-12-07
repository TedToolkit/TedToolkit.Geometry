using static TedToolkit.Geometry.Tests.SurfaceIntersectionsTests.TorusPairAssertions;

namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectSplinesTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Full = new(0, 0, 1, 1);
    private static readonly Bounds2d WindowA = new(.2, .1, .83, .74);
    private static readonly Bounds2d WindowB = new(.32, .2, .95, .65);

    /// <summary>Verifies bounded, tangent, and rational spline sections against the fixed Rust implementation.</summary>
    [Test]
    [Arguments("crossing", 1, false, false, 1, 0)]
    [Arguments("clipped-crossing", 1, true, true, 1, 0)]
    [Arguments("closed-loop", 2, false, false, 1, 0)]
    [Arguments("clipped-loop", 2, true, false, 2, 0)]
    [Arguments("isolated-tangent", 3, false, false, 0, 1)]
    [Arguments("tangent-line", 4, false, false, 1, 0)]
    [Arguments("saddle-vertex", 5, false, false, 4, 0)]
    [Arguments("separated", 6, false, false, 0, 0)]
    [Arguments("rational-crossed-cylinders", 7, false, false, 1, 0)]
    [Arguments("projective-tangent-point", 3, false, false, 0, 1)]
    [Arguments("projective-tangent-line", 4, false, false, 1, 0)]
    [Arguments("projective-saddle", 5, false, false, 4, 0)]
    [Arguments("warped-tangent-point", 3, false, false, 0, 1)]
    [Arguments("warped-tangent-line", 4, false, false, 1, 0)]
    [Arguments("warped-saddle", 5, false, false, 4, 0)]
    [Arguments("product-tangent-point", 3, false, false, 0, 1)]
    [Arguments("product-tangent-line", 4, false, false, 1, 0)]
    public async Task Should_cover_the_native_sections(string fixture, int kind, bool clipped, bool reverse,
        int expectedCurves, int expectedPoints)
    {
        var a = kind == 7 ? Cylinder(false) : Graph(0);
        var b = kind == 7 ? Cylinder(true) : Graph(kind, reverse);
        if (fixture.StartsWith("projective", StringComparison.Ordinal))
            b = WarpChart(b, .85, 1.12);
        if (fixture.StartsWith("warped", StringComparison.Ordinal))
            b = WarpedGraph(kind);
        if (fixture.StartsWith("product", StringComparison.Ordinal))
            b = RationalGraph(kind);
        var da = clipped ? WindowA : Full;
        var db = clipped ? WindowB : Full;
        var hit = SurfaceIntersections.IntersectSplines(a, da, b, db);
        var curves = hit.Curves.ToArray();
        var points = hit.Points.ToArray();
        await Assert.That(curves.Length).IsEqualTo(expectedCurves);
        await Assert.That(points.Length).IsEqualTo(expectedPoints);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        await Assert.That(curves.All(curve => curve.Kind == (kind == 4 ? SplineSectionKind.Tangent : SplineSectionKind.Crossing))).IsTrue();
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var name = $"spline-pair-{fixture}";
        await Assert.That((int)native[name][1]).IsEqualTo(expectedPoints);
        await Assert.That((int)native[name][2]).IsEqualTo(kind == 4 ? 1 : 0);
        for (var i = 0; i < (int)(native[name][0] + native[name][1]); i++)
        {
            var row = native[$"{name}-{i}"];
            for (var j = 1; j < row.Length; j += 3)
            {
                var p = new Point3d(row[j], row[j + 1], row[j + 2]);
                var gap = curves.Select(curve => SpatialGap(curve.Curve, p))
                    .Concat(points.Select(point => point.Point.OffsetFrom(p).Length)).DefaultIfEmpty(double.PositiveInfinity).Min();
                await Close(gap, 0, 2e-5);
            }
        }

        if (kind == 2 && !clipped)
        {
            await Close(curves[0].Curve.ControlPoints[0].OffsetFrom(curves[0].Curve.ControlPoints[^1]).Length, 0, Tolerance);
            await CheckCircularProjection(curves);
        }
        if (kind == 5)
        {
            await Close(hit.Junctions.ToArray().Single().Point.OffsetFrom(default).Length, 0, 1e-9);
            foreach (var curve in curves)
                await Close(Math.Min(curve.Curve.ControlPoints[0].OffsetFrom(default).Length,
                    curve.Curve.ControlPoints[^1].OffsetFrom(default).Length), 0, 1e-9);
        }
        if (kind == 7)
        {
            foreach (var curve in curves)
                for (var i = 0; i <= 16; i++)
                {
                    var p = Evaluate(curve.Curve, i / 16d);
                    await Close(double.Hypot(p.X, p.Y), 1, Tolerance);
                    await Close(double.Hypot(p.Y, p.Z), .8, Tolerance);
                }
            await Close(curves.Min(piece => SpatialGap(piece.Curve, new(1, 0, .8))), 0, Tolerance);
            await Close(curves.Min(piece => SpatialGap(piece.Curve, new(.6, .8, 0))), 0, Tolerance);
        }
        await CheckLifts(hit, a, da, b, db);
    }

    /// <summary>Verifies the common area, clipping and parameter reversal against the native overlap edges.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_return_the_both_clipped_overlap_cells(bool rational)
    {
        var a = Graph(0);
        var b = Graph(0, reverse: true);
        var u = rational ? .85 : 1;
        var v = rational ? 1.12 : 1;
        if (rational)
            b = WarpChart(b, u, v);
        var hit = SurfaceIntersections.IntersectSplines(a, WindowA, b, WindowB);
        var common = hit.Overlaps.ToArray().Single();
        var mapped = new Bounds2d(1 - Warp(WindowB.Max.X, u), Warp(WindowB.Min.Y, v),
            1 - Warp(WindowB.Min.X, u), Warp(WindowB.Max.Y, v));
        await Assert.That(WindowA.TryIntersect(mapped, out var expected)).IsTrue();
        await Close(UvGap(common.FirstDomain.Min, expected.Min), 0, 1e-12);
        await Close(UvGap(common.FirstDomain.Max, expected.Max), 0, 1e-12);
        await Close(UvGap(common.SecondDomain.Min, ToSecond(new(expected.Max.X, expected.Min.Y))), 0, 1e-12);
        await Close(UvGap(common.SecondDomain.Max, ToSecond(new(expected.Min.X, expected.Max.Y))), 0, 1e-12);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var boundary = hit.Curves.ToArray();
        await Assert.That(boundary.All(curve => curve.Kind == SplineSectionKind.CoincidentBoundary)).IsTrue();
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var name = rational ? "spline-pair-projective-overlap" : "spline-pair-reversed-overlap";
        for (var i = 0; i < (int)(native[name][0] + native[name][1]); i++)
        {
            var row = native[$"{name}-{i}"];
            for (var j = 1; j < row.Length; j += 3)
            {
                var p = new Point3d(row[j], row[j + 1], row[j + 2]);
                var ua = new Point2d((p.X + 1) / 2, (p.Y + 1) / 2);
                var ub = ToSecond(ua);
                if (row[0] == 2)
                    await Assert.That(WindowA.Contains(ua, 1e-10) && WindowB.Contains(ub, 1e-10)).IsFalse();
                else
                    await Close(boundary.Min(piece => SpatialGap(piece.Curve, p)), 0, 2e-5);
            }
        }
        await CheckLifts(hit, a, WindowA, b, WindowB);

        Point2d ToSecond(Point2d point) => new(Warp(1 - point.X, 1 / u), Warp(point.Y, 1 / v));
    }

    /// <summary>Checks clipped coincidence and both UV rectangles through a reversed nonlinear rational chart.</summary>
    [Test]
    public async Task Should_clip_overlap_through_nonlinear_projection()
    {
        var a = Graph(0);
        var b = WarpedGraph(0, reverse: true);
        var hit = SurfaceIntersections.IntersectSplines(a, WindowA, b, WindowB);
        var overlap = hit.Overlaps.ToArray().Single();
        var boundary = hit.Curves.ToArray().Single();
        await Assert.That(boundary.Kind).IsEqualTo(SplineSectionKind.CoincidentBoundary);
        await Close(boundary.Curve.ControlPoints[^1].OffsetFrom(boundary.Curve.ControlPoints[0]).Length, 0, 1e-12);
        await Assert.That(hit.Points.Length).IsEqualTo(0);

        var rangeA = new Bounds2d(2 * WindowA.Min.X - 1, 2 * WindowA.Min.Y - 1,
            2 * WindowA.Max.X - 1, 2 * WindowA.Max.Y - 1);
        var rangeB = new Bounds2d(Project(WindowB.Min), Project(WindowB.Max));
        await Assert.That(rangeA.TryIntersect(rangeB, out var expected)).IsTrue();
        await Close(UvGap(overlap.FirstDomain.Min, ToFirst(expected.Min)), 0, 1e-12);
        await Close(UvGap(overlap.FirstDomain.Max, ToFirst(expected.Max)), 0, 1e-12);
        var secondRange = new Bounds2d(Project(overlap.SecondDomain.Min), Project(overlap.SecondDomain.Max));
        await Close(UvGap(secondRange.Min, expected.Min), 0, 1e-12);
        await Close(UvGap(secondRange.Max, expected.Max), 0, 1e-12);
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        const string name = "spline-pair-warped-clipped-overlap";
        for (var i = 0; i < (int)(native[name][0] + native[name][1]); i++)
        {
            var row = native[$"{name}-{i}"];
            for (var j = 1; j < row.Length; j += 3)
            {
                var p = new Point3d(row[j], row[j + 1], row[j + 2]);
                if (row[0] == 2)
                    await Assert.That(expected.Contains(new Point2d(p.X, p.Y), 1e-10)).IsFalse();
                else
                    await Close(SpatialGap(boundary.Curve, p), 0, 2e-5);
            }
        }
        await CheckLifts(hit, a, WindowA, b, WindowB);

        static Point2d ToFirst(Point2d p) => new((p.X + 1) / 2, (p.Y + 1) / 2);
        static Point2d Project(Point2d uv) => new(Quadratic(1 - Warp(uv.X, .94), .22), Quadratic(Warp(uv.Y, 1.07), -.19));
        static double Quadratic(double t, double mid) => -(1 - t) * (1 - t) + 2 * t * (1 - t) * mid + t * t;
    }

    /// <summary>Checks tangent continuation through both knot grids after an affine placement and UV axis swap.</summary>
    [Test]
    public async Task Should_trace_across_knots_in_two_nonlinear_charts()
    {
        var placement = new Transform3d(new(3, -2, 6), new(.8, .2, .4), new(-.2, 1.2, .35), new(.3, -.2, .9));
        var domainB = new Bounds2d(2, -3, 5, 7);
        var a = WarpedGraph(0, xMid: -.16, yMid: .27, rational: false)
            .InsertKnotsU([.2, .7]).InsertKnotsV([.35, .6]).Transform(placement);
        var b = WarpedGraph(4, rational: false)
            .InsertKnotsU([.3]).InsertKnotsV([.25, .75]).SwapUV().ReverseV().Reparameterize(domainB).Transform(placement);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, domainB);
        var tangent = hit.Curves.ToArray().Single();
        await Assert.That(tangent.Kind).IsEqualTo(SplineSectionKind.Tangent);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        for (var i = 0; i <= 16; i++)
        {
            var y = i / 8d - 1;
            var p = placement.Transform(new Point3d(0, y, .17 * y * y));
            await Close(SpatialGap(tangent.Curve, p), 0, Tolerance);
        }
        await CheckLifts(hit, a, Full, b, domainB);
    }

    /// <summary>Distinguishes a small crossing loop from a positive gap near an isolated tangent point.</summary>
    [Test]
    [Arguments(-1e-7, 1)]
    [Arguments(1e-7, 0)]
    public async Task Should_distinguish_a_nearby_loop_from_separation(double offset, int expectedCurves)
    {
        var a = Graph(0);
        var b = WarpedGraph(3).Transform(new(new(0, 0, offset), new(1, 0, 0), new(0, 1, 0)));
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(expectedCurves);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        foreach (var curve in curves)
        {
            await Assert.That(curve.Kind).IsEqualTo(SplineSectionKind.Crossing);
            await Close(curve.Curve.ControlPoints[0].OffsetFrom(curve.Curve.ControlPoints[^1]).Length, 0, 1e-10);
            for (var i = 0; i <= 16; i++)
            {
                var p = Evaluate(curve.Curve, i / 16d);
                await Close(double.Hypot(p.X, p.Y), Math.Sqrt(-offset), Tolerance);
            }
        }
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Traces the signed quartic tangent loop across original knots and clips it in the other UV chart.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_trace_a_tangent_circle_across_knots(bool clipped)
    {
        var a = Wr75TangentCircle.PlanarSpline();
        var db = new Bounds2d(-4, 1, 5, 3);
        var b = Wr75TangentCircle.Quartic(sign: -1).InsertKnotsU([.47]).InsertKnotsV([.62])
            .ElevateDegreeU(5).ReverseU().Reparameterize(db);
        var da = clipped ? new Bounds2d(.5, .5, 1, 1) : Full;
        var hit = SurfaceIntersections.IntersectSplines(a, da, b, db);
        var curve = hit.Curves.ToArray().Single();
        await Assert.That(curve.Kind).IsEqualTo(SplineSectionKind.Tangent);
        await Assert.That(hit.Points.Length + hit.Overlaps.Length).IsEqualTo(0);
        var sweep = clipped ? Math.PI / 2 : Math.Tau;
        await Close(curve.Curve.GetArcLength(relativeTolerance: 1e-9), sweep, 3e-6);
        await Close(curve.Curve.ControlPoints[0].OffsetFrom(curve.Curve.ControlPoints[^1]).Length, clipped ? Math.Sqrt(2) : 0, 2e-7);
        for (var i = 0; i <= 36; i++)
        {
            var angle = i * sweep / 36;
            var witness = new Point3d(Math.Cos(angle), Math.Sin(angle), 0);
            var nearest = curve.Curve.SolvePoint(witness, new(SingleResult: true)).Single();
            await Close(nearest.Distance, 0, Tolerance);
        }
        await CheckLifts(hit, a, da, b, db);
    }

    /// <summary>Separates two transverse circles from the empty result of a positive quartic height offset.</summary>
    [Test]
    [Arguments(-1e-3, 2)]
    [Arguments(1e-3, 0)]
    public async Task Should_distinguish_a_split_tangent_circle_from_a_gap(double offset, int count)
    {
        var a = Wr75TangentCircle.PlanarSpline();
        var b = Wr75TangentCircle.Quartic(offset: offset);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var curves = hit.Curves.ToArray().OrderBy(curve => curve.Curve.GetArcLength()).ToArray();
        await Assert.That(curves.Length).IsEqualTo(count);
        await Assert.That(hit.Points.Length + hit.Overlaps.Length).IsEqualTo(0);
        for (var j = 0; j < curves.Length; j++)
        {
            var section = curves[j];
            await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.Crossing);
            await Close(section.Curve.ControlPoints[0].OffsetFrom(section.Curve.ControlPoints[^1]).Length, 0, 1e-10);
            var radius = Math.Sqrt(1 + (j == 0 ? -1 : 1) * Math.Sqrt(-offset));
            await Close(section.Curve.GetArcLength(relativeTolerance: 1e-9), radius * Math.Tau, 3e-6);
            for (var i = 0; i <= 16; i++)
            {
                var p = Evaluate(section.Curve, i / 16d);
                await Close(double.Hypot(p.X, p.Y), radius, Tolerance);
            }
        }
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Reports both tangent junctions and six crossing pieces in the WR-75 equal-cylinder regression.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_the_wr75_steinmetz_junctions(bool swapped)
    {
        var a = FullCylinder(swapped);
        var b = FullCylinder(!swapped);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var curves = hit.Curves.ToArray();
        var nodes = hit.Junctions.ToArray();
        await Assert.That(curves.Length).IsEqualTo(6);
        await Assert.That(nodes.Length).IsEqualTo(2);
        await Assert.That(hit.Points.Length + hit.Overlaps.Length).IsEqualTo(0);
        await Assert.That(curves.All(piece => piece.Kind == SplineSectionKind.Crossing)).IsTrue();

        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = swapped ? "spline-pair-wr75-steinmetz-swapped" : "spline-pair-wr75-steinmetz";
        await Assert.That((int)native[key][0]).IsEqualTo(curves.Length);
        await Assert.That((int)native[key][1]).IsEqualTo(nodes.Length);
        for (var i = 0; i < curves.Length + nodes.Length; i++)
        {
            var row = native[$"{key}-{i}"];
            for (var j = 1; j < row.Length; j += 3)
            {
                var p = new Point3d(row[j], row[j + 1], row[j + 2]);
                var gap = row[0] == 2 ? nodes.Min(node => node.Point.OffsetFrom(p).Length) :
                    curves.Min(piece => SpatialGap(piece.Curve, p));
                await Close(gap, 0, 4e-6);
            }
        }

        foreach (var piece in curves)
            for (var i = 0; i <= 20; i++)
                await CheckSteinmetzPoint(Evaluate(piece.Curve, i / 20d));
        foreach (var node in nodes)
        {
            var tip = new Point3d(0, Math.CopySign(1, node.Point.Y), 0);
            await Close(node.Point.OffsetFrom(tip).Length, 0, 1e-12);
            await Assert.That(curves.Count(piece => TouchesEnd(piece.Curve, tip))).IsEqualTo(4);
            var zChart = swapped ? node.SecondParameters : node.FirstParameters;
            var xChart = swapped ? node.FirstParameters : node.SecondParameters;
            await Close(zChart.X, tip.Y > 0 ? .25 : .75, 1e-12);
            await Close(zChart.Y, .5, 1e-12);
            var u = xChart.X;
            await Close(tip.Y > 0 ? Math.Min(Math.Abs(u), Math.Abs(u - 1)) : Math.Abs(u - .5), 0, 1e-12);
            await Close(xChart.Y, .5, 1e-12);
        }
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Applies both axial windows to a posed cylinder pair after UV exchange and axial knot edits.</summary>
    [Test]
    public async Task Should_clip_each_steinmetz_branch_in_both_original_charts()
    {
        var pose = new Transform3d(new(3, -2, 6), new(.8, .2, .4), new(-.2, 1.2, .35), new(.3, -.2, .9));
        var a = FullCylinder(false).ElevateDegreeV(2).InsertKnotsV([.48, .53]).SwapUV().Transform(pose);
        var b = FullCylinder(true).InsertKnotsV([.49, .54]).ReverseU().Transform(pose);
        var da = new Bounds2d(.4, 0, .675, 1);
        var db = new Bounds2d(0, .375, 1, .55);
        var hit = SurfaceIntersections.IntersectSplines(a, da, b, db);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(8);
        await Assert.That(hit.Junctions.Length).IsEqualTo(2);
        await Assert.That(hit.Points.Length + hit.Overlaps.Length).IsEqualTo(0);
        foreach (var sign in new[] { -1, 1 })
        foreach (var side in new[] { -1, 1 })
        {
            var range = new ParameterInterval(sign == 1 ? -.4 : -.5, .2);
            for (var i = 0; i <= 16; i++)
            {
                var x = range.Evaluate(i / 16d);
                var witness = pose.Transform(new Point3d(x, side * Math.Sqrt(1 - x * x), sign * x));
                await Close(curves.Min(piece => SpatialGap(piece.Curve, witness)), 0, 2e-6);
            }
        }
        foreach (var piece in curves)
        {
            await Assert.That(piece.Kind).IsEqualTo(SplineSectionKind.Crossing);
            for (var i = 0; i <= 16; i++)
            {
                await Assert.That(pose.TryInverseTransform(Evaluate(piece.Curve, i / 16d), out var point)).IsTrue();
                await CheckSteinmetzPoint(point);
                await Assert.That(new ParameterInterval(-.4, .7).Contains(point.Z, Tolerance)).IsTrue();
                await Assert.That(new ParameterInterval(-.5, .2).Contains(point.X, Tolerance)).IsTrue();
            }
        }
        await CheckLifts(hit, a, da, b, db);
    }

    /// <summary>Distinguishes an isolated common extremum from a crossing junction on two nonlinear ruled splines.</summary>
    [Test]
    [Arguments(-1, 0, 1, 0)]
    [Arguments(1, 4, 0, 1)]
    public async Task Should_resolve_common_height_extrema_on_skew_ruled_splines(int sign, int branches, int points, int junctions)
    {
        var a = RuledRibbon(false, 1);
        var b = RuledRibbon(true, sign);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(branches);
        await Assert.That(hit.Points.Length).IsEqualTo(points);
        await Assert.That(hit.Junctions.Length).IsEqualTo(junctions);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        var critical = new Point3d(.35 / 4, 0, -.27 / 4);
        var contact = hit.Points.ToArray().Concat(hit.Junctions.ToArray()).Single();
        await Close(contact.Point.OffsetFrom(critical).Length, 0, 1e-10);
        foreach (var curve in curves)
            await Assert.That(TouchesEnd(curve.Curve, critical)).IsTrue();
        if (sign > 0)
            foreach (var reverse in new[] { false, true })
            for (var i = 0; i <= 20; i++)
            {
                var u = i / 20d;
                var s = reverse ? 1 - u : u;
                var x = 2 * u - 1 + .35 * u * (1 - u);
                var z = 2 * s - 1 - .27 * s * (1 - s);
                var y = (2 * u - 1) * (2 * u - 1);
                var witness = new Point3d(x, y, z);
                await Close(curves.Min(piece => SpatialGap(piece.Curve, witness)), 0, Tolerance);
            }
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Replays the two parallel-cylinder tangent lines in the pinned SolidCore corpus in both input orders.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_retain_the_parallel_cylinder_contact_generator(bool internalContact, bool swapped)
    {
        var a = ParallelCylinder(internalContact ? -1 : 1, 1, -1, 2);
        var b = ParallelCylinder(internalContact ? 0 : -1, internalContact ? 2 : 1, -2, 4);
        if (swapped)
            (a, b) = (b, a);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var curve = hit.Curves.ToArray().Single();
        await Assert.That(curve.Kind).IsEqualTo(SplineSectionKind.Tangent);
        await Assert.That(hit.Points.Length + hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        await Close(curve.Curve.GetArcLength(relativeTolerance: 1e-9), 2, 1e-10);
        var z = internalContact ? -2 : 0;
        await Assert.That(TouchesEnd(curve.Curve, new(0, -1, z))).IsTrue();
        await Assert.That(TouchesEnd(curve.Curve, new(0, 1, z))).IsTrue();
        for (var i = 0; i <= 16; i++)
        {
            var point = Evaluate(curve.Curve, i / 16d);
            await Close(double.Hypot(point.X, point.Z - z), 0, 1e-10);
        }
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"spline-pair-parallel-{(internalContact ? "internal" : "external")}{(swapped ? "-swapped" : "")}";
        await Assert.That((int)native[key][0]).IsEqualTo(hit.Curves.Length);
        await Assert.That((int)native[key][1]).IsEqualTo(1);
        var row = native[$"{key}-0"];
        await Assert.That(row[0]).IsEqualTo(1d);
        for (var j = 1; j < row.Length; j += 3)
            await Close(SpatialGap(curve.Curve, new(row[j], row[j + 1], row[j + 2])), 0, Tolerance);
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Clips a tangent generator against reversed and exchanged axial coordinates with different knot grids.</summary>
    [Test]
    public async Task Should_clip_a_parallel_generator_in_both_axial_charts()
    {
        var pose = new Transform3d(new(3, -2, 6), new(.8, .2, .4), new(-.2, 1.2, .35), new(.3, -.2, .9));
        var a = ParallelCylinder(1, 1, -1, 2).ElevateDegreeV(3).InsertKnotsV([.3, .6]).SwapUV().Transform(pose);
        var b = ParallelCylinder(-1, 1, -2, 4).InsertKnotsV([.48, .55]).ReverseV()
            .Reparameterize(new(2, -2, 4, 3)).Transform(pose);
        var da = new Bounds2d(.2, 0, .8, 1);
        var db = new Bounds2d(2, 0, 4, 1.5);
        var hit = SurfaceIntersections.IntersectSplines(a, da, b, db);
        var curve = hit.Curves.ToArray().Single();
        var low = pose.Transform(new Point3d(0, -.6, 0));
        var high = pose.Transform(new Point3d(0, .4, 0));
        await Assert.That(curve.Kind).IsEqualTo(SplineSectionKind.Tangent);
        await Assert.That(hit.Points.Length + hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        await Assert.That(TouchesEnd(curve.Curve, low) && TouchesEnd(curve.Curve, high)).IsTrue();
        await Close(curve.Curve.GetArcLength(relativeTolerance: 1e-9), high.OffsetFrom(low).Length, Tolerance);
        await CheckLifts(hit, a, da, b, db);
    }

    /// <summary>Retains an isolated end contact and excludes a positive gap along a common ruling.</summary>
    [Test]
    [Arguments(1, 1)]
    [Arguments(1.125, 0)]
    public async Task Should_classify_axial_touching_and_axial_separation(double start, int points)
    {
        var a = ParallelCylinder(1, 1, -1, 2);
        var b = ParallelCylinder(-1, 1, start, 2);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        await Assert.That(hit.Curves.Length + hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        await Assert.That(hit.Points.Length).IsEqualTo(points);
        if (points == 1)
            await Close(hit.Points.ToArray().Single().Point.OffsetFrom(new(0, 1, 0)).Length, 0, 1e-10);
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Returns two crossing generators when the transverse circular profiles intersect twice.</summary>
    [Test]
    public async Task Should_keep_both_crossing_parallel_generators()
    {
        var a = ParallelCylinder(.75, 1, -1, 2);
        var b = ParallelCylinder(-.75, 1, -2, 4);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var pieces = hit.Curves.ToArray();
        await Assert.That(pieces.Length).IsEqualTo(2);
        await Assert.That(hit.Points.Length + hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        var x = Math.Sqrt(1 - .75 * .75);
        foreach (var coordinate in new[] { -x, x })
        {
            var piece = pieces.Single(curve => TouchesEnd(curve.Curve, new(coordinate, -1, 0)));
            await Assert.That(piece.Kind).IsEqualTo(SplineSectionKind.Crossing);
            await Assert.That(TouchesEnd(piece.Curve, new(coordinate, 1, 0))).IsTrue();
        }
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Returns the two closed rims of an overlapping cylinder band or the common ring of axially adjacent cylinders.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_preserve_the_closed_parallel_band(bool touch, bool swapped)
    {
        var a = ParallelCylinder(0, 1, -1, 2);
        var b = ParallelCylinder(0, 1, touch ? 1 : .2, 4);
        if (swapped)
            (a, b) = (b, a);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var curves = hit.Curves.ToArray();
        await Assert.That(hit.Points.Length + hit.Junctions.Length).IsEqualTo(0);
        await Assert.That(curves.Length).IsEqualTo(touch ? 1 : 2);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(touch ? 0 : 1);
        if (!touch)
        {
            var cell = hit.Overlaps.ToArray().Single();
            var shortChart = swapped ? cell.SecondDomain : cell.FirstDomain;
            var longChart = swapped ? cell.FirstDomain : cell.SecondDomain;
            await CheckBounds(shortChart, new(0, .6, 1, 1));
            await CheckBounds(longChart, new(0, 0, 1, .2));
        }

        foreach (var station in touch ? new[] { 1d } : new[] { .2, 1d })
        {
            var piece = curves.Single(curve => Math.Abs(curve.Curve.ControlPoints[0].Y - station) <= Tolerance);
            await Assert.That(piece.Kind).IsEqualTo(touch ? SplineSectionKind.Tangent : SplineSectionKind.CoincidentBoundary);
            await Close(piece.Curve.ControlPoints[^1].OffsetFrom(piece.Curve.ControlPoints[0]).Length, 0, Tolerance);
            await Close(piece.Curve.GetArcLength(relativeTolerance: 1e-9), Math.Tau, 2e-6);
            for (var i = 0; i < 16; i++)
            {
                var angle = Math.Tau * i / 16;
                await Close(SpatialGap(piece.Curve, new(Math.Cos(angle), station, Math.Sin(angle))), 0, Tolerance);
            }
        }

        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"spline-pair-parallel-band{(touch ? "-touch" : "")}{(swapped ? "-swapped" : "")}";
        var counts = native[key];
        var expectedRims = touch ? 1 : 2;
        await Assert.That((int)counts[2]).IsEqualTo(touch ? 1 : 3);
        for (var i = 0; i < counts[0]; i++)
        {
            var row = native[$"{key}-{i}"];
            var seam = Math.Abs(row[2] - row[^2]) > .5;
            if (seam)
                expectedRims++;
            for (var j = 1; j < row.Length; j += 3)
            {
                var witness = new Point3d(row[j], row[j + 1], row[j + 2]);
                if (seam)
                {
                    await Close(double.Hypot(witness.X - 1, witness.Z), 0, Tolerance);
                    await Assert.That(new ParameterInterval(.2, 1).Contains(witness.Y, Tolerance)).IsTrue();
                }
                else
                    await Close(curves.Min(piece => SpatialGap(piece.Curve, witness)), 0, Tolerance);
            }
        }
        await Assert.That((int)counts[0]).IsEqualTo(expectedRims);
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Retains both profile cuts and both axial cuts in the original coordinates of a sheared parallel band.</summary>
    [Test]
    public async Task Should_clip_a_reversed_coincident_band_on_both_axes()
    {
        var pose = new Transform3d(new(1, -2, 3), new(1, .35, 0), new(0, 1, 0), new(0, -.25, 1));
        var a = ParallelCylinder(0, 1, -1, 2).ElevateDegreeU(3).InsertKnotsU([.4]).SwapUV().Transform(pose);
        var b = ParallelCylinder(0, 1, 0, 4).ReverseU().ReverseV().Transform(pose);
        var da = new Bounds2d(0, .2, 1, .8);
        var db = new Bounds2d(.1, .5, .6, 1);
        var hit = SurfaceIntersections.IntersectSplines(a, da, b, db);
        var band = hit.Overlaps.ToArray().Single();
        var pieces = hit.Curves.ToArray();
        await Assert.That(hit.Points.Length + hit.Junctions.Length).IsEqualTo(0);
        await Assert.That(pieces.Length).IsEqualTo(4);
        await Assert.That(pieces.All(piece => piece.Kind == SplineSectionKind.CoincidentBoundary)).IsTrue();
        var expectedA = new Bounds2d(.5, .4, 1, .8);
        var expectedB = new Bounds2d(.2, .75, .6, 1);
        await CheckBounds(band.FirstDomain, expectedA);
        await CheckBounds(band.SecondDomain, expectedB);
        var reference = ParallelCylinder(0, 1, -1, 2);
        foreach (var station in new[] { 0d, 1d })
        {
            var v = (station + 1) / 2;
            for (var i = 0; i <= 12; i++)
            {
                var u = .4 + .4 * i / 12;
                var witness = pose.Transform(reference.Evaluate(u, v));
                await Close(pieces.Min(piece => SpatialGap(piece.Curve, witness)), 0, Tolerance);
            }
        }
        foreach (var u in new[] { .4, .8 })
        {
            var point = reference.Evaluate(u, .5);
            for (var i = 0; i <= 8; i++)
            {
                var witness = pose.Transform(new Point3d(point.X, i / 8d, point.Z));
                await Close(pieces.Min(piece => SpatialGap(piece.Curve, witness)), 0, Tolerance);
            }
        }
        foreach (var piece in pieces)
            for (var i = 0; i <= 8; i++)
            {
                var u = Evaluate(piece.FirstParameters, i / 8d);
                var v = Evaluate(piece.SecondParameters, i / 8d);
                await Assert.That(expectedA.Contains(new Point2d(u.X, u.Y), 1e-11)).IsTrue();
                await Assert.That(expectedB.Contains(new Point2d(v.X, v.Y), 1e-11)).IsTrue();
            }
        await CheckLifts(hit, a, da, b, db);
    }

    /// <summary>Pairs overlapping circular profiles through a non-affine rational map and clips both original charts.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_return_a_parallel_band_with_fractional_linear_profile_coordinates(bool clipped)
    {
        const double weight = 1.2;
        var quarter = new Bounds2d(0, 0, .25, 1);
        var a = ParallelCylinder(0, 1, -1, 2).Extract(quarter).Reparameterize(Full);
        var b = WarpChart(ParallelCylinder(0, 1, .2, 4).Extract(quarter).Reparameterize(Full), weight, 1);
        var da = clipped ? new Bounds2d(.2, 0, .8, 1) : Full;
        var db = clipped ? new Bounds2d(.3, 0, .9, 1) : Full;
        var hit = SurfaceIntersections.IntersectSplines(a, da, b, db);
        var cells = hit.Overlaps.ToArray();
        var curves = hit.Curves.ToArray();
        await Assert.That(hit.Points.Length + hit.Junctions.Length).IsEqualTo(0);
        await Assert.That(curves.Length).IsEqualTo(4);
        await Assert.That(curves.All(piece => piece.Kind == SplineSectionKind.CoincidentBoundary)).IsTrue();
        var range = clipped ? new ParameterInterval(Warp(.3, weight), .8) : Full.U;
        await CheckBounds(cells.Single().FirstDomain, new(range, new(.6, 1)));
        await CheckBounds(cells.Single().SecondDomain, new(Warp(range.Min, 1 / weight), 0, Warp(range.Max, 1 / weight), .2));
        foreach (var axial in new[] { .6, 1d })
            for (var i = 0; i <= 12; i++)
            {
                var witness = a.Evaluate(range.Evaluate(i / 12d), axial);
                await Close(curves.Min(piece => SpatialGap(piece.Curve, witness)), 0, Tolerance);
            }
        await CheckLifts(hit, a, da, b, db);
    }

    /// <summary>Replays the isolated point and straight line contacts of the SolidCore corpus.</summary>
    [Test]
    [Arguments("cylinder-plane-line", false)]
    [Arguments("cylinder-plane-line", true)]
    [Arguments("parabolic-cylinder-plane-line", false)]
    [Arguments("parabolic-cylinder-plane-line", true)]
    [Arguments("cubic-plane-line", false)]
    [Arguments("cubic-plane-line", true)]
    [Arguments("quartic-ridge-plane-line", false)]
    [Arguments("quartic-ridge-plane-line", true)]
    [Arguments("sphere-plane-point", false)]
    [Arguments("sphere-plane-point", true)]
    [Arguments("paraboloid-plane-point", false)]
    [Arguments("paraboloid-plane-point", true)]
    public async Task Should_match_local_tangencies_in_the_solidcore_corpus(string name, bool swapped)
    {
        var a = name switch
        {
            "cylinder-plane-line" => ParallelCylinder(1, 1, -1, 2),
            "parabolic-cylinder-plane-line" => CorpusRidge(2),
            "cubic-plane-line" => CorpusRidge(3),
            "quartic-ridge-plane-line" => CorpusRidge(4),
            "sphere-plane-point" => FullSphereSpline().Transform(new(new(0, 0, 1),
                new(1, 0, 0), new(0, 1, 0), new(0, 0, 1))),
            "paraboloid-plane-point" => CorpusQuadraticGraph(1, 1),
            _ => throw new ArgumentOutOfRangeException(nameof(name))
        };
        var b = CorpusPlane();
        if (swapped)
            (a, b) = (b, a);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"spline-pair-{name}{(swapped ? "-swapped" : "")}";
        var row = native[$"{key}-0"];
        await Assert.That(hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        if (name.EndsWith("-point", StringComparison.Ordinal))
        {
            await Assert.That(hit.Curves.Length).IsEqualTo(0);
            var point = hit.Points.ToArray().Single();
            await Assert.That(native[key]).IsEquivalentTo(new[] { 0d, 1d, 0d });
            await Assert.That(row[0]).IsEqualTo(2d);
            await Close(point.Point.OffsetFrom(default).Length, 0, Tolerance);
            for (var i = 1; i < row.Length; i += 3)
                await Close(point.Point.OffsetFrom(new(row[i], row[i + 1], row[i + 2])).Length, 0, Tolerance);
        }
        else
        {
            await Assert.That(hit.Points.Length).IsEqualTo(0);
            var line = hit.Curves.ToArray().Single();
            await Assert.That(native[key]).IsEquivalentTo(new[] { 1d, 0d, 1d });
            await Assert.That(row[0]).IsEqualTo(1d);
            await Assert.That(line.Kind).IsEqualTo(SplineSectionKind.Tangent);
            await Close(line.Curve.GetArcLength(), 2, Tolerance);
            for (var i = 0; i <= 16; i++)
                await Close(SpatialGap(line.Curve, new(0, i / 8d - 1, 0)), 0, Tolerance);
            // Use the native corpus spatial gate for higher-order traces. The analytic line
            // and both lifted charts still have to pass at the managed section tolerance.
            var nativeTolerance = name is "cubic-plane-line" or "quartic-ridge-plane-line" ? 1e-4 : Tolerance;
            for (var i = 1; i < row.Length; i += 3)
                await Close(SpatialGap(line.Curve, new(row[i], row[i + 1], row[i + 2])), 0, nativeTolerance);
        }
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Preserves the four crossing branches and two UV lifts at each quadratic saddle.</summary>
    [Test]
    [Arguments(false, false, false)]
    [Arguments(false, true, false)]
    [Arguments(true, false, false)]
    [Arguments(true, true, false)]
    [Arguments(false, false, true)]
    [Arguments(false, true, true)]
    [Arguments(true, false, true)]
    [Arguments(true, true, true)]
    public async Task Should_match_the_quadratic_saddle_nodes_in_the_solidcore_corpus(bool twoCylinders, bool swapped, bool edited)
    {
        var a = CorpusQuadraticGraph(1, twoCylinders ? 0 : -1);
        var b = twoCylinders ? CorpusQuadraticGraph(0, 1) : CorpusPlane();
        if (edited)
        {
            if (twoCylinders)
            {
                a = a.InsertKnotsU([.31, .61]).ReverseV();
                b = b.InsertKnotsV([.42, .63]).SwapUV();
            }
            else
                a = a.InsertKnotsU([.23, .5, .6]).InsertKnotsV([.35, .5, .71]);
        }
        if (swapped)
            (a, b) = (b, a);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var curves = hit.Curves.ToArray();
        var junction = hit.Junctions.ToArray().Single();
        await Assert.That(curves.Length).IsEqualTo(4);
        await Assert.That(hit.Points.Length + hit.Overlaps.Length).IsEqualTo(0);
        await Close(junction.Point.OffsetFrom(default).Length, 0, Tolerance);
        foreach (var piece in curves)
        {
            await Assert.That(piece.Kind).IsEqualTo(SplineSectionKind.Crossing);
            var start = Evaluate(piece.Curve, 0);
            var end = Evaluate(piece.Curve, 1);
            await Close(Math.Min(start.OffsetFrom(junction.Point).Length, end.OffsetFrom(junction.Point).Length), 0, Tolerance);
            await Close(Math.Max(start.OffsetFrom(junction.Point).Length, end.OffsetFrom(junction.Point).Length),
                Math.Sqrt(twoCylinders ? 3 : 2), Tolerance);
            for (var i = 0; i <= 16; i++)
            {
                var p = Evaluate(piece.Curve, i / 16d);
                await Close(Math.Abs(p.X), Math.Abs(p.Y), Tolerance);
                await Close(p.Z, twoCylinders ? p.X * p.X : 0, Tolerance);
            }
        }
        foreach (var x in new[] { -1d, 1d })
        foreach (var y in new[] { -1d, 1d })
        {
            var corner = new Point3d(x, y, twoCylinders ? 1 : 0);
            await Close(curves.Min(piece => SpatialGap(piece.Curve, corner)), 0, Tolerance);
        }

        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var name = twoCylinders ? "parabolic-cylinders-crossing-node" : "saddle-plane-node";
        var key = $"spline-pair-{name}{(swapped ? "-swapped" : "")}";
        await Assert.That(native[key]).IsEquivalentTo(new[] { 4d, 0d, 0d });
        for (var i = 0; i < 4; i++)
        {
            var row = native[$"{key}-{i}"];
            await Assert.That(row[0]).IsEqualTo(0d);
            for (var j = 1; j < row.Length; j += 3)
            {
                var sample = new Point3d(row[j], row[j + 1], row[j + 2]);
                await Close(curves.Min(piece => SpatialGap(piece.Curve, sample)), 0, 4 * Tolerance);
            }
        }
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Replays the quartic circle with a spline plane and checks the full tangent ring in both orders.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_the_quartic_tangent_circle_in_the_solidcore_corpus(bool swapped)
    {
        var a = Wr75TangentCircle.Quartic();
        var b = Wr75TangentCircle.PlanarSpline();
        if (swapped)
            (a, b) = (b, a);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var ring = hit.Curves.ToArray().Single();
        await Assert.That(ring.Kind).IsEqualTo(SplineSectionKind.Tangent);
        await Assert.That(hit.Points.Length + hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        await Close(ring.Curve.GetArcLength(relativeTolerance: 1e-9), Math.Tau, 3 * Tolerance);
        await Close(Evaluate(ring.Curve, 0).OffsetFrom(Evaluate(ring.Curve, 1)).Length, 0, Tolerance);
        for (var i = 0; i < 36; i++)
        {
            var angle = i * Math.Tau / 36;
            await Close(SpatialGap(ring.Curve, new(Math.Cos(angle), Math.Sin(angle), 0)), 0, Tolerance);
        }

        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = swapped ? "spline-pair-quartic-plane-circle-swapped" : "spline-pair-quartic-plane-circle";
        await Assert.That(native[key]).IsEquivalentTo(new[] { 1d, 0d, 1d });
        var row = native[$"{key}-0"];
        await Assert.That(row[0]).IsEqualTo(1d);
        for (var i = 1; i < row.Length; i += 3)
            await Close(SpatialGap(ring.Curve, new(row[i], row[i + 1], row[i + 2])), 0, 1e-4);
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Checks that shifting the plane off the saddle preserves two disconnected hyperbola branches.</summary>
    [Test]
    public async Task Should_preserve_the_open_gap_of_a_displaced_saddle()
    {
        const double level = 1e-4;
        var a = CorpusQuadraticGraph(1, -1);
        var b = CorpusPlane(level);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var pieces = hit.Curves.ToArray();
        await Assert.That(pieces.Length).IsEqualTo(2);
        await Assert.That(hit.Points.Length + hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        foreach (var sign in new[] { -1d, 1d })
        {
            var piece = pieces.Single(piece => Math.Sign(Evaluate(piece.Curve, .5).X) == sign);
            await Assert.That(piece.Kind).IsEqualTo(SplineSectionKind.Crossing);
            await Close(SpatialGap(piece.Curve, new(sign * Math.Sqrt(level), 0, level)), 0, Tolerance);
            for (var i = 0; i <= 20; i++)
            {
                var p = Evaluate(piece.Curve, i / 20d);
                await Assert.That(sign * p.X).IsGreaterThanOrEqualTo(Math.Sqrt(level) - Tolerance);
                await Close(p.X * p.X - p.Y * p.Y, level, 4 * Tolerance);
            }
        }
        await CheckLifts(hit, a, Full, b, Full);
    }

    private static BSplineSurface CorpusPlane(double height = 0) =>
        new(1, 1, [new(-2, -2, height), new(-2, 2, height), new(2, -2, height), new(2, 2, height)],
            [0, 0, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface CorpusQuadraticGraph(double xSquare, double ySquare)
    {
        var controls = new Point3d[9];
        ReadOnlySpan<double> squared = [1, -1, 1];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            controls[3 * i + j] = new(i - 1, j - 1, xSquare * squared[i] + ySquare * squared[j]);
        return new(2, 2, controls, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
    }

    private static BSplineSurface CorpusRidge(int degree)
    {
        var controls = new Point3d[2 * (degree + 1)];
        var knots = new double[controls.Length];
        knots.AsSpan(degree + 1).Fill(1);
        for (var i = 0; i <= degree; i++)
        {
            var x = 2d * i / degree - 1;
            var z = (degree - i) % 2 == 0 ? 1 : -1;
            controls[2 * i] = new(x, -1, z);
            controls[2 * i + 1] = new(x, 1, z);
        }
        return new(degree, 1, controls, knots, [0, 0, 1, 1]);
    }

    private static async Task CheckBounds(Bounds2d actual, Bounds2d expected)
    {
        await Close(UvGap(actual.Min, expected.Min), 0, 1e-10);
        await Close(UvGap(actual.Max, expected.Max), 0, 1e-10);
    }

    /// <summary>Replays the closed tangent ring of the rational sphere inside a rational cylinder in both input orders.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_trace_the_tangent_ring_of_the_sphere_in_a_cylinder(bool swapped)
    {
        var a = FullSphereSpline();
        var b = FullCylinder(true);
        if (swapped)
            (a, b) = (b, a);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var ring = hit.Curves.ToArray().Single();
        await Assert.That(ring.Kind).IsEqualTo(SplineSectionKind.Tangent);
        await Assert.That(hit.Points.Length + hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        await Close(ring.Curve.GetArcLength(), Math.Tau, Tolerance);
        await Close(ring.Curve.ControlPoints[0].OffsetFrom(ring.Curve.ControlPoints[^1]).Length, 0, Tolerance);
        for (var i = 0; i < 32; i++)
        {
            var angle = i * Math.Tau / 32;
            await Close(SpatialGap(ring.Curve, new(0, Math.Cos(angle), Math.Sin(angle))), 0, Tolerance);
        }
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = swapped ? "spline-pair-sphere-in-cylinder-swapped" : "spline-pair-sphere-in-cylinder";
        await Assert.That(native[key]).IsEquivalentTo(new[] { 1d, 1d });
        var points = native[$"{key}-0"];
        await Assert.That(points[0]).IsEqualTo(1d);
        for (var i = 1; i < points.Length; i += 3)
            await Close(SpatialGap(ring.Curve, new(points[i], points[i + 1], points[i + 2])), 0, Tolerance);
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Clips the tangent ring to the common angular sector after rotation, axis exchange, and UV reversal.</summary>
    [Test]
    public async Task Should_clip_a_tangent_ring_with_shifted_angular_charts()
    {
        var pose = new Transform3d(new(5, -3, 2), new(0, .6, .8), new(1, 0, 0), new(0, .8, -.6));
        var a = FullSphereSpline().InsertKnotsU([.56]).SwapUV().Transform(pose);
        var b = FullCylinder(true).Transform(AboutX(Math.PI / 4)).ReverseU().ReverseV()
            .Reparameterize(new(-4, 2, 8, 6)).Transform(pose);
        var da = new Bounds2d(.36, .25, .67, .75);
        var db = new Bounds2d(-1, 3, 5, 5);
        var hit = SurfaceIntersections.IntersectSplines(a, da, b, db);
        var piece = hit.Curves.ToArray().Single();
        await Assert.That(piece.Kind).IsEqualTo(SplineSectionKind.Tangent);
        await Assert.That(hit.Points.Length + hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        await Close(piece.Curve.GetArcLength(), 3 * Math.PI / 4, Tolerance);
        for (var i = 0; i <= 16; i++)
        {
            var angle = 3 * Math.PI / 4 + 3 * Math.PI / 4 * i / 16;
            var witness = pose.Transform(new Point3d(0, Math.Cos(angle), Math.Sin(angle)));
            await Close(SpatialGap(piece.Curve, witness), 0, Tolerance);
        }
        await CheckLifts(hit, a, da, b, db);
    }

    /// <summary>Preserves crossing rings for a smaller cylinder and excludes a separated coaxial support.</summary>
    [Test]
    [Arguments(.8, 2)]
    [Arguments(1.01, 0)]
    public async Task Should_distinguish_crossing_revolution_sections_from_separation(double radius, int count)
    {
        var a = FullSphereSpline();
        var b = FullCylinder(true).Transform(new(default, new(1, 0, 0), new(0, radius, 0), new(0, 0, radius)));
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var rings = hit.Curves.ToArray();
        await Assert.That(rings.Length).IsEqualTo(count);
        await Assert.That(hit.Points.Length + hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        if (count != 0)
        {
            var x = Math.Sqrt(1 - radius * radius);
            foreach (var station in new[] { -x, x })
            {
                var ring = rings.Single(piece => Math.Abs(piece.Curve.ControlPoints[0].X - station) <= Tolerance);
                await Assert.That(ring.Kind).IsEqualTo(SplineSectionKind.Crossing);
                await Close(ring.Curve.GetArcLength(), radius * Math.Tau, Tolerance);
                for (var i = 0; i <= 16; i++)
                {
                    var p = Evaluate(ring.Curve, i / 16d);
                    await Close(p.X, station, Tolerance);
                    await Close(double.Hypot(p.Y, p.Z), radius, Tolerance);
                }
            }
        }
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Retains an isolated angular endpoint and emits only the arc when a circular seam shares an endpoint with it.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_distinguish_an_angular_endpoint_from_a_seam_copy(bool touch)
    {
        var a = FullSphereSpline();
        var b = FullCylinder(true);
        var da = touch ? new Bounds2d(0, 0, .25, 1) : Full;
        var db = new Bounds2d(touch ? .25 : 0, 0, .5, 1);
        var hit = SurfaceIntersections.IntersectSplines(a, da, b, db);
        await Assert.That(hit.Curves.Length).IsEqualTo(touch ? 0 : 1);
        await Assert.That(hit.Points.Length).IsEqualTo(touch ? 1 : 0);
        await Assert.That(hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        if (touch)
            await Close(hit.Points.ToArray().Single().Point.OffsetFrom(new(0, 0, 1)).Length, 0, Tolerance);
        else
            await Close(hit.Curves.ToArray().Single().Curve.GetArcLength(), Math.PI, Tolerance);
        await CheckLifts(hit, a, da, b, db);
    }

    /// <summary>Measures both axes of a common spherical patch with shifted longitudes and a reversed meridian chart.</summary>
    [Test]
    public async Task Should_keep_the_four_edges_of_a_common_spherical_patch()
    {
        var a = FullSphereSpline();
        var b = FullSphereSpline().ElevateDegreeV(3).InsertKnotsV([.35]).ReverseV().SwapUV().Transform(AboutX(Math.PI / 4));
        var da = new Bounds2d(.25, .2, .75, .7);
        var db = new Bounds2d(.35, .25, .7, .75);
        var hit = SurfaceIntersections.IntersectSplines(a, da, b, db);
        var band = hit.Overlaps.ToArray().Single();
        var edges = hit.Curves.ToArray();
        await Assert.That(edges.Length).IsEqualTo(4);
        await Assert.That(edges.All(curve => curve.Kind == SplineSectionKind.CoincidentBoundary)).IsTrue();
        await Assert.That(hit.Points.Length + hit.Junctions.Length).IsEqualTo(0);
        var expected = new Bounds2d(.375, .3, .75, .65);
        await CheckBounds(band.FirstDomain, expected);
        await CheckBounds(band.SecondDomain, new(.35, .25, .7, .625));
        for (var i = 0; i <= 12; i++)
        {
            var u = expected.U.Evaluate(i / 12d);
            var v = expected.V.Evaluate(i / 12d);
            await CheckEdge(u, expected.Min.Y);
            await CheckEdge(u, expected.Max.Y);
            await CheckEdge(expected.Min.X, v);
            await CheckEdge(expected.Max.X, v);
        }
        await CheckLifts(hit, a, da, b, db);

        async Task CheckEdge(double u, double v) =>
            await Close(edges.Min(edge => SpatialGap(edge.Curve, a.Evaluate(u, v))), 0, Tolerance);
    }

    /// <summary>Reports a shared pole when the two angular windows have no common longitude.</summary>
    [Test]
    public async Task Should_keep_a_pole_between_disjoint_angular_charts()
    {
        var a = FullSphereSpline();
        var da = new Bounds2d(.05, 0, .2, .35);
        var db = new Bounds2d(.4, 0, .62, .25);
        var hit = SurfaceIntersections.IntersectSplines(a, da, a, db);
        await Assert.That(hit.Curves.Length + hit.Overlaps.Length + hit.Junctions.Length).IsEqualTo(0);
        await Close(hit.Points.ToArray().Single().Point.OffsetFrom(new(-1, 0, 0)).Length, 0, Tolerance);
        await CheckLifts(hit, a, da, a, db);
    }

    /// <summary>Pairs two complete spherical charts without emitting their longitude seams or collapsed poles as boundaries.</summary>
    [Test]
    public async Task Should_pair_closed_revolution_charts_with_different_seams()
    {
        var a = FullSphereSpline();
        var b = FullSphereSpline().ReverseV().Transform(AboutX(Math.PI / 4));
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        await Assert.That(hit.Curves.Length + hit.Points.Length + hit.Junctions.Length).IsEqualTo(0);
        var cells = hit.Overlaps.ToArray();
        await Assert.That(cells.Length).IsEqualTo(2);
        await Close(cells.Sum(cell => cell.FirstDomain.Width), 1, 1e-10);
        await Close(cells.Sum(cell => cell.SecondDomain.Width), 1, 1e-10);
        foreach (var cell in cells)
        {
            await Close(cell.FirstDomain.Min.Y, 0, 1e-10);
            await Close(cell.FirstDomain.Max.Y, 1, 1e-10);
            await Close(cell.SecondDomain.Min.Y, 0, 1e-10);
            await Close(cell.SecondDomain.Max.Y, 1, 1e-10);
        }
    }

    /// <summary>Replays the torus tangent circle with a bilinear spline plane in both operand orders.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_trace_a_torus_touching_an_affine_plane_spline(bool swapped)
    {
        var a = FullTorusSpline();
        var b = Wr75TangentCircle.PlanarSpline();
        if (swapped)
            (a, b) = (b, a);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var ring = hit.Curves.ToArray().Single();
        await Assert.That(ring.Kind).IsEqualTo(SplineSectionKind.Tangent);
        await Assert.That(hit.Points.Length + hit.Overlaps.Length + hit.Junctions.Length).IsEqualTo(0);
        await Close(ring.Curve.GetArcLength(), 2 * Math.Tau, 2e-6);
        await Close(ring.Curve.ControlPoints[0].OffsetFrom(ring.Curve.ControlPoints[^1]).Length, 0, Tolerance);
        for (var i = 0; i < 32; i++)
        {
            var angle = i * Math.Tau / 32;
            await Close(SpatialGap(ring.Curve, new(2 * Math.Cos(angle), 2 * Math.Sin(angle), 0)), 0, Tolerance);
        }
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = swapped ? "spline-pair-torus-plane-circle-swapped" : "spline-pair-torus-plane-circle";
        await Assert.That(native[key]).IsEquivalentTo(new[] { 1d, 1d });
        var points = native[$"{key}-0"];
        await Assert.That(points[0]).IsEqualTo(1d);
        for (var i = 1; i < points.Length; i += 3)
            await Close(SpatialGap(ring.Curve, new(points[i], points[i + 1], points[i + 2])), 0, Tolerance);
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Clips the tangent ring through the source knot lines of an elevated and reparameterized plane.</summary>
    [Test]
    public async Task Should_clip_a_tangent_ring_with_an_edited_affine_spline_chart()
    {
        var a = FullTorusSpline();
        var b = Wr75TangentCircle.PlanarSpline().ElevateDegreeU(3).InsertKnotsU([.55, .68])
            .InsertKnotsV([.62]).SwapUV().ReverseV().Reparameterize(new(2, -4, 6, 8));
        var db = new Bounds2d(4, -4, 6, 2);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, db);
        var arc = hit.Curves.ToArray().Single();
        await Assert.That(arc.Kind).IsEqualTo(SplineSectionKind.Tangent);
        await Assert.That(hit.Points.Length + hit.Overlaps.Length + hit.Junctions.Length).IsEqualTo(0);
        await Close(arc.Curve.GetArcLength(), Math.PI, 2e-6);
        for (var i = 0; i <= 20; i++)
        {
            var angle = i * Math.PI / 40;
            await Close(SpatialGap(arc.Curve, new(2 * Math.Cos(angle), 2 * Math.Sin(angle), 0)), 0, Tolerance);
        }
        await CheckLifts(hit, a, Full, b, db);
    }

    private static bool TouchesEnd(BSplineCurve curve, Point3d point) =>
        curve.ControlPoints[0].OffsetFrom(point).Length <= Tolerance ||
        curve.ControlPoints[^1].OffsetFrom(point).Length <= Tolerance;

    private static async Task CheckSteinmetzPoint(Point3d point)
    {
        await Close(double.Hypot(point.X, point.Y), 1, Tolerance);
        await Close(double.Hypot(point.Y, point.Z), 1, Tolerance);
        await Close(Math.Abs(point.X), Math.Abs(point.Z), Tolerance);
    }

    /// <summary>Verifies a split-cell closed intersection found wholly inside two different UV charts.</summary>
    [Test]
    public async Task Should_find_an_interior_loop_without_any_outer_boundary_seed()
    {
        var a = Graph(0);
        var b = WideLoopWithRationalChart();
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(1);
        await Close(curves[0].Curve.ControlPoints[0].OffsetFrom(curves[0].Curve.ControlPoints[^1]).Length, 0, 1e-10);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        await CheckCircularProjection(curves);
        // The entire analytical circle is inside the two original UV rectangles.
        for (var i = 0; i < 32; i++)
        {
            var angle = i * Math.Tau / 32;
            var x = Math.Cos(angle) * Math.Sqrt(.5);
            var y = Math.Sin(angle) * Math.Sqrt(.5);
            var p = new Point3d(x, y, .085 + .11 * x * y);
            await Close(curves.Min(piece => SpatialGap(piece.Curve, p)), 0, 3e-6);
        }
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Verifies contacts when two affine projection charts have different spatial footprints.</summary>
    [Test]
    [Arguments(3, 0, 1)]
    [Arguments(4, 1, 0)]
    public async Task Should_keep_tangencies_across_different_footprints(int kind, int curves, int points)
    {
        var a = Graph(0);
        var b = Graph(new(-1.2, 1.05), new(-1.15, 1.4), kind, true);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, Full);
        await Assert.That(hit.Curves.Length).IsEqualTo(curves);
        await Assert.That(hit.Points.Length).IsEqualTo(points);
        if (points != 0)
            await Close(hit.Points.ToArray().Single().Point.OffsetFrom(default).Length, 0, 1e-8);
        if (curves != 0)
        {
            var curve = hit.Curves.ToArray().Single();
            await Assert.That(curve.Kind).IsEqualTo(SplineSectionKind.Tangent);
            await Close(Math.Abs(curve.Curve.ControlPoints[0].Y - curve.Curve.ControlPoints[^1].Y), 2, 1e-8);
        }
        await CheckLifts(hit, a, Full, b, Full);
    }

    /// <summary>Verifies common-chart sections after affine reparameterization, reversal, knot insertion, and degree elevation.</summary>
    [Test]
    public async Task Should_keep_original_uv_coordinates_across_different_knot_layouts()
    {
        var a = Graph(0).ElevateDegreeU(3).InsertKnotsU([.2, .6]).InsertKnotsV([.25]);
        var db = new Bounds2d(2, -3, 5, 7);
        var b = Graph(2, reverse: true).InsertKnotsU([.37]).InsertKnotsV([.6]).Reparameterize(db);
        var hit = SurfaceIntersections.IntersectSplines(a, Full, b, db);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(1);
        await CheckCircularProjection(curves);
        await CheckLifts(hit, a, Full, b, db);
    }

    /// <summary>Verifies that a common closed edge or corner survives when the active rectangles have no common interior.</summary>
    [Test]
    [Arguments(false, 1, 0)]
    [Arguments(true, 0, 1)]
    public async Task Should_keep_the_shared_edge_or_corner(bool corner, int curves, int points)
    {
        var a = Graph(0);
        var da = new Bounds2d(0, 0, .5, .5);
        var db = new Bounds2d(.5, corner ? .5 : .2, 1, 1);
        var hit = SurfaceIntersections.IntersectSplines(a, da, a, db);
        await Assert.That(hit.Curves.Length).IsEqualTo(curves);
        await Assert.That(hit.Points.Length).IsEqualTo(points);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        await CheckLifts(hit, a, da, a, db);
    }

    internal static BSplineSurface Graph(int kind, bool reverse = false) =>
        Graph(new(-1, 1), new(-1, 1), kind, reverse);

    private static BSplineSurface WideLoopWithRationalChart()
    {
        const double shear = .12;
        var (x, xx) = ElevatedQuadratic(-1.2, .14, 1.05);
        var (y, yy) = ElevatedQuadratic(-1.15, -.02, 1.4);
        var controls = new Point3d[25];
        for (var i = 0; i < 5; i++)
        for (var j = 0; j < 5; j++)
        {
            var mixed = x[i] * y[j];
            var radiusSquared = xx[i] + 2 * shear * mixed + (1 + shear * shear) * yy[j];
            controls[5 * i + j] = new(x[i] + shear * y[j], y[j],
                1.17 * radiusSquared + .11 * (mixed + shear * yy[j]) - .5);
        }
        double[] knots = [0, 0, 0, 0, 0, 1, 1, 1, 1, 1];
        return WarpChart(new(4, 4, controls, knots, knots), .91, 1.07);
    }

    private static BSplineSurface WarpedGraph(int kind, bool reverse = false, double xMid = .22, double yMid = -.19,
        bool rational = true)
    {
        var (x, xx) = ElevatedQuadratic(-1, xMid, 1);
        var (y, yy) = ElevatedQuadratic(-1, yMid, 1);
        var controls = new Point3d[25];
        for (var i = 0; i < 5; i++)
        for (var j = 0; j < 5; j++)
        {
            var ix = reverse ? 4 - i : i;
            var radiusSquared = xx[ix] + yy[j];
            var mixed = x[ix] * y[j];
            var offset = kind switch
            {
                3 => radiusSquared,
                4 => xx[ix],
                5 => mixed,
                _ => 0,
            };
            controls[5 * i + j] = new(x[ix], y[j], .17 * radiusSquared + .11 * mixed + offset);
        }
        double[] knots = [0, 0, 0, 0, 0, 1, 1, 1, 1, 1];
        var graph = new BSplineSurface(4, 4, controls, knots, knots);
        return rational ? WarpChart(graph, .94, 1.07) : graph;
    }

    private static (double[] Coordinate, double[] Square) ElevatedQuadratic(double a, double b, double c) =>
        ([a, (a + b) / 2, (a + 4 * b + c) / 6, (b + c) / 2, c],
         [a * a, a * b, (a * c + 2 * b * b) / 3, b * c, c * c]);

    private static BSplineSurface RationalGraph(int kind)
    {
        double[] wu = [1, 1.22, .92];
        double[] wv = [.96, 1.14, 1];
        double[] xu = [-wu[0], .22 * wu[1], wu[2]];
        double[] yv = [-wv[0], -.19 * wv[1], wv[2]];
        var u2 = Multiply(wu, wu);
        var v2 = Multiply(wv, wv);
        var x = Multiply(xu, wu);
        var y = Multiply(yv, wv);
        var xx = Multiply(xu, xu);
        var yy = Multiply(yv, yv);
        var controls = new Point3d[25];
        var weights = new double[25];
        for (var i = 0; i < 5; i++)
        for (var j = 0; j < 5; j++)
        {
            var weight = u2[i] * v2[j];
            var squaredU = xx[i] * v2[j];
            var squaredV = u2[i] * yy[j];
            var offset = kind == 3 ? squaredU + squaredV : squaredU;
            var height = .17 * (squaredU + squaredV) + .11 * x[i] * y[j] + offset;
            controls[5 * i + j] = new(x[i] / u2[i], y[j] / v2[j], height / weight);
            weights[5 * i + j] = weight;
        }
        double[] knots = [0, 0, 0, 0, 0, 1, 1, 1, 1, 1];
        return new(4, 4, controls, knots, knots, weights);

        static double[] Multiply(double[] a, double[] b) =>
            [a[0] * b[0], (a[0] * b[1] + a[1] * b[0]) / 2,
             (a[0] * b[2] + 4 * a[1] * b[1] + a[2] * b[0]) / 6,
             (a[1] * b[2] + a[2] * b[1]) / 2, a[2] * b[2]];
    }

    private static BSplineSurface WarpChart(BSplineSurface graph, double u, double v)
    {
        var weights = new double[graph.ControlPoints.Length];
        var source = graph.Weights;
        for (var i = 0; i < graph.ControlPointCountU; i++)
        for (var j = 0; j < graph.ControlPointCountV; j++)
        {
            var index = i * graph.ControlPointCountV + j;
            weights[index] = (source.IsEmpty ? 1 : source[index]) * Math.Pow(u, i) * Math.Pow(v, j);
        }
        return new(graph.DegreeU, graph.DegreeV, graph.ControlPoints, graph.KnotsU, graph.KnotsV, weights);
    }

    private static double Warp(double value, double ratio) => ratio * value / (1 - value + ratio * value);

    private static double UvGap(Point2d a, Point2d b) => double.Hypot(a.X - b.X, a.Y - b.Y);

    private static BSplineSurface Graph(ParameterInterval x, ParameterInterval y, int kind, bool reverse)
    {
        double[] sx = [x.Min * x.Min, x.Min * x.Max, x.Max * x.Max];
        double[] sy = [y.Min * y.Min, y.Min * y.Max, y.Max * y.Max];
        var controls = new Point3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        {
            var ix = reverse ? 2 - i : i;
            var u = x.Evaluate(ix / 2d);
            var v = y.Evaluate(j / 2d);
            var r = sx[ix] + sy[j];
            var difference = kind switch
            {
                1 => u - .3 * v,
                2 => r - .5,
                3 => r,
                4 => sx[ix],
                5 => u * v,
                6 => r + .3,
                _ => 0,
            };
            controls[3 * i + j] = new(u, v, .17 * r + .11 * u * v + difference);
        }
        return new(2, 2, controls, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
    }

    private static BSplineSurface Cylinder(bool crossed)
    {
        var controls = new List<Point3d>();
        var weights = new List<double>();
        foreach (var (x, y, w) in new[] { (1d, 0d, 1d), (1d, 1d, Math.Sqrt(.5)), (0d, 1d, 1d) })
        foreach (var h in new[] { -1d, 1d })
        {
            controls.Add(crossed ? new(h, .8 * x, .8 * y) : new(x, y, h));
            weights.Add(w);
        }
        return new(2, 1, controls.ToArray(), [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], weights.ToArray());
    }

    private static BSplineSurface FullCylinder(bool crossed)
    {
        var w = Math.Sqrt(.5);
        (double X, double Y, double W)[] circle =
            [(1, 0, 1), (1, 1, w), (0, 1, 1), (-1, 1, w), (-1, 0, 1),
             (-1, -1, w), (0, -1, 1), (1, -1, w), (1, 0, 1)];
        var points = new List<Point3d>();
        var weights = new List<double>();
        foreach (var (x, y, weight) in circle)
        foreach (var h in new[] { -2d, 2d })
        {
            points.Add(crossed ? new(h, x, y) : new(x, y, h));
            weights.Add(weight);
        }
        return new(2, 1, points.ToArray(), [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], [0, 0, 1, 1], weights.ToArray());
    }

    private static BSplineSurface RuledRibbon(bool crossed, int sign)
    {
        double[] profile = [-1, (crossed ? -.27 : .35) / 2, 1];
        double[] levels = [sign, -sign, sign];
        var points = new Point3d[6];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 2; j++)
        {
            var axial = 4 * j - 2;
            points[2 * i + j] = crossed ? new(axial, levels[i], profile[i]) : new(profile[i], levels[i], axial);
        }
        return new(2, 1, points, [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
    }

    private static BSplineSurface ParallelCylinder(double centerZ, double radius, double start, double length) =>
        FullCylinder(false).Transform(new(new(0, start + length / 2, centerZ), new(radius, 0, 0),
            new(0, 0, radius), new(0, length / 4, 0)));

    private static BSplineSurface FullSphereSpline()
    {
        var angular = FullCylinder(true).CreateIsoCurveAtV(.5);
        var w = Math.Sqrt(.5);
        (double Radius, double Height, double Weight)[] meridian = [(0, -1, 1), (1, -1, w), (1, 0, 1),
            (1, 1, w), (0, 1, 1)];
        return FullRevolutionSpline(angular, meridian, [0, 0, 0, .5, .5, 1, 1, 1], alongX: true);
    }

    private static BSplineSurface FullTorusSpline()
    {
        var angular = FullCylinder(true).CreateIsoCurveAtV(.5);
        var meridian = new (double Radius, double Height, double Weight)[angular.ControlPoints.Length];
        for (var i = 0; i < meridian.Length; i++)
        {
            var point = angular.ControlPoints[i];
            meridian[i] = (2 + .5 * point.Y, .5 + .5 * point.Z, angular.Weights[i]);
        }
        return FullRevolutionSpline(angular, meridian, angular.Knots, alongX: false);
    }

    private static BSplineSurface FullRevolutionSpline(BSplineCurve angular,
        (double Radius, double Height, double Weight)[] meridian, ReadOnlySpan<double> knots, bool alongX)
    {
        var points = new List<Point3d>();
        var weights = new List<double>();
        for (var i = 0; i < angular.ControlPoints.Length; i++)
        foreach (var (radius, height, weight) in meridian)
        {
            var p = angular.ControlPoints[i];
            points.Add(alongX ? new(height, radius * p.Y, radius * p.Z) : new(radius * p.Y, radius * p.Z, height));
            weights.Add(angular.Weights[i] * weight);
        }
        return new(2, 2, points.ToArray(), angular.Knots, knots, weights.ToArray());
    }

    private static Transform3d AboutX(double angle)
    {
        var (sine, cosine) = Math.SinCos(angle);
        return new(default, new(1, 0, 0), new(0, cosine, sine), new(0, -sine, cosine));
    }

    private static async Task CheckCircularProjection(SplineSurfaceIntersectionCurve[] curves)
    {
        foreach (var segment in curves)
            for (var i = 0; i <= 20; i++)
            {
                var p = Evaluate(segment.Curve, i / 20d);
                await Close(double.Hypot(p.X, p.Y), Math.Sqrt(.5), 2e-6);
            }
    }

    private static async Task CheckLifts(SplineSurfaceIntersection hit, BSplineSurface a, Bounds2d da,
        BSplineSurface b, Bounds2d db)
    {
        foreach (var point in hit.Points.ToArray().Concat(hit.Junctions.ToArray()))
        {
            await Lift(a, da, point.FirstParameters, point.Point, Tolerance);
            await Lift(b, db, point.SecondParameters, point.Point, Tolerance);
        }
        foreach (var curve in hit.Curves.ToArray())
        {
            var range = new ParameterInterval(curve.Curve.DomainStart, curve.Curve.DomainEnd);
            await Assert.That(new ParameterInterval(curve.FirstParameters.DomainStart, curve.FirstParameters.DomainEnd)).IsEqualTo(range);
            await Assert.That(new ParameterInterval(curve.SecondParameters.DomainStart, curve.SecondParameters.DomainEnd)).IsEqualTo(range);
            await Assert.That(curve.FirstLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(curve.SecondLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
            for (var i = 0; i <= 36; i++)
            {
                var parameter = range.Evaluate(i / 36d);
                var first = curve.FirstParameters.Evaluate(parameter);
                var second = curve.SecondParameters.Evaluate(parameter);
                var point = curve.Curve.Evaluate(parameter);
                await Lift(a, da, new(first.X, first.Y), point, curve.FirstLiftDeviationBound);
                await Lift(b, db, new(second.X, second.Y), point, curve.SecondLiftDeviationBound);
            }
        }

        static async Task Lift(BSplineSurface surface, Bounds2d domain, Point2d uv, Point3d point, double bound)
        {
            await Assert.That(domain.Contains(uv, 1e-11)).IsTrue();
            await Close(surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length, 0, bound + 1e-11);
        }
    }

    private static Point3d Evaluate(BSplineCurve curve, double fraction) =>
        curve.Evaluate(new ParameterInterval(curve.DomainStart, curve.DomainEnd).Evaluate(fraction));

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
