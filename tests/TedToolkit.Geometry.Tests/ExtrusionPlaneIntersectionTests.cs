namespace TedToolkit.Geometry.Tests;

internal sealed class ExtrusionPlaneIntersectionTests
{
    private static readonly Bounds2d Horizontal = new(-8, -8, 8, 8);
    private static readonly Bounds2d Vertical = new(-3, .25, 3, 1.5);

    /// <summary>Compares section geometry, classification, and both parameter lifts with the fixed Rust fixtures.</summary>
    [Test]
    [Arguments(0, 1, ExtrusionPlaneSectionKind.Crossing)]
    [Arguments(1, 1, ExtrusionPlaneSectionKind.Crossing)]
    [Arguments(2, 2, ExtrusionPlaneSectionKind.Crossing)]
    [Arguments(3, 1, ExtrusionPlaneSectionKind.Tangent)]
    [Arguments(4, 0, ExtrusionPlaneSectionKind.Crossing)]
    [Arguments(5, -1, ExtrusionPlaneSectionKind.CoincidentBoundary)]
    [Arguments(6, 1, ExtrusionPlaneSectionKind.Crossing)]
    [Arguments(7, 0, ExtrusionPlaneSectionKind.Crossing)]
    public async Task Should_match_bounded_native_extrusion_sections(int scenario, int curveCount, ExtrusionPlaneSectionKind kind)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-plane-section-{scenario}"];
        var (extrusion, domain, plane, clip) = Fixture(scenario);
        var result = SurfaceIntersections.IntersectExtrusionPlane(extrusion, domain, plane, clip);
        var curves = result.Curves.ToArray();
        var points = result.Points.ToArray();
        if (curveCount >= 0)
            await Assert.That(curves.Length).IsEqualTo(curveCount);
        else
            await Assert.That(curves.Length).IsGreaterThan(0);
        await Assert.That(points.Length).IsEqualTo(scenario == 7 ? 1 : 0);
        await Assert.That(result.CoincidentExtrusionCells.Length != 0).IsEqualTo(scenario == 5);
        foreach (var section in curves)
        {
            await Assert.That(section.Kind).IsEqualTo(kind);
            await CheckLifts(section, result.Extrusion, extrusion, plane, clip);
        }

        await Assert.That(native[0] != 0).IsEqualTo(scenario == 6);
        if (scenario < 5)
            await Assert.That(native[1]).IsEqualTo(curveCount);
        if (scenario == 0 || scenario == 1 || scenario == 2 || scenario == 3 || scenario == 5 || scenario == 7)
        {
            var nativeKind = scenario switch { 3 => 3, 5 => 6, 7 => 1, _ => 2 };
            for (var i = 2; i < native.Length; i += 10)
            {
                await Assert.That(native[i]).IsEqualTo(nativeKind);
                for (var j = i + 1; j < i + 10; j += 3)
                {
                    var point = new Point3d(native[j], native[j + 1], native[j + 2]);
                    await Assert.That(IsRepresented(point, curves, points)).IsTrue();
                }
            }
        }
        if (scenario == 7)
            await Assert.That(points[0].Point.OffsetFrom(new(0, 2, 3)).Length).IsLessThan(1e-10);
    }

    /// <summary>Checks simultaneous sweep clipping and an affine cutting rectangle with skew axes.</summary>
    [Test]
    public async Task Should_clip_an_oblique_section_to_the_height_caps_and_the_plane_rectangle()
    {
        var profile = new Circle3d(Frame3d.Identity, 2);
        var extrusion = new LinearExtrusionSurface3d(profile, new(0, 0, 1));
        var plane = new PlanarSurface3d(new(0, 0, 1), new(1, 0, 1), new(.1, 2, .1));
        var clip = new Bounds2d(-4, 0, 4, .95);
        var result = SurfaceIntersections.IntersectExtrusionPlane(extrusion, new(0, 0, Math.Tau, 2), plane, clip);
        var curves = result.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(2);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        foreach (var section in curves)
            await CheckLifts(section, result.Extrusion, extrusion, plane, clip);
        foreach (var point in new Point3d[] { new(1, Math.Sqrt(3), 2), new(-1, Math.Sqrt(3), 0) })
            await Assert.That(IsRepresented(point, curves, [])).IsTrue();
        await Assert.That(IsRepresented(new(0, 2, 1), curves, [])).IsFalse();
        await Assert.That(() => SurfaceIntersections.IntersectExtrusionPlane(extrusion, new(0, 0, Math.Tau, 2), plane,
            clip, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments("folded", 2)]
    [Arguments("rational", 1)]
    [Arguments("overlap", 2)]
    [Arguments("rotated-window", 2)]
    public async Task Should_match_the_native_boundary_of_the_covered_band(string scenario, int cells)
    {
        var native = await ReadSlabReference(scenario);
        var (extrusion, domain, plane, clip) = SlabFixture(scenario);
        var result = SurfaceIntersections.IntersectExtrusionPlane(extrusion, domain, plane, clip);
        var curves = result.Curves.ToArray();

        await Assert.That(native[0]).IsEqualTo(0);
        await Assert.That(native[1]).IsEqualTo(4);
        if (scenario != "overlap")
            await Assert.That(curves.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(result.CoincidentExtrusionCells.Length).IsEqualTo(cells);
        var expected = new LineSegment3d[(int)native[1]];
        for (var i = 0; i < expected.Length; i++)
        {
            var index = 2 + 10 * i;
            await Assert.That(native[index]).IsEqualTo(6);
            var start = NativePoint(index + 1);
            var middle = NativePoint(index + 4);
            var end = NativePoint(index + 7);
            foreach (var point in new[] { start, middle, end })
                await Assert.That(IsRepresented(point, curves, [])).IsTrue().Because($"Missing native boundary point {point}");
            expected[i] = new(start, end);
        }
        var perimeter = 0d;
        var area = 0d;
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i];
            await Assert.That(curve.Kind).IsEqualTo(ExtrusionPlaneSectionKind.CoincidentBoundary);
            await CheckLifts(curve, result.Extrusion, extrusion, plane, clip);
            var start = curve.Curve.Evaluate(curve.Curve.DomainStart);
            var end = curve.Curve.Evaluate(curve.Curve.DomainEnd);
            var next = curves[(i + 1) % curves.Length].Curve;
            await Assert.That(end.OffsetFrom(next.Evaluate(next.DomainStart)).Length).IsLessThan(2e-6);
            for (var sample = 0; sample <= 8; sample++)
            {
                var point = curve.Curve.Evaluate(double.Lerp(curve.Curve.DomainStart, curve.Curve.DomainEnd, sample / 8d));
                await Assert.That(expected.Any(edge => edge.ClosestPointTo(point).Distance <= 2e-6)).IsTrue();
            }
            perimeter += end.OffsetFrom(start).Length;
            area += start.X * end.Y - start.Y * end.X;
        }
        await Assert.That(perimeter).IsEqualTo(expected.Sum(segment => segment.End.OffsetFrom(segment.Start).Length)).Within(2e-6);
        if (scenario != "rotated-window")
            await Assert.That(Math.Abs(area) / 2).IsEqualTo(scenario == "rational" ? 20d / 3 : 10).Within(2e-6);

        Point3d NativePoint(int i) => new(native[i], native[i + 1], native[i + 2]);
    }

    [Test]
    public async Task Should_keep_the_bounded_fallback_when_the_sweep_does_not_cover_the_band()
    {
        var native = await ReadSlabReference("short-sweep");
        await Assert.That(native.SequenceEqual([1d, 0d])).IsTrue();
        var (extrusion, domain, plane, clip) = SlabFixture("short-sweep");
        var section = SurfaceIntersections.IntersectExtrusionPlane(extrusion, domain, plane, clip);
        var fallback = SurfaceIntersections.IntersectSplinePlane(section.Extrusion.Spline, section.Extrusion.SplineDomain, plane, clip);
        var curves = section.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(fallback.Curves.Length);
        await Assert.That(curves.Length).IsGreaterThan(0);
        foreach (var curve in curves)
            await CheckLifts(curve, section.Extrusion, extrusion, plane, clip);
    }

    private static async Task<double[]> ReadSlabReference(string scenario) =>
        (await SolidCoreReference.ReadObservations("extrusion_plane_slabs", "TEDTOOLKIT_EXTRUSION_PLANE_SLABS_REFERENCE"))[scenario];

    [Test]
    [Arguments("rational-caps", 1)]
    [Arguments("rational-clipped", 1)]
    [Arguments("reversed-rotated", 1)]
    [Arguments("short-flat", 1)]
    [Arguments("disconnected-window", 2)]
    [Arguments("mixed-contact", 1)]
    public async Task Should_match_native_monotone_sections_and_keep_exact_cap_pieces(string scenario, int ringCount)
    {
        var native = await ReadMonotoneReference(scenario);
        var (extrusion, domain, plane, clip) = MonotoneFixture(scenario);
        var result = SurfaceIntersections.IntersectExtrusionPlane(extrusion, domain, plane, clip);
        var curves = result.Curves.ToArray();
        await Assert.That(native[0]).IsEqualTo(0);
        await Assert.That(curves.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(result.CoincidentExtrusionCells.Length).IsGreaterThan(0);
        for (var i = 2; i < native.Length; i += 10)
        {
            var kind = native[i] == 6 ? ExtrusionPlaneSectionKind.CoincidentBoundary : ExtrusionPlaneSectionKind.Crossing;
            var matching = curves.Where(curve => curve.Kind == kind).ToArray();
            if (scenario == "mixed-contact" && kind == ExtrusionPlaneSectionKind.Crossing)
            {
                // The pinned crossing uses the entire window. The managed curve
                // shares its support and is clipped to the supplied sweep interval.
                var a = new Point3d(native[i + 1], native[i + 2], native[i + 3]);
                var b = new Point3d(native[i + 7], native[i + 8], native[i + 9]);
                var nativeRuling = new LineSegment3d(a, b);
                await Assert.That(matching.Length).IsEqualTo(1);
                var ruling = matching[0].Curve;
                var start = ruling.Evaluate(ruling.DomainStart);
                var end = ruling.Evaluate(ruling.DomainEnd);
                await Assert.That(nativeRuling.ClosestPointTo(start).Distance).IsLessThan(2e-6);
                await Assert.That(nativeRuling.ClosestPointTo(end).Distance).IsLessThan(2e-6);
                await Assert.That(Math.Min(start.Y, end.Y)).IsEqualTo(domain.V.Min).Within(2e-12);
                await Assert.That(Math.Max(start.Y, end.Y)).IsEqualTo(domain.V.Max).Within(2e-12);
                continue;
            }
            for (var j = i + 1; j < i + 10; j += 3)
            {
                var point = new Point3d(native[j], native[j + 1], native[j + 2]);
                await Assert.That(IsRepresented(point, matching, [])).IsTrue().Because($"Native sample {point} in {scenario}");
            }
        }
        var rings = 0;
        var arcPieces = 0;
        Point3d? first = null;
        Point3d? previous = null;
        foreach (var curve in curves)
        {
            await CheckLifts(curve, result.Extrusion, extrusion, plane, clip);
            if (curve.Kind != ExtrusionPlaneSectionKind.CoincidentBoundary)
                continue;
            var spatial = curve.Curve;
            var from = spatial.Evaluate(spatial.DomainStart);
            var to = spatial.Evaluate(spatial.DomainEnd);
            first ??= from;
            if (previous is { } vertex)
                await Assert.That(vertex.OffsetFrom(from).Length).IsLessThan(2e-6);
            previous = to;
            if (first.Value.OffsetFrom(to).Length < 2e-6)
            {
                rings++;
                first = previous = null;
            }
            var middle = spatial.Evaluate(double.Lerp(spatial.DomainStart, spatial.DomainEnd, .5));
            if (new LineSegment3d(from, to).ClosestPointTo(middle).Distance > 1e-4)
            {
                var offset = middle.X > 2 ? 2 : 0;
                await Assert.That(spatial.Degree).IsEqualTo(2);
                await Assert.That(double.Hypot(middle.X - offset, middle.Y)).IsEqualTo(1).Within(2e-12);
                arcPieces++;
            }
        }
        await Assert.That(first).IsNull();
        await Assert.That(rings).IsEqualTo(ringCount);
        if (scenario is "rational-caps" or "rational-clipped" or "reversed-rotated")
            await Assert.That(arcPieces).IsGreaterThan(0);
    }

    [Test]
    public async Task Should_retain_the_general_path_when_a_flat_stretch_exceeds_the_sweep()
    {
        var native = await ReadMonotoneReference("long-flat");
        await Assert.That(native.SequenceEqual([1d, 0d])).IsTrue();
        var (extrusion, domain, plane, clip) = MonotoneFixture("long-flat");
        var actual = SurfaceIntersections.IntersectExtrusionPlane(extrusion, domain, plane, clip);
        var fallback = SurfaceIntersections.IntersectSplinePlane(actual.Extrusion.Spline, actual.Extrusion.SplineDomain, plane, clip);
        await Assert.That(actual.Curves.Length).IsEqualTo(fallback.Curves.Length);
        foreach (var curve in actual.Curves.ToArray())
            await CheckLifts(curve, actual.Extrusion, extrusion, plane, clip);
    }

    private static async Task<double[]> ReadMonotoneReference(string scenario) =>
        (await SolidCoreReference.ReadObservations("extrusion_plane_monotone", "TEDTOOLKIT_EXTRUSION_PLANE_MONOTONE_REFERENCE"))[scenario];

    [Test]
    [Arguments("offset-small", 1e-3)]
    [Arguments("offset-unit", 1.0)]
    [Arguments("offset-large", 1e3)]
    public async Task Should_keep_window_sides_in_the_plane_and_certify_the_offset_to_the_extrusion(string name, double scale)
    {
        var native = await ReadMonotoneReference(name);
        var offset = 1e-12 * scale;
        var profile = ReadProfile([new(0, 0, offset), new(scale, 0, offset), new(2 * scale, 0, offset)], .5);
        var sweep = new LinearExtrusionSurface3d(profile, new(0, scale, 0));
        var rect = new Bounds2d(.5 * scale, -.5 * scale, 1.5 * scale, .5 * scale);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var result = SurfaceIntersections.IntersectExtrusionPlane(sweep, new(0, -1, 1, 1), plane, rect);
        await Assert.That(native[0]).IsEqualTo(0);
        await Assert.That(result.Curves.Length).IsEqualTo((int)native[1]);
        var curves = result.Curves.ToArray();
        for (var i = 2; i < native.Length; i += 10)
        {
            await Assert.That(native[i]).IsEqualTo(6);
            for (var j = i + 1; j < i + 10; j += 3)
                await Assert.That(IsRepresented(new(native[j], native[j + 1], native[j + 2]), curves, [])).IsTrue();
        }
        foreach (var curve in curves)
        {
            await CheckLifts(curve, result.Extrusion, sweep, plane, rect);
            await Assert.That(curve.Curve.ControlPoints.ToArray().All(point => point.Z == 0)).IsTrue();
            await Assert.That(curve.ExtrusionFitDeviationBound).IsGreaterThanOrEqualTo(offset);
        }
    }

    [Test]
    public async Task Should_preserve_a_short_window_edge_next_to_a_large_departure()
    {
        var native = await ReadMonotoneReference("short-edge");
        var (sin, cos) = Math.SinCos(Math.PI / 6);
        var a = PointAt(5e-4, 1e-10);
        var c = PointAt(6e-4, -2e-4);
        var b = PointAt(3e-4, -1e-4);
        var profile = ReadProfile([a, c, b, b with { Z = 1e5 }], null);
        var sweep = new LinearExtrusionSurface3d(profile, new(cos, sin, 0));
        var rect = new Bounds2d(0, 0, 1e-3, 1e-3);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var result = SurfaceIntersections.IntersectExtrusionPlane(sweep, new(0, -1, 3, 1), plane, rect);
        await Assert.That(native[0]).IsEqualTo(0);
        await Assert.That(result.Curves.Length).IsEqualTo((int)native[1]);
        var curves = result.Curves.ToArray();
        var shortest = curves.Min(curve => curve.Curve.Evaluate(curve.Curve.DomainEnd)
            .OffsetFrom(curve.Curve.Evaluate(curve.Curve.DomainStart)).Length);
        var nativeShortest = Enumerable.Range(0, (int)native[1]).Select(i => 10 * i + 3).Min(i =>
            new Point3d(native[i], native[i + 1], native[i + 2])
                .OffsetFrom(new Point3d(native[i + 6], native[i + 7], native[i + 8])).Length);
        await Assert.That(shortest).IsGreaterThan(1e-10);
        await Assert.That(shortest).IsEqualTo(nativeShortest).Within(2e-15);
        foreach (var curve in curves)
            await CheckLifts(curve, result.Extrusion, sweep, plane, rect);

        Point3d PointAt(double x, double across) => new(x, (across + sin * x) / cos, 0);
    }

    private static (LinearExtrusionSurface3d Extrusion, Bounds2d Domain, PlanarSurface3d Plane, Bounds2d Clip) MonotoneFixture(string name)
    {
        Point3d[] arc = [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        var weighted = name is "rational-caps" or "rational-clipped" or "reversed-rotated";
        Point3d[] points = name switch
        {
            "reversed-rotated" => [arc[2], arc[1], arc[0]],
            "short-flat" => [new(0, 0, 0), new(1, 0, 0), new(1, .5, 0), new(2, .5, 0)],
            "long-flat" => [new(0, 0, 0), new(1, 0, 0), new(1, 3, 0), new(2, 3, 0)],
            "disconnected-window" => [new(0, 0, 0), new(3, 1, 0), new(0, 2, 0)],
            "mixed-contact" => [new(0, 0, 0), new(1, 0, 0), new(1, 0, 1), new(2, 0, -1)],
            _ => arc,
        };
        var d = Math.Sqrt(.5);
        var profile = ReadProfile(points, weighted ? d : null);
        var sweep = name is "short-flat" or "long-flat" or "mixed-contact" ? new Vector3d(0, 1, 0) : new(1, 0, 0);
        var extrusion = new LinearExtrusionSurface3d(profile, sweep);
        var height = weighted ? 2 : name == "disconnected-window" ? .5 : 1;
        var domain = new Bounds2d(0, 0, profile.DomainEnd, height);
        var plane = name == "reversed-rotated" ? new PlanarSurface3d(default, new(d, d, 0), new(-d, d, 0))
            : new(default, new(1, 0, 0), new(0, 1, 0));
        var clip = name switch
        {
            "rational-clipped" => new Bounds2d(.5, .15, 2.8, .95),
            "reversed-rotated" => new(.2, -1.3, 1.7, .2),
            "disconnected-window" => new(-1, -1, 1, 3),
            _ => new(-5, -5, 5, 5),
        };
        return (extrusion, domain, plane, clip);
    }

    private static (LinearExtrusionSurface3d Extrusion, Bounds2d Domain, PlanarSurface3d Plane, Bounds2d Clip) SlabFixture(string name)
    {
        Point3d[] points = name switch
        {
            "rational" => [new(0, 0, 0), new(1, 2, 0), new(2, 0, 0)],
            "overlap" => [new(0, 0, 0), new(1, .7, 0), new(2, .5, 1), new(1, .4, 0), new(0, 1, 0)],
            _ => [new(0, 0, 0), new(1, 1, 0), new(2, .5, 0)],
        };
        var profile = ReadProfile(points, name == "rational" ? .5 : null);
        var extrusion = new LinearExtrusionSurface3d(profile, new(1, 0, 0));
        var domain = name == "short-sweep" ? new Bounds2d(0, 0, profile.DomainEnd, 1) : new(0, -8, profile.DomainEnd, 8);
        var s = Math.Sqrt(.5);
        return name == "rotated-window"
            ? (extrusion, domain, new(default, new(s, s, 0), new(-s, s, 0)), new(-1, -1, 1, 1))
            : (extrusion, domain, new(default, new(1, 0, 0), new(0, 1, 0)), new(-5, -5, 5, 5));
    }

    private static BSplineCurve ReadProfile(Point3d[] points, double? middleWeight) => middleWeight is { } w
        ? new(2, points, [0, 0, 0, 1, 1, 1], [1, w, 1])
        : new(1, points, [0, .. Enumerable.Range(0, points.Length).Select(index => (double)index), points.Length - 1]);

    private static bool IsRepresented(Point3d point, ExtrusionPlaneIntersectionCurve[] curves, SurfaceIntersectionSample[] points)
    {
        const double tolerance = 2e-6;
        return points.Any(sample => sample.Point.OffsetFrom(point).Length <= tolerance) ||
            curves.Any(section => section.Curve.SolvePoint(point, new(CurvePointQuery.Intersect, tolerance)).Length != 0);
    }

    private static async Task CheckLifts(ExtrusionPlaneIntersectionCurve section, LinearExtrusionSplineForm form,
        LinearExtrusionSurface3d extrusion, PlanarSurface3d plane, Bounds2d clip)
    {
        var range = new ParameterInterval(section.Curve.DomainStart, section.Curve.DomainEnd);
        await Assert.That(section.ExtrusionParameters.DomainStart).IsEqualTo(range.Min);
        await Assert.That(section.PlaneParameters.DomainEnd).IsEqualTo(range.Max);
        for (var i = 0; i <= 8; i++)
        {
            var t = range.Evaluate(i / 8d);
            var point = section.Curve.Evaluate(t);
            var uv = section.ExtrusionParameters.Evaluate(t);
            var planeUv = section.PlaneParameters.Evaluate(t);
            await Assert.That(form.SplineDomain.Contains(new(uv.X, uv.Y), 1e-10)).IsTrue();
            await Assert.That(clip.Contains(new(planeUv.X, planeUv.Y), 1e-10)).IsTrue();
            var source = form.ToAnalyticParameters(form.SplineDomain.Clamp(new(uv.X, uv.Y)));
            var error = point.OffsetFrom(extrusion.Evaluate(source.X, source.Y)).Length;
            var planeError = point.OffsetFrom(plane.Evaluate(planeUv.X, planeUv.Y)).Length;
            await Assert.That(error).IsLessThanOrEqualTo(section.ExtrusionFitDeviationBound + 2e-9);
            await Assert.That(planeError).IsLessThanOrEqualTo(section.PlaneLiftDeviationBound + 2e-12);
        }
    }

    private static (LinearExtrusionSurface3d Extrusion, Bounds2d Domain, PlanarSurface3d Plane, Bounds2d Clip) Fixture(int scenario)
    {
        var circle = new Circle3d(Frame3d.Identity, 2);
        ICurve3d profile = scenario switch
        {
            1 => new Ellipse3d(Frame3d.Identity, 4, 1),
            5 => new LineSegment3d(default, new(2, 0, 0)),
            _ => circle,
        };
        Vector3d translation = scenario switch { 1 => new(.5, .25, 1), 5 => new(0, 1, 0), _ => new(0, 0, 1) };
        var extrusion = new LinearExtrusionSurface3d(profile, translation);
        var domain = new Bounds2d(0, 0, scenario == 5 ? 1 : Math.Tau, 3);
        return scenario switch
        {
            0 => (extrusion, domain, new(new(0, 0, 1), new(1, 0, 0), new(0, 1, 0)), Horizontal),
            1 => (extrusion, domain, new(new(0, 0, 2), new(1, 0, 0), new(0, 1, 0)), Horizontal),
            2 => (extrusion, domain, new(default, new(0, 1, 0), new(0, 0, 1)), Vertical),
            3 => (extrusion, domain, new(new(2, 0, 0), new(0, 1, 0), new(0, 0, 1)), Vertical),
            4 => (extrusion, domain, new(new(3, 0, 0), new(0, 1, 0), new(0, 0, 1)), Vertical),
            5 => (extrusion, domain, new(default, new(1, 0, 0), new(0, 1, 0)), new(.5, .4, 1.5, 2.6)),
            6 => (extrusion, domain, new(new(0, 0, 1.5), new(1, 0, .25), new(0, 1, 0)), Horizontal),
            _ => (extrusion, domain, new(default, new(0, 1, 0), new(0, 0, 1)), new(1.5, 3, 2.5, 4)),
        };
    }
}
