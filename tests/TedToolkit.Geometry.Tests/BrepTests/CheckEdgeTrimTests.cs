namespace TedToolkit.Geometry.Tests;

internal sealed class CheckEdgeTrimTests
{
    /// <summary>Measures endpoint roundoff on a bounded support and still reports a trim outside that support.</summary>
    [Test]
    [Arguments(4e-16, true)]
    [Arguments(1e-7, false)]
    public async Task Should_measure_chart_boundary_roundoff(double overshoot, bool canMeasure)
    {
        var sheet = BrepFaceLoopValidationTests.MakeFace(12);
        var support = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 2, 0), new(1, 0, 0), new(1, 2, 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var body = new Brep(sheet.Vertices.ToArray(), sheet.Edges.ToArray(), sheet.Loops.ToArray(), [new(support, [new(0)])],
            sheet.Shells.ToArray(), sheet.Regions.ToArray());
        var use = new BrepEdgeUseReference(new(0), 0, 0, false);
        var trim = new BSplineCurve2d(1, [new(.5, 0), new(.5, 1 + overshoot)], [0, 0, 1, 1]);
        var check = ReplaceTrim(body, body.Edges.ToArray(), use, trim).CheckEdgeTrim(use);

        await Assert.That(check.ApproximateLiftLength.HasValue).IsEqualTo(canMeasure);
        await Assert.That((check.Issues & BrepEdgeTrimIssues.Unmeasured) == 0).IsEqualTo(canMeasure);
        if (canMeasure)
            await Assert.That(check.ApproximateLiftLength!.Value).IsEqualTo(double.Hypot(2, .5)).Within(1e-12);
    }

    /// <summary>Compares retiming, natural-domain containment and lift length decisions with native edge-use checks.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_match_native_trim_interval_and_length_findings(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-edge-trim-{scenario}"];
        var plane = BrepFaceLoopValidationTests.MakeFace(12);
        var edges = plane.Edges.ToArray();
        edges[0] = edges[0] with
        {
            Curve = new BSplineCurve(1, [new(-10, 0, 0), new(20, 0, 0)], [-1, -1, 2, 2]), Tolerance = 1e-6,
        };
        var (low, high) = scenario switch { 1 => (-.5, 1.5), 2 => (-1.5, 2.5), _ => (0d, 1d) };
        var expectedLift = scenario == 3 ? .9e-6 : 10;
        var trim = new BSplineCurve2d(1, [new(0, 0), new(expectedLift, 0)], [low, low, high, high]);
        var body = ReplaceTrim(plane, edges, new(new(0), 0, 0, false), trim);
        var check = body.CheckEdgeTrim(new(new(0), 0, 0, false));
        BrepEdgeTrimIssues[] findings = [BrepEdgeTrimIssues.PeriodicJump, BrepEdgeTrimIssues.ShorterThanTolerance,
            BrepEdgeTrimIssues.Retimed, BrepEdgeTrimIssues.OutsideSpatialCurveDomain];
        for (var i = 0; i < findings.Length; i++)
            await Assert.That((check.Issues & findings[i]) != 0).IsEqualTo(native[i] != 0);
        await Assert.That(check.ApproximateLiftLength!.Value).IsEqualTo(expectedLift).Within(1e-12);
    }

    /// <summary>Compares the control polygon's periodic jump and the native exemption for two controls.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    public async Task Should_match_the_native_periodic_polygon_decision(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-edge-trim-periodic-{scenario}"];
        var cylinder = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 1, 2, 0, 360);
        var faceIndex = Array.FindIndex(cylinder.Faces.ToArray(),
            face => face.Plane is null && face.NurbsForm.IsClosed(SurfaceParameterAxis.U));
        var face = new BrepFaceId(faceIndex);
        var chart = cylinder.GetFace(face).NurbsForm.ActiveSurfaceBounds;
        var use = new BrepEdgeUseReference(face, 0, 0, false);
        var fractions = scenario switch { 0 => new[] { 0d, 1 }, 1 => [.04, .96, .95], _ => [.06, .94, .95] };
        var points = Array.ConvertAll(fractions, fraction => new Point2d(chart.U.Evaluate(fraction), chart.V.Midpoint));
        double[] knots = points.Length == 2 ? [0, 0, 1, 1] : [0, 0, 0, 1, 1, 1];
        var body = ReplaceTrim(cylinder, cylinder.Edges.ToArray(), use, new BSplineCurve2d(points.Length - 1, points, knots));
        var check = body.CheckEdgeTrim(use);
        await Assert.That((check.Issues & BrepEdgeTrimIssues.PeriodicJump) != 0).IsEqualTo(native[0] != 0);
        await Assert.That(check.ApproximateLiftLength.HasValue).IsTrue();
    }

    /// <summary>Compares pole turns in ordinary and piecewise cubic trim polygons and checks the reported index.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    public async Task Should_match_native_trim_turns_near_a_pole(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-edge-trim-pole-turn-{scenario}"];
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var use = sphere.GetRadialEdgeUses(new(0))[0];
        var chart = sphere.GetFace(use.Face).NurbsForm.ActiveSurfaceBounds;
        var h = chart.Height;
        var s = Math.Min(h, chart.Width);
        var x = chart.U.Evaluate(.35);
        var low = chart.Min.Y;
        var near = low + .01 * h;
        var high = chart.Max.Y - .01 * h;
        var end = near + .08 * s;
        Point2d[] cubic = [new(x, near), new(x, near + .04 * s), new(x + .25 * s, near + .04 * s), new(x + .25 * s, end)];
        Point2d[] points = scenario switch
        {
            0 => [new(x, low + .15 * h), new(x, near), new(x + .15 * s, near)],
            1 => [new(x + .15 * s, high), new(x, high), new(x, high - .15 * h)],
            2 => [new(x, low + .2 * h), new(x, low + .1 * h), new(x + .15 * s, low + .1 * h)],
            3 => [new(x - .15 * s, near + .02 * s), new(x, near), new(x + .15 * s, near)],
            4 => cubic,
            5 => [new(x + .25 * s, end + .18 * s), new(x + .25 * s, end + .12 * s), new(x + .25 * s, end + .06 * s),
                cubic[3], cubic[2], cubic[1], cubic[0]],
            _ => [new(x, low + .15 * h), new(x, low + .15 * h), new(x, near), new(x + .15 * s, near)],
        };
        double[] knots = scenario switch
        {
            4 => [0, 0, 0, 0, 1, 1, 1, 1],
            5 => [0, 0, 0, 0, .5, .5, .5, 1, 1, 1, 1],
            6 => [0, 0, 0, .5, 1, 1, 1],
            _ => [0, 0, 0, 1, 1, 1],
        };
        var trim = new BSplineCurve2d(knots.Length - points.Length - 1, points, knots);
        var body = ReplaceTrim(sphere, sphere.Edges.ToArray(), use, trim);

        var check = body.CheckEdgeTrim(use);

        await Assert.That((check.Issues & BrepEdgeTrimIssues.PoleTurn) != 0).IsEqualTo(native[0] != 0);
        await Assert.That(check.PoleTurnControlIndex ?? -1).IsEqualTo((int)native[1]);
        await Assert.That(check.ApproximateLiftLength.HasValue).IsTrue();
    }

    /// <summary>Compares a trim turn inside a span and at a knot where the support changes parameter speed.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_use_the_arriving_and_leaving_surface_spans(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"spline-trim-knot-{scenario}"];
        var controls = new[] { 0d, 1d / 3, 2d / 3, 1, 2, 3, 4 }
            .SelectMany(x => new Point3d[] { new(x, 0, 0), new(x + 1, 2, 0) }).ToArray();
        var surface = new BSplineSurface(3, 1, controls, [0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 2], [0, 0, 2, 2]);
        var shift = scenario == 1 ? .3 : 0;
        Point2d[] points = [new(7d / 6 + shift, .2), new(1 + shift, 1.45), new(.9 + shift, 1.7)];
        if (scenario == 3)
            Array.Reverse(points);
        var joint = scenario == 3 ? .5 : 2.5;
        var trim = new BSplineCurve2d(1, points, [0, 0, joint, 3, 3]);
        BSplineKnotIssue? issue;
        if (scenario == 2)
            issue = trim.EmbeddedCurve.ToFiniteCartesianSpline().FindFirstKnotContinuityIssue();
        else
        {
            var sheet = BrepFaceLoopValidationTests.MakeFace(12);
            var edges = sheet.Edges.ToArray();
            edges[0] = edges[0] with { Curve = new Line3d(new(1.6, .2, 0), new(.05, .5, 0)), Interval = new(0, 3) };
            var onSurface = new Brep(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), [new(surface, [new(0)])],
                sheet.Shells.ToArray(), sheet.Regions.ToArray());
            var use = new BrepEdgeUseReference(new(0), 0, 0, false);
            var body = ReplaceTrim(onSurface, edges, use, trim);
            var checkedTrim = body.CheckEdgeTrim(use);
            issue = checkedTrim.KnotIssue;
            await Assert.That((checkedTrim.Issues & BrepEdgeTrimIssues.IrregularSplineKnot) != 0).IsEqualTo(native[0] == 7);
        }

        await Assert.That(issue?.Kind).IsEqualTo(native[0] == 7 ? BSplineKnotIssueKind.Kink : (BSplineKnotIssueKind?)null);
        if (issue is { } kink)
        {
            await Assert.That(kink.Parameter).IsEqualTo(native[1]);
            await Assert.That(kink.DirectionCosine!.Value).IsEqualTo(native[2]).Within(1e-12);
        }
    }

    /// <summary>Checks that a rational UV trim reports low UV speed even on an anisotropic support.</summary>
    [Test]
    public async Task Should_report_the_native_low_speed_of_a_rational_trim()
    {
        var native = (await CurvatureSampleReference.Read())["spline-low-speed-8"];
        var plane = new PlanarSurface3d(default, new(2, 0, 0), new(0, .5, 0));
        var body = BrepPrimitives.CreatePlanarRectangle(plane, new(-2, -2, 2, 2));
        var use = new BrepEdgeUseReference(new(0), 0, 0, false);
        var curve = FindFirstLowSpeedTests.Curve(8);
        var check = ReplaceTrim(body, body.Edges.ToArray(), use, curve).CheckEdgeTrim(use);
        await Assert.That((check.Issues & BrepEdgeTrimIssues.LowSplineSpeed) != 0).IsEqualTo(native[0] != 0);
        await Assert.That(check.LowSpeedIssue!.Value.Minimum.Speed).IsEqualTo(native[2]).Within(1e-7);
    }

    /// <summary>Compares a trim's radius and threshold in the metric of an anisotropic affine support.</summary>
    [Test]
    public async Task Should_measure_small_radius_in_affine_model_units()
    {
        var native = (await CurvatureSampleReference.Read())["spline-small-radius-6"];
        var plane = new PlanarSurface3d(default, new(4, 0, 0), new(0, .5, 0));
        var body = BrepPrimitives.CreatePlanarRectangle(plane, new(-2, -2, 2, 2));
        var use = new BrepEdgeUseReference(new(0), 0, 0, false);
        var trim = FindSmallCurvatureRadiusTests.Curve(0);
        var result = ReplaceTrim(body, body.Edges.ToArray(), use, trim).CheckEdgeTrim(use);

        await Assert.That((result.Issues & BrepEdgeTrimIssues.SmallCurvatureRadius) != 0).IsEqualTo(native[0] != 0);
        await Assert.That(result.SmallRadiusIssue!.Value.Minimum.Parameter).IsEqualTo(native[1]).Within(1e-7);
        await Assert.That(result.SmallRadiusIssue.Value.Minimum.Radius).IsEqualTo(native[2]).Within(1e-10);
        await Assert.That(result.SmallRadiusIssue.Value.Tolerance).IsEqualTo(native[3]).Within(1e-12);
    }

    /// <summary>Compares a sharp UV turn on a spline chart whose spatial lift can be smooth or equally sharp.</summary>
    [Test]
    [Arguments(0, .002)]
    [Arguments(1, .4)]
    public async Task Should_clear_a_small_mapped_radius_only_with_a_certificate(int scenario, double bulge)
    {
        var reference = await CurvatureSampleReference.Read();
        var native = reference[$"spline-trim-image-radius-{scenario}"];
        var unlifted = reference["spline-trim-image-radius-2"];
        var controls = new[] { 0d, 1d }.SelectMany(u => new Point3d[]
        {
            new(u - .4, .2, bulge), new(u + .4, .205, -bulge), new(u - .4, .21, bulge),
        }).ToArray();
        var surface = new BSplineSurface(1, 2, controls, [0, 0, 1, 1], [.2, .2, .2, .21, .21, .21]);
        var trim = new BSplineCurve2d(2, [new(.9, .2), new(.1, .205), new(.9, .21)], [0, 0, 0, 1, 1, 1]);
        var sheet = BrepFaceLoopValidationTests.MakeFace(12);
        var use = new BrepEdgeUseReference(new(0), 0, 0, false);
        var original = new Brep(sheet.Vertices.ToArray(), sheet.Edges.ToArray(), sheet.Loops.ToArray(),
            [new(surface, [new(0)])], sheet.Shells.ToArray(), sheet.Regions.ToArray());
        var result = ReplaceTrim(original, original.Edges.ToArray(), use, trim).CheckEdgeTrim(use);

        var uvRadius = trim.EmbeddedCurve.ToFiniteCartesianSpline().FindSmallCurvatureRadius();
        await Assert.That(uvRadius.HasValue).IsEqualTo(unlifted[0] != 0);
        await Assert.That((result.Issues & BrepEdgeTrimIssues.SmallCurvatureRadius) != 0).IsEqualTo(native[0] != 0);
        if (result.SmallRadiusIssue is { } finding)
        {
            await Assert.That(finding.Minimum.Parameter).IsEqualTo(native[1]).Within(1e-7);
            await Assert.That(finding.Minimum.Radius).IsEqualTo(native[2]).Within(1e-10);
        }
    }

    /// <summary>Checks both stored UV ends and the planar boundary exception using the native control patterns.</summary>
    [Test]
    [Arguments(false, true)]
    [Arguments(true, true)]
    [Arguments(false, false)]
    [Arguments(true, false)]
    public async Task Should_check_each_trim_end_and_require_a_nonzero_second_derivative(bool reverse, bool stationarySecondDerivative)
    {
        var sheet = BrepFaceLoopValidationTests.MakeFace(12);
        var use = new BrepEdgeUseReference(new(0), 0, 0, false);
        Point2d[] controls = stationarySecondDerivative
            ? [default, default, default, new(1, 0), new(1, 1)]
            : [default, default, new(1d / 3, 0), new(1, 1)];
        if (reverse)
            Array.Reverse(controls);
        double[] knots = stationarySecondDerivative ? [0, 0, 0, 0, 0, 1, 1, 1, 1, 1] : [0, 0, 0, 0, 1, 1, 1, 1];
        var trim = new BSplineCurve2d(controls.Length - 1, controls, knots);
        var result = ReplaceTrim(sheet, sheet.Edges.ToArray(), use, trim).CheckEdgeTrim(use);

        await Assert.That(result.Issues.HasFlag(BrepEdgeTrimIssues.StartCoincidentSplineControls))
            .IsEqualTo(stationarySecondDerivative && !reverse);
        await Assert.That(result.Issues.HasFlag(BrepEdgeTrimIssues.EndCoincidentSplineControls))
            .IsEqualTo(stationarySecondDerivative && reverse);
        await Assert.That(result.CoincidentControlSpan).IsNull();
    }

    /// <summary>Measures end-pair coincidence in the authored UV coordinates even on an expanded plane.</summary>
    [Test]
    [Arguments(false, 5e-13, true)]
    [Arguments(true, 5e-13, true)]
    [Arguments(false, 2e-12, false)]
    [Arguments(true, 2e-12, false)]
    public async Task Should_use_raw_uv_control_distance_for_a_trim_end(bool reverse, double distance, bool fault)
    {
        var plane = new PlanarSurface3d(default, new(1e6, 0, 0), new(0, 1, 0));
        var sheet = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 1, 1));
        var use = new BrepEdgeUseReference(new(0), 0, 0, false);
        var edges = sheet.Edges.ToArray();
        // The stored curve's coincident end is outside the active edge interval, so no zero-speed exemption applies.
        edges[0] = edges[0] with { Interval = reverse ? new(0, .75) : new(.25, 1) };
        Point2d[] controls = [default, new(distance, 0), new(.5, 0), new(1, 1)];
        if (reverse)
            Array.Reverse(controls);

        var trim = new BSplineCurve2d(3, controls, [0, 0, 0, 0, 1, 1, 1, 1]);
        var result = ReplaceTrim(sheet, edges, use, trim).CheckEdgeTrim(use);

        await Assert.That(result.Issues.HasFlag(BrepEdgeTrimIssues.StartCoincidentSplineControls)).IsEqualTo(fault && !reverse);
        await Assert.That(result.Issues.HasFlag(BrepEdgeTrimIssues.EndCoincidentSplineControls)).IsEqualTo(fault && reverse);
    }

    /// <summary>Compares control coincidence after the trim chart expands or compresses UV steps.</summary>
    [Test]
    [Arguments(5, 4d)]
    [Arguments(6, .25)]
    public async Task Should_check_coincident_controls_in_model_units(int scenario, double scale)
    {
        var native = (await CurvatureSampleReference.Read())[$"spline-coincident-controls-{scenario}"];
        var body = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(scale, 0, 0), new(0, 1, 0)),
            new(-2, -2, 2, 2));
        var use = new BrepEdgeUseReference(new(0), 0, 0, false);
        var trim = new BSplineCurve2d(1, [new(-1, 0), default, new(.5e-6, 0), new(1, 0)], [0, 0, .25, .75, 1, 1]);
        var result = ReplaceTrim(body, body.Edges.ToArray(), use, trim).CheckEdgeTrim(use);

        await Assert.That((result.Issues & BrepEdgeTrimIssues.CoincidentSplineControls) != 0).IsEqualTo(native[0] != 0);
        await Assert.That(result.CoincidentControlSpan).IsEqualTo(native[0] != 0 ? new ParameterInterval(.25, .75) : null);
    }

    /// <summary>Checks cancellation before an edge or a trim occurrence is loaded.</summary>
    [Test]
    public async Task Should_observe_cancellation_for_both_edge_checks()
    {
        var body = BrepFaceLoopValidationTests.MakeFace(12);
        using var source = new CancellationTokenSource();
        source.Cancel();
        await Assert.That(() => body.CheckEdgeTrim(new(new(0), 0, 0, false), source.Token)).Throws<OperationCanceledException>();
        await Assert.That(() => body.CheckEdgeGeometry(new(0), cancellationToken: source.Token)).Throws<OperationCanceledException>();
    }

    private static Brep ReplaceTrim(Brep original, BrepEdge[] edges, BrepEdgeUseReference use, ICurve3d curve)
    {
        var loops = original.Loops.ToArray();
        var loop = original.GetFace(use.Face).Loops[use.LoopIndex].Index;
        var trims = loops[loop].Edges.ToArray();
        trims[use.TrimIndex] = trims[use.TrimIndex] with { ParameterCurve = curve };
        loops[loop] = new(trims);
        return new(original.Vertices.ToArray(), edges, loops, original.Faces.ToArray(),
            original.Shells.ToArray(), original.Regions.ToArray(), original.Tolerance);
    }
}
