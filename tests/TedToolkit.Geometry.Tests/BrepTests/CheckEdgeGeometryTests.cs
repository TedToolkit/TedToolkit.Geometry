using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CheckEdgeGeometryTests
{
    /// <summary>Compares edge length, endpoint gaps, and optional Level 2 support gaps with SolidCore.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    public async Task Should_match_native_edge_findings_and_measurements(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-edge-geometry-{scenario}"];
        var sheet = BrepFaceLoopValidationTests.MakeFace(12);
        var edges = sheet.Edges.ToArray();
        var vertices = sheet.Vertices.ToArray();
        var z = scenario == 5 ? 1.5e-6 : scenario == 6 ? 2.5e-6 : 0;
        var length = scenario switch { 1 => .9e-6, 2 => 1e-6 - .5e-12, _ => 10 };
        vertices[1] = new(new(length, 0, 0));
        var curve = scenario == 7
            ? new BSplineCurve(2, [new(0, 0, 0), new(5, 2, 0), new(10, 0, 0)], [0, 0, 0, 1, 1, 1])
            : new BSplineCurve(1, [new(0, 0, z), new(length, 0, z)], [0, 0, 1, 1]);
        edges[0] = edges[0] with { Curve = curve, Tolerance = 1e-6 };
        for (var i = 0; i < 2; i++)
        {
            var offset = scenario is 3 or 4 ? (scenario == 3) == (i == 0) ? 2.5e-6 : 1.5e-6 : 0;
            vertices[i] = new(vertices[i].Point.Along(new(0, 0, 1), offset)) { Tolerance = 1e-6 };
        }
        var body = new Brep(vertices, edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray(), 1e-6);
        var basic = body.CheckEdgeGeometry(new(0));
        var check = body.CheckEdgeGeometry(new(0), checkFaceGaps: true);
        BrepEdgeGeometryIssues[] findings = [BrepEdgeGeometryIssues.OutsideNaturalDomain,
            BrepEdgeGeometryIssues.ShorterThanTolerance, BrepEdgeGeometryIssues.StartVertexGap,
            BrepEdgeGeometryIssues.EndVertexGap, BrepEdgeGeometryIssues.FaceSupportGap];
        for (var i = 0; i < findings.Length; i++)
            await Assert.That((check.Issues & findings[i]) != 0).IsEqualTo(native[i] != 0);
        await Assert.That((check.Issues & (BrepEdgeGeometryIssues.UnmeasuredCurve | BrepEdgeGeometryIssues.UnmeasuredFaceGap))
            == 0).IsTrue();
        await Assert.That(check.ApproximateLength!.Value).IsEqualTo(native[5]).Within(1e-11);
        await Assert.That(check.StartGap!.Value).IsEqualTo(native[6]).Within(1e-14);
        await Assert.That(check.EndGap!.Value).IsEqualTo(native[7]).Within(1e-14);
        await Assert.That(check.MaximumFaceGap!.Value.Gap.Target.Distance).IsEqualTo(native[8]).Within(1e-13);
        await Assert.That(basic.MaximumFaceGap).IsNull();
        await Assert.That(basic.Issues).IsEqualTo(check.Issues & ~BrepEdgeGeometryIssues.FaceSupportGap);
    }

    /// <summary>Checks both sides of the native effective-zero containment allowance.</summary>
    [Test]
    [Arguments(0, 0.5e-12)]
    [Arguments(1, 2e-12)]
    public async Task Should_check_the_curve_domain_before_sampling(int row, double excursion)
    {
        var native = (await CurvatureSampleReference.Read())["brep-edge-geometry-bounds"];
        var sheet = BrepFaceLoopValidationTests.MakeFace(12);
        var edges = sheet.Edges.ToArray();
        edges[0] = edges[0] with
        {
            Curve = new BSplineCurve(2, [new(0, 0, 0), new(5, 2, 0), new(10, 0, 0)], [0, 0, 0, 1, 1, 1]),
            Interval = new(-excursion, 1),
        };
        var body = new Brep(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray(), sheet.Tolerance);
        var check = body.CheckEdgeGeometry(new(0));
        await Assert.That((check.Issues & BrepEdgeGeometryIssues.OutsideNaturalDomain) != 0).IsEqualTo(native[row] != 0);
        await Assert.That(check.ApproximateLength.HasValue).IsEqualTo(native[row] == 0);
    }

    /// <summary>Checks the SolidCore SCX catalogue 139 quartic and its reversal.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_the_coincident_control_pair_at_each_spline_end(bool reverse)
    {
        // b_spline_curve/p3.rs::coincident_end_control_points_fail_at_the_end_as_at_the_start.
        var curve = new BSplineCurve(4, [default, default, default, new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 0, 0, 0, 1, 1, 1, 1, 1]);
        if (reverse)
            curve = curve.Reverse();

        var body = MakeEndpointValidationWire(curve);
        var result = body.CheckEdgeGeometry(new(0));
        const BrepEdgeGeometryIssues ends = BrepEdgeGeometryIssues.StartCoincidentSplineControls |
            BrepEdgeGeometryIssues.EndCoincidentSplineControls;
        await Assert.That(result.Issues & ends).IsEqualTo(reverse
            ? BrepEdgeGeometryIssues.EndCoincidentSplineControls : BrepEdgeGeometryIssues.StartCoincidentSplineControls);
        await Assert.That(result.CoincidentControlSpan).IsNull();
    }

    /// <summary>Checks the native zero-speed-end exception with the edge's support and interval context.</summary>
    [Test]
    [Arguments(false, "wire", true)]
    [Arguments(true, "wire", true)]
    [Arguments(false, "plane", false)]
    [Arguments(true, "plane", false)]
    [Arguments(false, "tangent", false)]
    [Arguments(true, "tangent", false)]
    [Arguments(false, "angled", true)]
    [Arguments(true, "angled", true)]
    [Arguments(false, "clipped", true)]
    [Arguments(true, "clipped", true)]
    public async Task Should_require_a_supported_zero_speed_spline_end(bool reverse, string context, bool fault)
    {
        var curve = new BSplineCurve(3, [default, default, new(1d / 3, 0, 0), new(1, 1, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]).InsertKnot(5e-5);
        if (reverse)
            curve = curve.Reverse();

        var body = MakeEndpointValidationWire(curve);
        if (context != "wire")
        {
            // The native test supplies face-tangency and edge-end context independently of radius measurements.
            Vector3d[] rays = context switch
            {
                "tangent" => [new(0, 1, 0), new(0, -1, 0)],
                "angled" => [new(0, 1, 0), new(0, 0, 1)],
                _ => [new(0, 1, 0)],
            };
            var sheets = BrepRadialSectorTests.JoinedSheets(rays);
            var edges = sheets.Edges.ToArray();
            var vertices = sheets.Vertices.ToArray();
            var domain = context == "clipped"
                ? reverse ? new ParameterInterval(0, .75) : new ParameterInterval(.25, 1)
                : new ParameterInterval(0, 1);
            edges[0] = edges[0] with { Curve = curve, Interval = domain };
            vertices[0] = new(curve.Evaluate(domain.Min));
            vertices[1] = new(curve.Evaluate(domain.Max));
            body = new Brep(vertices, edges, sheets.Loops.ToArray(), sheets.Faces.ToArray(),
                sheets.Shells.ToArray(), sheets.Regions.ToArray());
        }

        var result = body.CheckEdgeGeometry(new(0));
        await Assert.That(result.Issues.HasFlag(BrepEdgeGeometryIssues.StartCoincidentSplineControls))
            .IsEqualTo(fault && !reverse);
        await Assert.That(result.Issues.HasFlag(BrepEdgeGeometryIssues.EndCoincidentSplineControls))
            .IsEqualTo(fault && reverse);
    }

    /// <summary>Uses each endpoint's own effective zero, including an inclusive coincidence boundary.</summary>
    [Test]
    [Arguments(1e-7, true)]
    [Arguments(1.001e-7, false)]
    public async Task Should_scale_the_end_control_tolerance_from_the_actual_end(double distance, bool fault)
    {
        // The end X coordinate is 99999, giving a scaled effective zero of 1e-7.
        // Vary Y so subtraction retains the authored distance even with a large X coordinate.
        var curve = new BSplineCurve(3, [default, new(1, 1, 0), new(99999, distance, 0), new(99999, 0, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        var result = MakeEndpointValidationWire(curve).CheckEdgeGeometry(new(0));
        await Assert.That(result.Issues.HasFlag(BrepEdgeGeometryIssues.EndCoincidentSplineControls)).IsEqualTo(fault);
        await Assert.That(result.Issues.HasFlag(BrepEdgeGeometryIssues.StartCoincidentSplineControls)).IsFalse();
    }

    private static Brep MakeEndpointValidationWire(BSplineCurve curve) =>
        new([new(curve.Evaluate(0)), new(curve.Evaluate(1))], [new(curve, new(0, 1), new(0), new(1))],
            [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);

    /// <summary>Compares the endpoint radius exemption on a lamina edge and on two tangent face occurrences.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_match_native_tangent_end_radius_exemption(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-edge-radius-tangent-end-{scenario}"];
        Vector3d[] rays = scenario == 0 ? [new(0, 1, 0)] : [new(0, 1, 0), new(0, -1, 0)];
        var sheets = BrepRadialSectorTests.JoinedSheets(rays);
        var edges = sheets.Edges.ToArray();
        var faces = sheets.Faces.ToArray();
        var loops = sheets.Loops.ToArray();
        double[] knots = [0, 0, 0, 0, 1, 1, 1, 1];
        const double joint = 5e-6;
        edges[0] = edges[0] with
        {
            Curve = new BSplineCurve(3, [default, default, new(.5, .2, 0), new(1, 0, 0)], knots).InsertKnot(joint),
        };
        for (var i = 0; i < faces.Length; i++)
        {
            var uses = loops[i].Edges.ToArray();
            uses[0] = uses[0] with
            {
                ParameterCurve = new BSplineCurve(3, [default, default, new(.5, i == 0 ? .2 : -.2, 0), new(1, 0, 0)], knots)
                    .InsertKnot(joint),
            };
            loops[i] = new(uses);
            faces[i] = new(faces[i].Plane!, new(0, -.4, 1, 1), [new(i)]);
        }
        var body = new Brep(sheets.Vertices.ToArray(), edges, loops, faces, sheets.Shells.ToArray(), sheets.Regions.ToArray());
        var result = body.CheckEdgeGeometry(new(0));

        await Assert.That(result.SmallRadiusIssue.HasValue).IsEqualTo(native[0] != 0);
        await Assert.That((result.Issues & BrepEdgeGeometryIssues.SmallCurvatureRadius) != 0).IsEqualTo(native[0] != 0);
    }

    /// <summary>Checks the original UV image against the entire natural support before mapped positions can hide an excursion.</summary>
    [Test]
    [Arguments("inside", false)]
    [Arguments("boundary", false)]
    [Arguments("upper-limit", false)]
    [Arguments("above-limit", true)]
    [Arguments("lower-limit", false)]
    [Arguments("below-limit", true)]
    [Arguments("outside", true)]
    [Arguments("retained-edge", true)]
    [Arguments("stored-clip", false)]
    [Arguments("polynomial-control-outside", false)]
    [Arguments("rational-control-outside", false)]
    [Arguments("rational-curve-outside", true)]
    [Arguments("outside-v", true)]
    public async Task Should_check_the_whole_curve_on_surface_uv_image(string scenario, bool outside)
    {
        // The pinned curve_assert_valid.rs::crv_on_surf cases use (0.1, 0.2) to (0.9, 0.7) or (3, 0.7).
        const double tolerance = 100 * 1e-12;
        var controls = scenario switch
        {
            "boundary" => UvLine(0, 1),
            "upper-limit" => UvLine(.1, 1 + tolerance),
            "above-limit" => UvLine(.1, Math.BitIncrement(1 + tolerance)),
            "lower-limit" => UvLine(-tolerance, .9),
            "below-limit" => UvLine(Math.BitDecrement(-tolerance), .9),
            "outside" or "retained-edge" => UvLine(.1, 3),
            "polynomial-control-outside" => UvQuadratic(1.5, rational: false),
            "rational-control-outside" => UvQuadratic(1.3, rational: true),
            "rational-curve-outside" => UvQuadratic(1.6, rational: true),
            "outside-v" => UvLine(.1, .9, endV: 1.2),
            _ => UvLine(.1, .9),
        };
        var clip = scenario == "stored-clip" ? new FaceDomainRecord(.2, .1, .8, .9) : new(0, 0, 1, 1);
        var retained = scenario == "retained-edge" ? .25 : 1;
        var record = MakeTraceWire(controls, clip, retained);
        var stored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var body = BrepConverter.ToKernel(stored, validateTopology: true);
        var curve = (CurveOnSurface)body.GetEdge(new(0)).Curve;
        await Assert.That(body.CheckTopology()).IsEmpty();
        if (scenario == "retained-edge")
        {
            await Assert.That(curve.EvaluateUv(retained).X).IsEqualTo(.825).Within(1e-13);
            await Assert.That(curve.EvaluateUv(curve.DomainEnd).X).IsEqualTo(3d);
        }
        else if (scenario == "stored-clip")
        {
            await Assert.That(curve.EvaluateUv(curve.DomainEnd).X).IsEqualTo(.9);
            await Assert.That(curve.Evaluate(retained).X).IsEqualTo(.8).Within(1e-14);
        }
        else if (scenario is "polynomial-control-outside" or "rational-control-outside" or "rational-curve-outside")
        {
            // Symmetry places the extremum at t=1/2. With weights (1, 2, 1), U there is (0.1 + middle U) / 1.5.
            var largestU = scenario == "polynomial-control-outside" ? .85 : (.1 + controls.Controls[1].X) / 1.5;
            await Assert.That(curve.EvaluateUv(.5).X).IsEqualTo(largestU).Within(1e-14);
        }

        var geometry = body.CheckEdgeGeometry(new(0));
        var portable = BrepOperations.Check(stored);
        await Assert.That(geometry.Issues).IsEqualTo(outside
            ? BrepEdgeGeometryIssues.CurveOnSurfaceUvOutsideNaturalDomain
            : BrepEdgeGeometryIssues.None);
        await Assert.That(geometry.StartGap).IsEqualTo(0d);
        await Assert.That(geometry.EndGap).IsEqualTo(0d);
        await Assert.That(portable.GeometryChecked).IsTrue();
        await Assert.That(portable.IsValid).IsEqualTo(!outside);
        if (outside)
            await Assert.That(portable.Findings.Single()).IsEqualTo(new BrepValidationFinding(BrepValidationKind.EdgeGeometry,
                BrepValidationSeverity.Failure, BrepTopologyEntity.Edge, 0));
        else
            await Assert.That(portable.Findings).IsEmpty();
    }

    /// <summary>Limits expensive containment refinement while retaining the direct proof for a contained control net.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_unmeasured_when_a_high_degree_uv_curve_requires_expensive_extraction(bool outsideControl)
    {
        const int degree = 128;
        var controls = Enumerable.Range(0, degree + 1)
            .Select(i => new Coordinate3(outsideControl && i == degree / 2 ? 1.4 : .2, .2 + .6 * i / degree, 0))
            .ToImmutableArray();
        var knots = Enumerable.Repeat(0d, degree + 1).Concat(Enumerable.Repeat(1d, degree + 1)).ToImmutableArray();
        var record = MakeTraceWire(new(degree, controls, knots, []), new(0, 0, 1, 1), 1);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var trace = (CurveOnSurface)body.GetEdge(new(0)).Curve;
        // Only the central U control changes. Its Bernstein basis reaches its maximum at the midpoint.
        await Assert.That(trace.EvaluateUv(.5).X).IsLessThan(.4);

        var geometry = body.CheckEdgeGeometry(new(0));
        var portable = BrepOperations.Check(record);
        await Assert.That(geometry.Issues).IsEqualTo(outsideControl
            ? BrepEdgeGeometryIssues.UnmeasuredCurve
            : BrepEdgeGeometryIssues.None);
        await Assert.That(portable.GeometryChecked).IsTrue();
        await Assert.That(portable.IsValid).IsEqualTo(!outsideControl);
        if (outsideControl)
            await Assert.That(portable.Findings.Single()).IsEqualTo(new BrepValidationFinding(BrepValidationKind.EdgeGeometry,
                BrepValidationSeverity.Unmeasured, BrepTopologyEntity.Edge, 0));
        else
            await Assert.That(portable.Findings).IsEmpty();
    }

    private static SplineCurveRecord UvLine(double startU, double endU, double endV = .7) =>
        new(1, [new(startU, .2, 0), new(endU, endV, 0)], [0, 0, 1, 1], []);

    private static SplineCurveRecord UvQuadratic(double middleU, bool rational) =>
        new(2, [new(.2, .2, 0), new(middleU, .5, 0), new(.2, .8, 0)], [0, 0, 0, 1, 1, 1], rational ? [1, 2, 1] : []);

    private static BrepRecord MakeTraceWire(SplineCurveRecord parameters, FaceDomainRecord clip, double end)
    {
        var surface = new SplineSurfaceRecord(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1], []);
        var trace = new CurveOnSurfaceRecord(surface, parameters, clip);
        var curve = CurveConverter.ToKernel(trace);
        var a = curve.Evaluate(0);
        var b = curve.Evaluate(end, SplineKnotSide.Left);
        return new(BrepRecord.CurrentVersion, [new(new(a.X, a.Y, a.Z), null), new(new(b.X, b.Y, b.Z), null)],
            [new(trace, 0, end, 0, 1, false, null)], [], [], [new([], [0])], [new(true, false, [new(0, false)])]);
    }
}
