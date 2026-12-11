namespace TedToolkit.Geometry.Tests;

internal sealed class CheckBrepTests
{
    /// <summary>Compares acceptance and phase selection on a solid, a sheet, and a missing face mate.</summary>
    [Test]
    [Arguments(0, BrepValidationLevel.Basic)]
    [Arguments(0, BrepValidationLevel.Geometry)]
    [Arguments(0, BrepValidationLevel.Full)]
    [Arguments(1, BrepValidationLevel.Basic)]
    [Arguments(1, BrepValidationLevel.Full)]
    [Arguments(2, BrepValidationLevel.Basic)]
    [Arguments(2, BrepValidationLevel.Full)]
    public async Task Should_match_whole_body_acceptance_and_the_structural_gate(int scenario, BrepValidationLevel level)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-validation-{scenario}-{(int)level}"];
        var body = scenario == 1
            ? BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3)
            : BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        if (scenario == 2)
        {
            var shells = body.Shells.ToArray();
            shells[0] = new(shells[0].Region, shells[0].Faces[1..].ToArray());
            body = Copy(body, shells: shells);
        }

        var result = body.CheckBrep(level);

        await Assert.That(result.GeometryChecked).IsEqualTo(native[0] != 0);
        await Assert.That(result.IsValid).IsEqualTo(native[1] != 0).Because(string.Join(", ", result.Findings));
        await Assert.That(result.Findings).IsEmpty();
        if (scenario == 2)
        {
            await Assert.That(result.TopologyIssues.Any(issue => issue.Kind == BrepTopologyIssueKind.InvalidOwnership))
                .IsTrue();
            await Assert.That(result.ToleranceGaps).IsNull();
        }
        else
            await Assert.That(result.ToleranceGaps?.Passes).IsTrue();
    }

    /// <summary>Compares the change in diagnostics when the requested level checks face edge coincidence.</summary>
    [Test]
    [Arguments(BrepValidationLevel.Basic)]
    [Arguments(BrepValidationLevel.Geometry)]
    [Arguments(BrepValidationLevel.Full)]
    public async Task Should_run_the_face_overlap_check_at_the_full_level(BrepValidationLevel level)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-validation-3-{(int)level}"];
        var body = BrepFaceLoopValidationTests.MakeFace(11);
        var result = body.CheckBrep(level);

        await Assert.That(result.GeometryChecked).IsEqualTo(native[0] != 0);
        var overlaps = result.Findings.Where(finding => finding.Kind == BrepValidationKind.OverlappingFaceEdges).ToArray();
        await Assert.That(overlaps.Length == 1).IsEqualTo(native[3] != 0);
        if (native[3] != 0)
        {
            await Assert.That(overlaps[0]).IsEqualTo(new BrepValidationFinding(BrepValidationKind.OverlappingFaceEdges,
                BrepValidationSeverity.Failure, BrepTopologyEntity.Face, 0));
            await Assert.That(result.IsValid).IsFalse();
        }
    }

    /// <summary>Compares a warning-only diagnosis with the native validity decision.</summary>
    [Test]
    public async Task Should_allow_the_warning_for_separate_face_shells()
    {
        var native = (await CurvatureSampleReference.Read())["brep-validation-4-0"];
        var pair = CheckTopologyTests.MakeFacePair(0);
        var sides = pair.Shells[0].Faces;
        var body = Copy(pair, shells: [new(new(0), sides[..2].ToArray()), new(new(0), sides[2..].ToArray())],
            regions: [new(true, [new(0), new(1)])]);

        var result = body.CheckBrep();

        await Assert.That(result.IsValid).IsEqualTo(native[1] != 0);
        await Assert.That(native[2]).IsEqualTo(1);
        await Assert.That(result.Findings.Single()).IsEqualTo(new BrepValidationFinding(
            BrepValidationKind.SeparateFaceShells, BrepValidationSeverity.Warning, BrepTopologyEntity.Body, 0));
    }

    /// <summary>Replays the native warning 147 witness and checks the opposite endpoint and ordinary controls.</summary>
    [Test]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    [Arguments(false, false)]
    public async Task Should_report_reversed_edge_ends_without_repairing_the_curve(bool startTurnsBack, bool endTurnsBack)
    {
        // SolidCore validation/assert_valid.rs::a_reversed_end_is_reported_not_repaired.
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var edges = box.Edges.ToArray();
        var edge = edges[0];
        var (min, max) = (edge.Interval.Min, edge.Interval.Max);
        var start = edge.Curve.Evaluate(min);
        var end = edge.Curve.Evaluate(max);
        var along = end.OffsetFrom(start);
        var turnsBack = startTurnsBack || endTurnsBack;
        Point3d[] controls = turnsBack
            ? [start, start.Along(along, startTurnsBack ? -.001 : .15), start.Along(along, .3),
                start.Along(along, endTurnsBack ? 1.001 : .7), end]
            : [start, start.Along(along, 1d / 6), start.Along(along, .5), start.Along(along, 5d / 6), end];
        var bent = new BSplineCurve(3, controls,
            [min, min, min, min, double.Lerp(min, max, .5), max, max, max, max]);
        edges[0] = edge with { Curve = bent };
        var body = Copy(box, edges: edges);

        var report = body.CheckBrep(BrepValidationLevel.Full);
        var warnings = report.Findings.Where(finding => finding.Kind == BrepValidationKind.EdgeCurveTurnsBack).ToArray();
        var edgeReport = body.CheckEdgeGeometry(new(0));
        await Assert.That(edgeReport.StartTurnsBack).IsEqualTo(startTurnsBack);
        await Assert.That(edgeReport.EndTurnsBack).IsEqualTo(endTurnsBack);
        if (turnsBack)
        {
            await Assert.That(warnings.Single()).IsEqualTo(new BrepValidationFinding(BrepValidationKind.EdgeCurveTurnsBack,
                BrepValidationSeverity.Warning, BrepTopologyEntity.Edge, 0));
            await Assert.That(edgeReport.Issues.HasFlag(BrepEdgeGeometryIssues.LowSplineSpeed)).IsTrue();
            await Assert.That(report.IsValid).IsFalse();
        }
        else
        {
            await Assert.That(warnings).IsEmpty();
            await Assert.That(report.IsValid).IsTrue().Because(string.Join(", ", report.Findings));
        }
        await Assert.That(ReferenceEquals(body.GetEdge(new(0)).Curve, bent)).IsTrue();
    }

    [Test]
    [Arguments(5e-8, false)]
    [Arguments(1e-7, false)]
    [Arguments(2e-7, true)]
    public async Task Should_require_the_return_leg_to_exceed_the_native_model_tolerance(double leg, bool turnsBack)
    {
        var end = new Point3d(1, 0, 0);
        var curve = new BSplineCurve(3, [default, new(-leg, 0, 0), default, new(.7, 0, 0), end],
            [0, 0, 0, 0, .5, 1, 1, 1, 1]);
        var body = new Brep([new(default), new(end)], [new(curve, new(0, 1), new(0), new(1))],
            [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);

        var result = body.CheckEdgeGeometry(new(0));
        await Assert.That(result.StartTurnsBack).IsEqualTo(turnsBack);
        await Assert.That(result.EndTurnsBack).IsFalse();
    }

    /// <summary>Checks that independent incident defects remain visible and the supplied snapshot is preserved.</summary>
    [Test]
    public async Task Should_keep_measured_findings_from_multiple_incident_edges()
    {
        var native = (await CurvatureSampleReference.Read())["brep-validation-5-0"];
        var exact = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var vertices = exact.Vertices.ToArray();
        vertices[0] = vertices[0] with { Point = vertices[0].Point.Along(new(1, 0, 0), .5) };
        var body = Copy(exact, vertices: vertices);

        var result = body.CheckBrep();

        await Assert.That(result.IsValid).IsEqualTo(native[1] != 0);
        await Assert.That(result.ToleranceGaps!.MaximumVertexEdgeGap).IsEqualTo(.5);
        var gaps = result.Findings.Where(finding => finding.Kind == BrepValidationKind.ToleranceGap).ToArray();
        await Assert.That(gaps.Select(finding => finding.Occurrence).Distinct().Count()).IsGreaterThan(1);
        await Assert.That(gaps.All(finding => finding is
            { Severity: BrepValidationSeverity.Failure, Entity: BrepTopologyEntity.Vertex, Index: 0 })).IsTrue();
        await Assert.That(body.Vertices[0]).IsEqualTo(vertices[0]);
    }

    /// <summary>Compares the use of the selected tolerance scope in the whole-body gap pass.</summary>
    [Test]
    [Arguments(BrepToleranceScope.Body, 0)]
    [Arguments(BrepToleranceScope.Stitched, 1)]
    public async Task Should_apply_the_requested_tolerance_scope(BrepToleranceScope scope, int offset)
    {
        var native = (await CurvatureSampleReference.Read())["brep-tolerance-scopes"];
        var body = BrepToleranceGapTests.MakeBody(1e-4, 1e-4, 0, 0, 1.5e-4);

        var result = body.CheckBrep(scope: scope);

        await Assert.That(result.GeometryChecked).IsTrue();
        await Assert.That(result.Findings.Count(finding => finding.Kind == BrepValidationKind.ToleranceGap))
            .IsEqualTo((int)native[offset]);
        await Assert.That(body.Vertices[0].Tolerance).IsEqualTo(1.5e-4);
    }

    /// <summary>Replays the native box regression for a vertex ball near unrelated geometry.</summary>
    [Test]
    [Arguments(0, .1, null)]
    [Arguments(1, .9, null)]
    [Arguments(2, 1.1, BrepVertexToleranceIssueKind.ReachesUnrelatedGeometry)]
    [Arguments(3, 1.5, BrepVertexToleranceIssueKind.ExceedsLimit)]
    [Arguments(4, 2, BrepVertexToleranceIssueKind.ExceedsLimit)]
    public async Task Should_gate_the_entity_walk_on_vertex_tolerance_clearance(int scenario, double radius,
        BrepVertexToleranceIssueKind? expected)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-validation-wide-vertex-{scenario}"];
        const double bodyTolerance = 1d / 1500;
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3).WithTolerance(bodyTolerance);
        var vertices = box.Vertices.ToArray();
        var corner = Array.FindIndex(vertices, static vertex => vertex.Point == default);
        for (var i = 0; i < vertices.Length; i++)
            vertices[i] = vertices[i] with { Tolerance = i == corner ? radius : bodyTolerance };
        var edges = box.Edges.ToArray().Select(edge => edge with { Tolerance = bodyTolerance }).ToArray();
        var body = Copy(box, vertices, edges: edges);

        var report = body.CheckBrep(BrepValidationLevel.Full);

        await Assert.That(report.TopologyIssues).IsEmpty();
        await Assert.That(report.GeometryChecked).IsEqualTo(native[0] != 0);
        await Assert.That(report.IsValid).IsEqualTo(native[1] != 0).Because(string.Join(", ", report.Findings));
        await Assert.That(body.Vertices[corner].Tolerance).IsEqualTo(native[3]);
        await Assert.That(report.VertexToleranceIssues.Count).IsEqualTo(expected.HasValue ? 1 : 0);
        if (expected is { } reason)
        {
            var issue = report.VertexToleranceIssues.Single();
            await Assert.That(issue.Vertex.Index).IsEqualTo(corner);
            await Assert.That(issue.Kind).IsEqualTo(reason);
            await Assert.That(issue.Clearance?.Status == BrepClearanceStatus.Contact).IsEqualTo(native[2] == 2);
            await Assert.That(report.ToleranceGaps).IsNull();
        }
        else
        {
            await Assert.That(native[2]).IsEqualTo(0);
            await Assert.That(report.ToleranceGaps?.Passes).IsTrue();
        }
    }

    /// <summary>Compares the strict upper edge zone at and around the native pointer-check boundary.</summary>
    [Test]
    [Arguments(0, 999)]
    [Arguments(1, 1000)]
    [Arguments(2, 1001)]
    public async Task Should_gate_the_entity_walk_at_the_edge_tolerance_limit(int scenario, int ratio)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-validation-wide-edge-{scenario}"];
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var edges = box.Edges.ToArray();
        edges[0] = edges[0] with { Tolerance = ratio * box.Tolerance };
        var report = Copy(box, edges: edges).CheckBrep();

        await Assert.That(report.GeometryChecked).IsEqualTo(native[0] != 0);
        await Assert.That(report.IsValid).IsEqualTo(native[1] != 0).Because(string.Join(", ", report.Findings));
        var edgeFindings = report.Findings.Where(finding => finding.Kind == BrepValidationKind.EdgeTolerance).ToArray();
        await Assert.That(edgeFindings.Length).IsEqualTo((int)native[2]);
        if (native[2] != 0)
        {
            await Assert.That(edgeFindings[0]).IsEqualTo(new BrepValidationFinding(BrepValidationKind.EdgeTolerance,
                BrepValidationSeverity.Failure, BrepTopologyEntity.Edge, 0));
            await Assert.That(report.ToleranceGaps).IsNull();
        }
    }

    /// <summary>Compares full boundary-pair and partial overlap findings at each native check level.</summary>
    [Test]
    [Arguments(0, BrepValidationLevel.Full)]
    [Arguments(6, BrepValidationLevel.Full)]
    [Arguments(11, BrepValidationLevel.Full)]
    [Arguments(13, BrepValidationLevel.Basic)]
    [Arguments(13, BrepValidationLevel.Geometry)]
    [Arguments(13, BrepValidationLevel.Full)]
    [Arguments(16, BrepValidationLevel.Full)]
    public async Task Should_keep_the_three_face_boundary_checks_distinct(int scenario, BrepValidationLevel level)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-validation-boundary-{scenario}-{(int)level}"];
        var body = BrepFaceLoopValidationTests.MakeFace(scenario);
        var report = body.CheckBrep(level);

        await Assert.That(report.GeometryChecked).IsEqualTo(native[0] != 0);
        BrepValidationKind[] checks = [BrepValidationKind.CoincidentFaceVertices, BrepValidationKind.CoincidentFaceEdges,
            BrepValidationKind.OverlappingFaceEdges];
        for (var i = 0; i < checks.Length; i++)
        {
            var findings = report.Findings.Where(finding => finding.Kind == checks[i]).ToArray();
            await Assert.That(findings.Length).IsEqualTo((int)native[i + 1]);
            if (native[i + 1] != 0)
                await Assert.That(findings[0]).IsEqualTo(new BrepValidationFinding(checks[i],
                    BrepValidationSeverity.Failure, BrepTopologyEntity.Face, 0));
        }
    }

    /// <summary>Checks validation option boundaries and cancellation at entry.</summary>
    [Test]
    public async Task Should_reject_unknown_options_and_cancel_validation()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        await Assert.That(() => body.CheckBrep((BrepValidationLevel)(-1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.CheckBrep(scope: (BrepToleranceScope)(-1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.CheckBrep(cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static Brep Copy(Brep body, BrepVertex[]? vertices = null, BrepShell[]? shells = null, BrepRegion[]? regions = null,
        BrepEdge[]? edges = null) =>
        new(vertices ?? body.Vertices.ToArray(), edges ?? body.Edges.ToArray(), body.Loops.ToArray(), body.Faces.ToArray(),
            shells ?? body.Shells.ToArray(), regions ?? body.Regions.ToArray(), body.Tolerance);
}
