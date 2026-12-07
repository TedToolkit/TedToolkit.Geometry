namespace TedToolkit.Geometry.Tests;

internal sealed class BrepSolidValidationTests
{
    [Test]
    [Arguments(0, null, null)]
    [Arguments(1, BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Face)]
    [Arguments(2, BrepTopologyIssueKind.InvalidReference, BrepTopologyEntity.Face)]
    [Arguments(3, BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Vertex)]
    [Arguments(4, BrepTopologyIssueKind.DisconnectedRegion, BrepTopologyEntity.Region)]
    public async Task Should_find_structural_defects_before_running_geometry(int defect, BrepTopologyIssueKind? issue,
        BrepTopologyEntity? entity)
    {
        var native = (await CurvatureSampleReference.Read())["brep-structural-validation"];
        var body = Box();
        body = defect switch
        {
            1 => ChangeFirstFaceSide(body, side => side, remove: true),
            2 => ChangeFirstFace(body, face => face.WithLoops([new(body.Loops.Length)])),
            3 => Copy(body, vertices: [.. body.Vertices, new(new(5, 5, 5))]),
            4 => Copy(body, regions: [.. body.Regions, new(false, [])]),
            _ => body,
        };
        var defects = body.CheckTopology();
        await Assert.That(defects.Length == 0).IsEqualTo(native[defect] != 0);
        if (issue is { } kind)
        {
            await Assert.That(defects.Any(found => found.Kind == kind && found.Entity == entity)).IsTrue();
            var check = body.CheckOutwardSolid();
            await Assert.That(check.Status).IsEqualTo(BrepSolidCheckStatus.InvalidTopology);
            await Assert.That(check.Gaps).IsNull();
        }
    }

    [Test]
    [Arguments(0, BrepSolidCheckStatus.Outward, BrepSolidCheckStatus.Outward)]
    [Arguments(1, BrepSolidCheckStatus.NotManifold, BrepSolidCheckStatus.NotClosedSolids)]
    [Arguments(2, BrepSolidCheckStatus.InvalidVertexTolerance, BrepSolidCheckStatus.InvalidVertexTolerance)]
    [Arguments(3, BrepSolidCheckStatus.InvalidTopology, BrepSolidCheckStatus.InvalidTopology)]
    [Arguments(4, BrepSolidCheckStatus.NotManifold, BrepSolidCheckStatus.Outward)]
    [Arguments(5, BrepSolidCheckStatus.InvalidEdgeTolerance, BrepSolidCheckStatus.InvalidEdgeTolerance)]
    public async Task Should_check_manifold_and_touching_solids_against_the_pinned_acceptance_gate(int defect,
        BrepSolidCheckStatus expectedStrict, BrepSolidCheckStatus expectedTouching)
    {
        var native = (await CurvatureSampleReference.Read())["brep-outward-validation"];
        var body = defect switch
        {
            1 => BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3),
            2 => IncreaseFirstTolerance(Box()),
            3 => ChangeFirstFaceSide(Box(), side => side with { IsReversed = !side.IsReversed }),
            4 => MakeTouchingSolid(),
            5 => IncreaseFirstEdgeTolerance(Box()),
            _ => Box(),
        };

        var strict = body.CheckOutwardSolid();
        var touching = body.CheckOutwardSolid(allowTouchingSolids: true);
        await Assert.That(strict.Status).IsEqualTo(expectedStrict);
        await Assert.That(touching.Status).IsEqualTo(expectedTouching);
        await Assert.That(strict.IsOutward).IsEqualTo(native[2 * defect] == 0);
        await Assert.That(touching.IsOutward).IsEqualTo(native[2 * defect + 1] == 0);
        if (touching.IsOutward)
        {
            await Assert.That(touching.Volume?.Sign).IsEqualTo(BrepVolumeSign.Positive);
            await Assert.That(touching.Gaps!.Passes).IsTrue();
        }
        if (defect == 2)
            await Assert.That(strict.VertexToleranceIssues?.Single().Kind).IsEqualTo(BrepVertexToleranceIssueKind.ExceedsLimit);
        if (defect == 5)
            await Assert.That(strict.Edge).IsEqualTo(new BrepEdgeId(0));
    }

    [Test]
    public async Task Should_accept_the_exact_box_from_the_public_primitive_factory()
    {
        var exact = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        await Assert.That(exact.CheckOutwardSolid().Status).IsEqualTo(BrepSolidCheckStatus.Outward);
        await Assert.That(exact.Vertices.ToArray().All(vertex => vertex.Tolerance == 0)).IsTrue();
        await Assert.That(exact.Edges.ToArray().All(edge => edge.Tolerance == 0)).IsTrue();
    }

    [Test]
    public async Task Should_report_geometry_before_volume_and_distinguish_an_inside_out_result()
    {
        var box = Box();
        var loop = box.Faces[0].Loops[0];
        var loops = box.Loops.ToArray();
        var uses = loops[loop.Index].Edges.ToArray();
        Array.Reverse(uses);
        for (var i = 0; i < uses.Length; i++)
            uses[i] = uses[i] with { IsReversed = !uses[i].IsReversed };
        loops[loop.Index] = new(uses);
        var winding = Copy(box, loops: loops).CheckOutwardSolid();
        await Assert.That(winding.Status).IsEqualTo(BrepSolidCheckStatus.InvalidLoopOrientation);
        await Assert.That(winding.Loop).IsEqualTo(loop);

        var vertices = box.Vertices.ToArray();
        vertices[0] = vertices[0] with { Point = vertices[0].Point.Along(new(1, 0, 0), .001) };
        var gap = Copy(box, vertices: vertices).CheckOutwardSolid();
        await Assert.That(gap.Status).IsEqualTo(BrepSolidCheckStatus.InvalidToleranceGap);
        await Assert.That(gap.Gaps!.MaximumVertexEdgeGap).IsGreaterThan(0);
        await Assert.That(gap.Volume).IsNull();

        var expanded = ChangeFirstFace(box, face => new(face.NurbsForm.ElevateDegreeU(2), face.Loops.ToArray(),
            face.FirstSideIsReversed));
        var elevated = expanded.CheckOutwardSolid();
        await Assert.That(elevated.Status).IsEqualTo(BrepSolidCheckStatus.Outward);
        var elevatedVolume = elevated.Volume.GetValueOrDefault();
        await Assert.That(elevatedVolume.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(elevatedVolume.Lower).IsLessThanOrEqualTo(24);
        await Assert.That(elevatedVolume.Upper).IsGreaterThanOrEqualTo(24);

        var shells = box.Shells.ToArray().Select(shell => new BrepShell(shell.Region,
            shell.Faces.ToArray().Select(side => side with { IsReversed = !side.IsReversed }).ToArray())).ToArray();
        var negative = Copy(box, shells: shells).CheckOutwardSolid();
        await Assert.That(negative.Status).IsEqualTo(BrepSolidCheckStatus.NegativeVolume);
        await Assert.That(negative.Volume?.Sign).IsEqualTo(BrepVolumeSign.Negative);
    }

    [Test]
    public async Task Should_cancel_structural_and_solid_checks()
    {
        var body = Box();
        using var cancel = new CancellationTokenSource();
        cancel.Cancel();
        await Assert.That(() => body.CheckTopology(cancel.Token)).Throws<OperationCanceledException>();
        await Assert.That(() => body.CheckOutwardSolid(cancellationToken: cancel.Token)).Throws<OperationCanceledException>();
    }

    private static Brep Box()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        return Copy(body, vertices: body.Vertices.ToArray().Select(v => v with { Tolerance = body.Tolerance }).ToArray(),
            edges: body.Edges.ToArray().Select(e => e with { Tolerance = body.Tolerance }).ToArray());
    }

    private static Brep MakeTouchingSolid()
    {
        var left = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var right = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1, 1, 0)), 1, 1, 1);
        return BrepStitcher.StitchAdvanced([left, right], 1e-4,
            new(SplitEdgesAtVertices: false, ManifoldOnly: false)).Body;
    }

    private static Brep IncreaseFirstTolerance(Brep body)
    {
        var vertices = body.Vertices.ToArray();
        vertices[0] = vertices[0] with { Tolerance = 3000 * body.Tolerance };
        return Copy(body, vertices: vertices);
    }

    private static Brep IncreaseFirstEdgeTolerance(Brep body)
    {
        var edges = body.Edges.ToArray();
        edges[0] = edges[0] with { Tolerance = 1000 * body.Tolerance };
        return Copy(body, edges: edges);
    }

    private static Brep ChangeFirstFaceSide(Brep body, Func<BrepFaceUse, BrepFaceUse> change, bool remove = false)
    {
        var shells = body.Shells.ToArray();
        var sides = shells[0].Faces.ToArray();
        sides[0] = change(sides[0]);
        shells[0] = new(shells[0].Region, remove ? sides[1..] : sides);
        return Copy(body, shells: shells);
    }

    private static Brep ChangeFirstFace(Brep body, Func<BrepFace, BrepFace> change)
    {
        var faces = body.Faces.ToArray();
        faces[0] = change(faces[0]);
        return Copy(body, faces: faces);
    }

    private static Brep Copy(Brep body, BrepVertex[]? vertices = null, BrepEdge[]? edges = null, BrepLoop[]? loops = null,
        BrepFace[]? faces = null, BrepShell[]? shells = null, BrepRegion[]? regions = null) =>
        new(vertices ?? body.Vertices.ToArray(), edges ?? body.Edges.ToArray(), loops ?? body.Loops.ToArray(),
            faces ?? body.Faces.ToArray(), shells ?? body.Shells.ToArray(), regions ?? body.Regions.ToArray(), body.Tolerance);
}
