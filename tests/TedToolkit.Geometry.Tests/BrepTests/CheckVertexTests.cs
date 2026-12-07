namespace TedToolkit.Geometry.Tests;

internal sealed class CheckVertexTests
{
    /// <summary>Compares the largest support gap and local tolerance decision at a three-face corner.</summary>
    [Test]
    [Arguments(0, 0d, 1e-7)]
    [Arguments(1, 1.3e-5, 2.1e-5)]
    [Arguments(2, 3e-5, 1e-7)]
    [Arguments(3, 3e-5, 4e-5)]
    [Arguments(4, 3e-5, .0201)]
    [Arguments(5, 2e-5, 1e-7)]
    public async Task Should_match_native_corner_support_gap_decisions(int scenario, double offset, double radius)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-vertex-validity-{scenario}"];
        var original = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        var vertices = original.Vertices.ToArray();
        var corner = Array.FindIndex(vertices, item => item.Point == default);
        vertices[corner] = new(new(offset, offset, offset)) { Tolerance = radius };
        var body = new Brep(vertices, original.Edges.ToArray(), original.Loops.ToArray(), original.Faces.ToArray(),
            original.Shells.ToArray(), original.Regions.ToArray(), original.Tolerance);

        var actual = body.CheckVertex(new(corner));

        await Assert.That(actual.MaximumFaceGap!.Value.Projection.Distance).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(actual.FaceGapTolerance).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That((actual.Issues & BrepVertexIssues.FaceSupportGap) != 0).IsEqualTo(native[2] != 0);
        await Assert.That((actual.Issues & BrepVertexIssues.InvalidOwnership) == 0).IsEqualTo(native[3] != 0);
        await Assert.That((actual.Issues & BrepVertexIssues.UnmeasuredFaceGap) == 0).IsTrue();
        if (scenario == 1)
            await Assert.That(vertices[corner].Point.OffsetFrom(default).Length).IsGreaterThan(actual.FaceGapTolerance);
    }

    /// <summary>Checks the shared vertex's context when a point loop and boundary use belong to the same face.</summary>
    [Test]
    public async Task Should_accept_consistent_point_loop_and_edge_contexts()
    {
        var native = (await CurvatureSampleReference.Read())["brep-vertex-validity-point-loop"];
        var body = BrepFaceLoopValidationTests.MakeFace(7);

        await Assert.That((body.CheckVertex(new(0)).Issues & BrepVertexIssues.InvalidOwnership) == 0).IsEqualTo(native[0] != 0);
    }

    /// <summary>Reports point-shell reuse and leaves a valid isolated vertex without a face gap.</summary>
    [Test]
    public async Task Should_report_point_shell_reuse()
    {
        BrepVertex[] vertices = [new(default)];
        var shell = new BrepShell(new(0), [], [], new(0));
        var isolated = new Brep(vertices, [], [], [], [shell], [new(true, [new(0)])]);
        var shared = new Brep(vertices, [], [], [], [shell, shell], [new(true, [new(0), new(1)])]);

        await Assert.That(isolated.CheckVertex(new(0)).MaximumFaceGap).IsNull();
        await Assert.That(isolated.CheckVertex(new(0)).Issues).IsEqualTo(BrepVertexIssues.None);
        await Assert.That(shared.CheckVertex(new(0)).Issues).IsEqualTo(BrepVertexIssues.InvalidOwnership);
    }
}
