namespace TedToolkit.Geometry.Tests;

internal sealed class CheckEdgeRadialSectorsTests
{
    /// <summary>Compares the adjacent occurrence, tangency decision and frame witnesses for each native sector.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    public async Task Should_match_native_sector_consistency(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-edge-sector-consistency-{scenario}"];
        Vector3d[] directions = scenario switch
        {
            1 => [new(0, 1, 0), new(0, -1, 0)],
            2 => [new(0, 1, 0), AtDegrees(177)],
            3 => [new(0, 1, 0), AtDegrees(173)],
            4 => [new(0, 1, 0), new(0, 0, 1), new(0, -1, 0)],
            5 => [new(0, 1, 0), new(0, 1, 0)],
            _ => [new(0, 1, 0), new(0, 0, 1)],
        };
        var body = BrepRadialSectorTests.JoinedSheets(directions);
        var checks = body.CheckEdgeRadialSectors(new(0)).OrderBy(check => check.Occurrence.Face.Index).ToArray();

        await Assert.That(checks.Length).IsEqualTo(native.Length / 7);
        for (var i = 0; i < checks.Length; i++)
        {
            var check = checks[i];
            var offset = i * 7;
            await Assert.That(check.Occurrence.Face.Index).IsEqualTo((int)native[offset]);
            await Assert.That(check.Partner.Face.Index).IsEqualTo((int)native[offset + 1]);
            await Assert.That(check.IsTangent).IsEqualTo(native[offset + 2] != 0);
            await Assert.That(check.NormalDot!.Value).IsEqualTo(native[offset + 3]).Within(1e-12);
            await Assert.That(check.OrientationProduct!.Value).IsEqualTo(native[offset + 4]).Within(1e-12);
            await Assert.That(check.SampleGap!.Value).IsEqualTo(native[offset + 5]).Within(1e-12);
            await Assert.That(check.Issues).IsEqualTo((BrepEdgeSectorIssues)native[offset + 6]);
        }

        static Vector3d AtDegrees(double degrees) => new(0, Math.Cos(degrees * Math.PI / 180), Math.Sin(degrees * Math.PI / 180));
    }

    /// <summary>Checks that a measured sector reports mismatched shell ownership independently of its geometry.</summary>
    [Test]
    public async Task Should_report_radial_sides_on_different_shells()
    {
        var sheets = BrepRadialSectorTests.JoinedSheets([new(0, 1, 0), new(0, 0, 1)]);
        BrepShell[] shells = [new(new(0), [new(new(0), false), new(new(0), true)]),
            new(new(0), [new(new(1), false), new(new(1), true)])];
        var body = new Brep(sheets.Vertices.ToArray(), sheets.Edges.ToArray(), sheets.Loops.ToArray(),
            sheets.Faces.ToArray(), shells, [new(true, [new(0), new(1)])]);
        var checks = body.CheckEdgeRadialSectors(new(0));
        await Assert.That(checks.Length).IsEqualTo(2);
        await Assert.That(checks.All(check => check.Issues == BrepEdgeSectorIssues.ShellMismatch)).IsTrue();
    }

    /// <summary>Checks an edge with one face occurrence and cancellation before the radial scan.</summary>
    [Test]
    public async Task Should_skip_lamina_edges_and_observe_cancellation()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        await Assert.That(sheet.CheckEdgeRadialSectors(new(0))).IsEmpty();
        using var source = new CancellationTokenSource();
        source.Cancel();
        await Assert.That(() => sheet.CheckEdgeRadialSectors(new(0), source.Token)).Throws<OperationCanceledException>();
    }
}
