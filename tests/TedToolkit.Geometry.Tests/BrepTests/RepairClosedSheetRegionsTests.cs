using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class RepairClosedSheetRegionsTests
{
    /// <summary>Matches the native closed-sheet pass across closed, open, and already separated shell layouts.</summary>
    [Test]
    [Arguments("open")]
    [Arguments("separated")]
    [Arguments("closed-box")]
    [Arguments("closed-cylinder")]
    [Arguments("disjoint-combined")]
    [Arguments("disjoint-reversed")]
    [Arguments("disjoint-transverse")]
    [Arguments("disjoint-separate")]
    public async Task Should_match_native_shell_repair(string name)
    {
        var reference = await SolidCoreReference.ReadObservations("healing_regions", "TEDTOOLKIT_HEALING_REGIONS_REFERENCE");
        var label = $"sheet-repair-{name}";
        var source = MakeBody(name);
        await HealingTopologyCases.CompareNumbers(Describe(source), reference[$"{label}-input"], "input regions");
        var expected = reference[$"{label}-attempts"];
        var repaired = source.RepairClosedSheetRegions();
        await Assert.That(repaired.Attempts.Length).IsEqualTo((int)expected[1]);
        await Assert.That(repaired.Attempts.Count(attempt => attempt.NewShell.HasValue)).IsEqualTo((int)expected[2]);
        await Assert.That(repaired.Attempts.Count(attempt => attempt.NewRegion.HasValue)).IsEqualTo((int)expected[3]);
        await HealingTopologyCases.CompareNumbers(Describe(repaired.Body), reference[$"{label}-output"], "output regions");

        var portable = BrepConverter.ToRecordWithRadialUses(source);
        var output = BrepOperations.RepairClosedSheetRegions(portable);
        if (expected[2] == 0)
        {
            await Assert.That(ReferenceEquals(source, repaired.Body)).IsTrue();
            await Assert.That(ReferenceEquals(portable, output.Body)).IsTrue();
            return;
        }

        output.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(output.Body, validateTopology: true);
        await HealingTopologyCases.CompareNumbers(Describe(restored), reference[$"{label}-output"], "portable regions");
        var issues = restored.CheckTopology();
        await Assert.That(issues.Length).IsEqualTo((int)reference[$"{label}-disconnected"][0]);
        await Assert.That(issues.All(issue => issue.Kind == BrepTopologyIssueKind.DisconnectedShell)).IsTrue();
        await Assert.That(restored.RepairClosedSheetRegions().Attempts).IsEmpty();
        await Assert.That(repaired.Body.Vertices.SequenceEqual(source.Vertices)).IsTrue();
        await Assert.That(repaired.Body.Edges.SequenceEqual(source.Edges)).IsTrue();
        await Assert.That(repaired.Body.Faces.SequenceEqual(source.Faces)).IsTrue();
        foreach (var attempt in output.Attempts)
        {
            var shell = restored.GetShell(attempt.NewShell!.Value);
            await Assert.That(shell.Region).IsEqualTo(attempt.NewRegion!.Value);
            await Assert.That(shell.Faces.Contains(attempt.Seed)).IsTrue();
        }
        var disjoint = name.StartsWith("disjoint-", StringComparison.Ordinal);
        if (disjoint)
            await HealingTopologyCases.CompareNumbers([1, 1, 1], reference[$"{label}-partial"], "native partial publication");
        var expectedVolume = name == "closed-cylinder" ? 16 * Math.PI : disjoint ? 48 : 24;
        await Assert.That(restored.GetVolume()).IsEqualTo(expectedVolume).Within(1e-5);
    }

    [Test]
    public async Task Should_cancel_before_scanning_closed_sheets()
    {
        var source = MakeBody("closed-box");
        await Assert.That(() => source.RepairClosedSheetRegions(new(canceled: true))).Throws<OperationCanceledException>();
    }

    internal static Brep MakeBody(string name)
    {
        if (name == "open")
            return BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
        var primitive = name == "closed-cylinder"
            ? BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4)
            : BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        if (name == "separated")
            return primitive;
        if (name.StartsWith("disjoint-", StringComparison.Ordinal))
        {
            Vector3d offset = name switch { "disjoint-reversed" => new(-5, 0, 0), "disjoint-transverse" => new(0, 5, 0), _ => new(5, 0, 0) };
            primitive = BrepStitcher.Compose([primitive, primitive.Translate(offset)], preserveRadialOrder: true);
        }
        var shells = name == "disjoint-separate"
            ? primitive.Shells.ToArray().Select(shell => new BrepShell(new(0), shell.Faces.ToArray())).ToArray()
            : [new BrepShell(new(0), primitive.Shells.ToArray().SelectMany(shell => shell.Faces.ToArray()).ToArray())];
        var region = new BrepRegion(true, Enumerable.Range(0, shells.Length).Select(i => new BrepShellId(i)).ToArray());
        return new(primitive.Vertices.ToArray(), primitive.Edges.ToArray(), primitive.Loops.ToArray(), primitive.Faces.ToArray(),
            shells, [region], primitive.Tolerance);
    }

    internal static double[] Describe(Brep body)
    {
        var regionsByFaceSide = new int[2 * body.Faces.Length];
        foreach (var shell in body.Shells)
            foreach (var side in shell.Faces)
                regionsByFaceSide[2 * side.Face.Index + (side.IsReversed ? 1 : 0)] = shell.Region.Index;
        var shared = Enumerable.Range(0, body.Faces.Length).Count(i => regionsByFaceSide[2 * i] == regionsByFaceSide[2 * i + 1]);
        var regions = body.Regions.ToArray();
        var bounded = regions.Where(region => !region.IsExterior).Select(region =>
            (Void: region.IsVoid ? 1d : 0, Size: region.Shells.ToArray().Sum(shell => body.GetShell(shell).Faces.Length)))
            .OrderBy(region => region.Void).ThenBy(region => region.Size);
        return [regions.Length, body.Shells.Length, shared, regions.Single(region => region.IsExterior).Shells.Length,
            .. bounded.SelectMany(region => new[] { region.Void, (double)region.Size })];
    }
}
