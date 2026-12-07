using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class SplitDisconnectedShellsTests
{
    /// <summary>Matches shell splitting, cavity grouping, orientation, and region inheritance with the fixed Rust baseline.</summary>
    [Test]
    [Arguments("exterior-sheets", 0d)]
    [Arguments("exterior-three", 72d)]
    [Arguments("separate", 48d)]
    [Arguments("bounded-void", 0d)]
    [Arguments("cavity", 1744d)]
    [Arguments("cavity-first", 1744d)]
    public async Task Should_match_native_components_and_regrouped_regions(string name, double volume)
    {
        var reference = await SolidCoreReference.ReadObservations("healing_regions", "TEDTOOLKIT_HEALING_REGIONS_REFERENCE");
        var label = $"disconnected-shells-{name}";
        var (input, regrouped) = MakeInput(name);
        await HealingTopologyCases.CompareNumbers(RepairClosedSheetRegionsTests.Describe(input), reference[$"{label}-before"], "input shell layout");

        var result = input.SplitDisconnectedShells();
        await HealingTopologyCases.CompareNumbers(RepairClosedSheetRegionsTests.Describe(result), reference[$"{label}-after"], "native shell split");
        var retained = regrouped is not { } region || result.GetShell(input.GetRegion(region).Shells[0]).Region == region;
        var enclosingPosition = regrouped is { } id && result.GetOuterShells().TryGetValue(id, out var outer)
            ? result.GetRegion(id).Shells.IndexOf(outer) + 1 : 0;
        await HealingTopologyCases.CompareNumbers([retained ? 1 : 0, enclosingPosition,
            ReferenceEquals(result, result.SplitDisconnectedShells()) ? 1 : 0], reference[$"{label}-layout"], "retention and ordering");
        await Assert.That(ReferenceEquals(input, result)).IsEqualTo(name == "separate");
        await CheckGeometry(input, result, volume);
        if (name.StartsWith("cavity", StringComparison.Ordinal))
        {
            var regionWithHole = result.GetRegion(regrouped!.Value);
            await Assert.That(regionWithHole.Shells.Length).IsEqualTo(2);
            var hole = result.GetShellBounds(regionWithHole.Shells[1]);
            await Assert.That(hole.Min.X).IsEqualTo(4).Within(1e-4);
            await Assert.That(hole.Max.X).IsEqualTo(6).Within(1e-4);
        }

        var record = BrepConverter.ToRecordWithRadialUses(input);
        var output = BrepOperations.SplitDisconnectedShells(record);
        output.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(ReferenceEquals(record, output)).IsEqualTo(name == "separate");
        var portable = BrepConverter.ToKernel(output, validateTopology: true);
        await HealingTopologyCases.CompareNumbers(RepairClosedSheetRegionsTests.Describe(portable), reference[$"{label}-after"], "portable shell split");
        await Assert.That(portable.CheckTopology()).IsEmpty();
    }

    /// <summary>Splits the disconnected outputs that the native closed-sheet pass retains.</summary>
    [Test]
    [Arguments("disjoint-combined")]
    [Arguments("disjoint-reversed")]
    [Arguments("disjoint-transverse")]
    public async Task Should_finish_the_native_two_stage_shell_repair(string name)
    {
        var reference = await SolidCoreReference.ReadObservations("healing_regions", "TEDTOOLKIT_HEALING_REGIONS_REFERENCE");
        var input = RepairClosedSheetRegionsTests.MakeBody(name);
        var intermediate = input.RepairClosedSheetRegions().Body;
        var record = BrepConverter.ToRecordWithRadialUses(intermediate);
        var portable = BrepConverter.ToKernel(BrepOperations.SplitDisconnectedShells(record), validateTopology: true);
        var result = intermediate.SplitDisconnectedShells();
        var expected = reference[$"sheet-repair-{name}-shell-cleanup"];
        await HealingTopologyCases.CompareNumbers(RepairClosedSheetRegionsTests.Describe(result), expected, "native staged shell split");
        await HealingTopologyCases.CompareNumbers(RepairClosedSheetRegionsTests.Describe(portable), expected, "portable staged shell split");
        await Assert.That(portable.CheckTopology()).IsEmpty();
        await CheckGeometry(intermediate, result, 48);
        await Assert.That(result.GetMaterialCensus().SolidCount).IsEqualTo(2);
    }

    /// <summary>An attached wire contributes to connectivity and follows the face component that owns it.</summary>
    [Test]
    public async Task Should_follow_attached_wires_during_the_partition()
    {
        var (input, _) = MakeInput("exterior-sheets");
        var shell = input.GetShell(new(0));
        var points = input.Vertices.ToArray();
        var left = new BrepVertexId(Array.FindIndex(points, vertex => vertex.Point == new Point3d(1, 1, 0)));
        var right = new BrepVertexId(Array.FindIndex(points, vertex => vertex.Point == new Point3d(4, 1, 0)));
        var end = new BrepVertexId(points.Length);
        var wire = new BrepEdgeId(input.Edges.Length);

        var linked = MakeWire(left, right, points);
        await Assert.That(ReferenceEquals(linked, linked.SplitDisconnectedShells())).IsTrue();
        var ownSide = MakeWire(right, end, [.. points, new(new(7, 1, 0))]);
        var split = ownSide.SplitDisconnectedShells();
        await Assert.That(split.Shells.Length).IsEqualTo(2);
        await Assert.That(split.GetShell(new(0)).WireEdges.Length).IsEqualTo(0);
        await Assert.That(split.GetShell(new(1)).WireEdges[0]).IsEqualTo(wire);
        await Assert.That(split.CheckTopology()).IsEmpty();
        await Assert.That(() => ownSide.SplitDisconnectedShells(new(canceled: true))).Throws<OperationCanceledException>();

        Brep MakeWire(BrepVertexId start, BrepVertexId stop, BrepVertex[] vertices)
        {
            var edge = new BrepEdge(new LineSegment3d(vertices[start.Index].Point, vertices[stop.Index].Point), new(0, 1), start, stop);
            return new(vertices, [.. input.Edges, edge], input.Loops.ToArray(), input.Faces.ToArray(),
                [new(new(0), shell.Faces.ToArray(), [wire])], input.Regions.ToArray(), input.Tolerance);
        }
    }

    private static async Task CheckGeometry(Brep input, Brep result, double volume)
    {
        await Assert.That(result.CheckTopology()).IsEmpty();
        await Assert.That(result.GetVolume()).IsEqualTo(volume).Within(1e-5);
        await Assert.That(result.Vertices.SequenceEqual(input.Vertices)).IsTrue();
        await Assert.That(result.Edges.SequenceEqual(input.Edges)).IsTrue();
        await Assert.That(result.Faces.SequenceEqual(input.Faces)).IsTrue();
        for (var i = 0; i < input.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var old = input.GetRadialEdgeUses(id).ToArray();
            var actual = result.GetRadialEdgeUses(id).ToArray();
            await Assert.That(actual.Length).IsEqualTo(old.Length);
            if (old.Length != 0)
            {
                var start = Array.IndexOf(old, actual[0]);
                await Assert.That(start >= 0 && actual.SequenceEqual(old.Skip(start).Concat(old.Take(start)))).IsTrue();
            }
        }
    }

    private static (Brep Body, BrepRegionId? Regrouped) MakeInput(string name)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var geometry = name switch
        {
            "exterior-sheets" => BrepStitcher.Compose([BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1),
                BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(4, 0, 0)), 1, 1)]),
            "exterior-three" => BrepStitcher.Compose([box, box.Translate(new(5, 0, 0)), box.Translate(new(10, 0, 0))]),
            "cavity" or "cavity-first" => BrepStitcher.Compose([HealingRegionCases.CreateGeometry("nested-cavity"), box.Translate(new(20, 0, 0))]),
            _ => BrepStitcher.Compose([box, box.Translate(new(5, 0, 0))]),
        };
        if (name == "separate")
            return (geometry, null);

        var layout = geometry.Regions.ToArray().Select(region => (region.IsExterior, region.IsVoid,
            Shells: region.Shells.ToArray().Select(geometry.GetShell).ToList())).ToList();
        int? regrouped = null;
        if (name is "exterior-sheets" or "exterior-three")
        {
            var shells = layout[0].Shells;
            var joined = Concatenate(shells);
            shells.Clear();
            shells.Add(joined);
        }
        else
        {
            var material = Enumerable.Range(1, layout.Count - 1).Where(index => !layout[index].IsVoid).ToArray();
            var retain = material.MaxBy(index => layout[index].Shells.Count);
            var remove = material.Single(index => index != retain);
            var (exterior, isVoid, shells) = layout[retain];
            var outer = geometry.GetOuterShells()[new(retain)];
            var position = geometry.Regions[retain].Shells.IndexOf(outer);
            shells[position] = Concatenate([shells[position], layout[remove].Shells[0]]);
            if (name == "cavity-first")
                shells.Reverse();
            layout[retain] = (exterior, isVoid || name == "bounded-void", shells);
            layout.RemoveAt(remove);
            regrouped = retain - (remove < retain ? 1 : 0);
        }

        var shellsByRegion = new List<BrepShell>();
        var regions = new List<BrepRegion>();
        foreach (var (exterior, isVoid, items) in layout)
        {
            var start = shellsByRegion.Count;
            var owner = new BrepRegionId(regions.Count);
            foreach (var shell in items)
                shellsByRegion.Add(new(owner, shell.Faces.ToArray()));
            regions.Add(new(exterior, [.. Enumerable.Range(start, items.Count).Select(i => new BrepShellId(i))], isVoid));
        }
        var radial = Enumerable.Range(0, geometry.Edges.Length).Select(i => geometry.GetRadialEdgeUses(new(i)).ToArray()).ToArray();
        var source = new Brep(geometry.Vertices.ToArray(), geometry.Edges.ToArray(), geometry.Loops.ToArray(), geometry.Faces.ToArray(),
            shellsByRegion.ToArray(), regions.ToArray(), radial, tolerance: geometry.Tolerance).ReanchorAuthoredRadialUses(default);
        return (source, regrouped is { } index ? new(index) : null);

        static BrepShell Concatenate(IEnumerable<BrepShell> shells) => new(new(0), shells.SelectMany(shell => shell.Faces.ToArray()).ToArray());
    }
}
