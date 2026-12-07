using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SeparatedShellUnionTests
{
    [Test]
    public async Task Should_use_the_shell_boxes_when_the_operand_boxes_overlap()
    {
        var inputA = Pair(0, 6);
        var inputB = Pair(3, 9);
        var a = RecordWithReversedShellFaceOrder(inputA);
        var b = RecordWithReversedShellFaceOrder(inputB);
        a.ValidateTopology(requireMatchingTrimParameters: true);
        b.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(a.Edges[0].Uses!.Value[0].Face).IsNotEqualTo(inputA.GetRadialEdgeUses(new(0))[0].Face.Index);
        await Assert.That(b.Edges[0].Uses!.Value[0].Face).IsNotEqualTo(inputB.GetRadialEdgeUses(new(0))[0].Face.Index);
        var first = BrepConverter.ToKernel(a, validateTopology: true);
        var second = BrepConverter.ToKernel(b, validateTopology: true);
        var aBounds = first.GetBounds();
        var bBounds = second.GetBounds();
        await Assert.That(aBounds.Min.X < bBounds.Min.X && bBounds.Min.X < aBounds.Max.X && aBounds.Max.X < bBounds.Max.X).IsTrue();
        var sourceA = JsonSerializer.Serialize(a);
        var sourceB = JsonSerializer.Serialize(b);

        var fast = Brep.TryUnionSeparatedShells(first, second, first.Tolerance, CancellationToken.None);
        await Assert.That(fast).IsNotNull();
        var record = BrepOperations.Boolean(a, b, BrepBooleanOperation.Union);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var united = BrepConverter.ToKernel(record, validateTopology: true);
        var retained = BrepConverter.ToRecordWithRadialUses(BrepStitcher.Gather([first, second]));

        // Analytic four-cube extension of the pinned side-by-side topology and measures witness.
        await Assert.That((united.Faces.Length, united.Edges.Length, united.Vertices.Length)).IsEqualTo((24, 48, 32));
        await Assert.That(united.GetMaterialCensus()).IsEqualTo((4, 0));
        await Assert.That(united.GetVolume()).IsEqualTo(4d).Within(1e-9);
        await Assert.That(united.GetSurfaceArea()).IsEqualTo(24d).Within(1e-9);
        await Assert.That(united.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(JsonSerializer.Serialize(retained));
        await Assert.That(JsonSerializer.Serialize(a)).IsEqualTo(sourceA);
        await Assert.That(JsonSerializer.Serialize(b)).IsEqualTo(sourceB);
    }

    [Test]
    [Arguments(1e-3, true)]
    [Arguments(7e-5, true)]
    [Arguments(5e-5, false)]
    [Arguments(4e-5, false)]
    [Arguments(0d, false)]
    public async Task Should_admit_separation_only_past_the_pinned_tolerance_margin(double gap, bool apart)
    {
        var first = Pair(0, 6);
        var second = Pair(1 + gap, 9);

        var fast = Brep.TryUnionSeparatedShells(first, second, first.Tolerance, CancellationToken.None);

        await Assert.That(fast is not null).IsEqualTo(apart);
    }

    [Test]
    public async Task Should_leave_an_overlapping_shell_pair_with_the_regular_union()
    {
        var first = Pair(0, 6);
        var second = Pair(.5, 9);
        await Assert.That(Brep.TryUnionSeparatedShells(first, second, first.Tolerance, CancellationToken.None)).IsNull();

        var record = BrepOperations.Boolean(BrepConverter.ToRecord(first), BrepConverter.ToRecord(second), BrepBooleanOperation.Union);
        var united = BrepConverter.ToKernel(record, validateTopology: true);

        await Assert.That(united.GetMaterialCensus()).IsEqualTo((3, 0));
        await Assert.That(united.GetVolume()).IsEqualTo(3.5d).Within(1e-8);
    }

    [Test]
    public async Task Should_refuse_a_shell_whose_face_components_share_only_one_vertex()
    {
        var first = WithVertexConnectedCoincidentCubes();
        var second = Pair(3, 9);
        var faces = first.GetShell(first.GetRegion(new(1)).Shells[0]).Faces.ToArray();
        var leftEdges = faces[..6].SelectMany(face => first.GetFaceEdgeIds(face.Face)).ToHashSet();
        var rightEdges = faces[6..].SelectMany(face => first.GetFaceEdgeIds(face.Face)).ToHashSet();
        var leftVertices = ReadVertices(leftEdges);
        var rightVertices = ReadVertices(rightEdges);

        await Assert.That(first.CheckTopology()).IsEmpty();
        await Assert.That(first.IsManifoldSolid).IsTrue();
        await Assert.That(leftEdges.Overlaps(rightEdges)).IsFalse();
        await Assert.That(leftVertices.Intersect(rightVertices).Single()).IsEqualTo(new BrepVertexId(0));
        await Assert.That(Brep.TryUnionSeparatedShells(first, second, first.Tolerance, CancellationToken.None)).IsNull();

        HashSet<BrepVertexId> ReadVertices(IEnumerable<BrepEdgeId> ids) => ids.SelectMany(id =>
        {
            var edge = first.GetEdge(id);
            return new[] { edge.StartVertex!.Value, edge.EndVertex!.Value };
        }).ToHashSet();
    }

    [Test]
    public async Task Should_defer_to_the_regular_route_at_a_different_tolerance_or_unsupported_support()
    {
        var first = Pair(0, 6);
        var second = Pair(3, 9);
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(3, .5, 0)), .25, 1);

        await Assert.That(Brep.TryUnionSeparatedShells(first, second, 2 * first.Tolerance, CancellationToken.None)).IsNull();
        await Assert.That(Brep.TryUnionSeparatedShells(first, second.WithTolerance(2 * second.Tolerance), first.Tolerance,
            CancellationToken.None)).IsNull();
        await Assert.That(Brep.TryUnionSeparatedShells(first, BrepStitcher.Gather([cylinder, Box(9)]), first.Tolerance,
            CancellationToken.None)).IsNull();
    }

    private static Brep Pair(double a, double b) => BrepStitcher.Gather([Box(a), Box(b)]);

    private static Brep Box(double x) => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, 0, 0)), 1, 1, 1);

    private static Brep WithVertexConnectedCoincidentCubes()
    {
        var first = Box(0);
        var source = BrepStitcher.Gather([first, Box(0), Box(6)]);
        var shared = first.Vertices.Length;
        var vertices = source.Vertices.ToArray().Where((_, i) => i != shared).ToArray();
        var edges = source.Edges.ToArray().Select(edge => edge with
        {
            StartVertex = Remap(edge.StartVertex!.Value),
            EndVertex = Remap(edge.EndVertex!.Value),
        }).ToArray();
        var exterior = source.GetRegion(new(0)).Shells;
        var materialA = source.GetShell(source.GetRegion(new(1)).Shells[0]).Faces;
        var materialB = source.GetShell(source.GetRegion(new(2)).Shells[0]).Faces;
        var materialC = source.GetShell(source.GetRegion(new(3)).Shells[0]).Faces;
        BrepShell[] shells =
        [
            new(new(0), [.. source.GetShell(exterior[0]).Faces, .. source.GetShell(exterior[1]).Faces]),
            new(new(1), [.. materialA, .. materialB]),
            new(new(0), source.GetShell(exterior[2]).Faces.ToArray()),
            new(new(2), materialC.ToArray()),
        ];
        BrepRegion[] regions = [new(true, [new(0), new(2)]), new(false, [new(1)]), new(false, [new(3)])];
        return new(vertices, edges, source.Loops.ToArray(), source.Faces.ToArray(), shells, regions);

        BrepVertexId Remap(BrepVertexId id) => new(id.Index == shared ? 0 : id.Index > shared ? id.Index - 1 : id.Index);
    }

    private static BrepRecord RecordWithReversedShellFaceOrder(Brep source)
    {
        // Two-use edges have a unique radial sequence for their primary. Change the shell walk that selects it.
        var shells = Array.ConvertAll(source.Shells.ToArray(), shell => new BrepShell(shell.Region,
            shell.Faces.ToArray().Reverse().ToArray(), shell.WireEdges.ToArray(), shell.Vertex));
        var reordered = new Brep(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(), source.Faces.ToArray(),
            shells, source.Regions.ToArray(), source.Tolerance);
        return BrepConverter.ToRecordWithRadialUses(reordered);
    }
}
