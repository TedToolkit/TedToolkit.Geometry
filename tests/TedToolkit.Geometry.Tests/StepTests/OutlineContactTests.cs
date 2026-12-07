using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class OutlineContactTests
{
    /// <summary>Compares the origin of each join warning with the native loop assembly.</summary>
    [Test]
    [Arguments(364, "note-joined")]
    [Arguments(374, "note-left")]
    [Arguments(384, "note-chain")]
    public async Task Should_report_joined_and_unjoined_step_bounds(int item, string key)
    {
        var native = (await ReadNative())[key];
        var imported = new StepGeometryReader(ReadExchange()).ReadBodyAsSheets((ulong)item);
        var joins = imported.Notes.Where(n => n.Contains("touching loops joined", StringComparison.Ordinal)).ToArray();
        var unresolved = imported.Notes.Where(n => n.Contains("its loops touch at", StringComparison.Ordinal)).ToArray();
        await Assert.That(joins.Length).IsEqualTo(native[0] > 0 ? 1 : 0);
        await Assert.That(unresolved.Length).IsEqualTo(native[1] >= 0 ? 1 : 0);
        if (native[0] > 0)
            await Assert.That(joins[0]).StartsWith(FormattableString.Invariant($"{native[0]:R} touching loops joined"));
        if (native[1] >= 0)
        {
            await Assert.That(StepGeometryReader.TryGetNamedFace(unresolved[0], out var face)).IsTrue();
            await Assert.That(face).IsEqualTo((ulong)native[1]);
            await Assert.That(imported.FaceOrigins.Contains(face)).IsTrue();
            await Assert.That(unresolved[0]).Contains(FormattableString.Invariant($"({native[2]:R}, {native[3]:R}, {native[4]:R}) mm"));
        }
    }

    /// <summary>Checks that the graph retains exact walk positions and sorts the ambiguous model vertex indices.</summary>
    [Test]
    [Arguments("loop-chain")]
    [Arguments("loop-cycle")]
    [Arguments("loop-wrong-side")]
    [Arguments("loop-period-apart")]
    [Arguments("loop-mixed")]
    public async Task Should_match_the_native_walks_and_refused_loop_vertices(string key)
    {
        var row = (await ReadNative())[key];
        int?[][] starts = key switch
        {
            "loop-chain" => [[1, 2, 3], [2, 5, 6], [6, 9]],
            "loop-cycle" => [[8, 4, 2, 1], [4, 9, 2]],
            "loop-wrong-side" => [[1, 2, 3], [2, 5], [5, 6]],
            "loop-period-apart" => [[1, 2, 3], [2, 5]],
            "loop-mixed" => [[1, 2, 3, 4], [2, 9, 4], [20, 21], [21, 22]],
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var sound = starts.Select((_, i) => key != "loop-wrong-side" || i != 2).ToArray();
        var plan = TouchingStepLoops.Plan(starts, 0, sound, (_, _) => key != "loop-period-apart");
        var cursor = 0;
        await Assert.That(plan.Walks.Count).IsEqualTo(ReadInt());
        foreach (var walk in plan.Walks)
        {
            await Assert.That(walk.RetainedLoop).IsEqualTo(ReadInt());
            await Assert.That(walk.Trims.Length).IsEqualTo(ReadInt());
            foreach (var position in walk.Trims)
                await Assert.That(position).IsEqualTo(new StepLoopPosition(ReadInt(), ReadInt()));
        }
        var count = ReadInt();
        await Assert.That(plan.UnjoinedVertices.SequenceEqual(row.AsSpan(cursor, count).ToArray().Select(v => (int)v))).IsTrue();
        await Assert.That(cursor + count).IsEqualTo(row.Length);

        int ReadInt() => (int)row[cursor++];
    }

    /// <summary>Compares outline witnesses on authored loops, seam uses, and in-range vertex projections.</summary>
    [Test]
    [Arguments("outline-pinch", BrepOutlineTouchKind.RepeatedVertex)]
    [Arguments("outline-vertex", BrepOutlineTouchKind.SharedVertex)]
    [Arguments("outline-seam", null)]
    [Arguments("outline-edge", BrepOutlineTouchKind.VertexOnEdge)]
    [Arguments("outline-edge-miss", null)]
    public async Task Should_find_the_same_first_outline_contact_as_native(string key, BrepOutlineTouchKind? kind)
    {
        var evidence = await ReadNative();
        var native = evidence[key];
        var record = key switch
        {
            "outline-pinch" => new StepGeometryReader(ReadExchange()).ReadSolid(364),
            "outline-vertex" => new StepGeometryReader(ReadExchange()).ReadShell(374),
            "outline-seam" => BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5)),
            "outline-edge" => SeparatedSheet(.09375),
            "outline-edge-miss" => SeparatedSheet(.25),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var body = BrepConverter.ToKernel(record);
        if (evidence.TryGetValue($"{key}-reach", out var reach))
        {
            var vertex = new BrepVertexId(4);
            var edge = new BrepEdgeId(0);
            var source = body.GetVertex(vertex);
            var target = body.GetEdge(edge);
            var closest = body.ClosestPointOnEdge(edge, source.Point, target.Tolerance)!.Value;
            await Assert.That(body.IsVertexOnEdge(vertex, edge)).IsEqualTo(reach[0] == 1);
            await Assert.That(closest.Distance).IsEqualTo(reach[1]).Within(1e-13);
            await Assert.That(source.Tolerance).IsEqualTo(reach[2]);
            await Assert.That(target.Tolerance).IsEqualTo(reach[3]);
        }
        var hit = body.FindOutlineTouch();
        await Assert.That(BrepOperations.FindOutlineTouch(record)).IsEqualTo(hit);
        await Assert.That(hit.HasValue).IsEqualTo(native[0] == 1);
        await Assert.That(hit?.Kind).IsEqualTo(kind);
        if (hit is not { } contact)
            return;

        await Assert.That(contact.Point).IsEqualTo(new Point3d(native[1], native[2], native[3]));
        await Assert.That(contact.Point).IsEqualTo(body.GetVertex(contact.Vertex).Point);
        await Assert.That(body.GetFace(contact.Face).Loops.Contains(contact.Loop)).IsTrue();
        await Assert.That(contact.OtherLoop.HasValue).IsEqualTo(kind != BrepOutlineTouchKind.RepeatedVertex);
        if (kind == BrepOutlineTouchKind.VertexOnEdge)
        {
            await Assert.That(contact.OtherEdge).IsEqualTo((BrepEdgeId?)new BrepEdgeId(0));
            await Assert.That(body.IsVertexOnEdge(contact.Vertex, contact.OtherEdge!.Value)).IsTrue();
        }
    }

    private static BrepRecord SeparatedSheet(double gap)
    {
        Coordinate3[] positions = [default, new(10, 0, 0), new(10, 8, 0), new(0, 8, 0), new(3, gap, 0), new(2, 2, 0), new(4, 2, 0)];
        int[] next = [1, 2, 3, 0, 5, 6, 4];
        var vertices = positions.Select((p, i) => new VertexRecord(p, null) { Tolerance = i == 4 ? .0625 : 1e-7 }).ToArray();
        var edges = positions.Select((p, i) => new EdgeRecord(new SegmentRecord(p, positions[next[i]]), 0, 1, i, next[i], false, null)
            { Tolerance = i == 0 ? .0625 : 1e-7 }).ToArray();
        var trims = edges.Select((edge, i) => new TrimRecord(i, null, false, edge.Curve)).ToArray();
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [new([.. trims[..4]]), new([.. trims[4..]])],
            [FaceRecord.FromPlane(plane, new(0, 0, 10, 8), [0, 1])], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }

    private static StepExchange ReadExchange() => StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_faceted.stp")));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("outline_contact", "TEDTOOLKIT_OUTLINE_CONTACT_REFERENCE");
}
