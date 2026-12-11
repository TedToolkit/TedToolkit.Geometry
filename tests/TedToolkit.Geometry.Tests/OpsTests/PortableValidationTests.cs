using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PortableValidationTests
{
    /// <summary>Compares the operation's validity decision and reports defects through the managed check phases.</summary>
    [Test]
    [Arguments("box")]
    [Arguments("cylinder")]
    [Arguments("vertex-gap")]
    [Arguments("unowned-vertex")]
    public async Task Should_match_native_body_checks(string scenario)
    {
        var native = (await ReadReference())[scenario];
        var record = MakeRecord(scenario == "cylinder");
        if (scenario == "vertex-gap")
        {
            var vertex = record.Vertices[0];
            record = record with { Vertices = record.Vertices.SetItem(0, vertex with { Point = vertex.Point with { X = vertex.Point.X + .5 } }) };
        }
        if (scenario == "unowned-vertex")
            record = record with { Vertices = record.Vertices.Add(new(new(5, 5, 5), null)) };

        foreach (var level in Enum.GetValues<BrepValidationLevel>())
        {
            var index = 2 * (int)level;
            var report = BrepOperations.Check(record, level);
            await Assert.That(report.IsValid).IsEqualTo(native[index] != 0).Because($"{scenario}, {level}");
            if (scenario == "vertex-gap")
            {
                await Assert.That(report.GeometryChecked).IsTrue();
                await Assert.That(report.Findings.Any(finding => finding.Kind == BrepValidationKind.ToleranceGap)).IsTrue();
            }
            else
                await Assert.That(report.GeometryChecked).IsEqualTo(native[index + 1] != 0).Because($"{scenario}, {level}");
            if (scenario == "unowned-vertex")
                await Assert.That(report.TopologyIssues.Any(issue => issue.Entity == BrepTopologyEntity.Vertex)).IsTrue();
        }
    }

    /// <summary>Compares complete-record preflight, including invalid definitions that pass structure.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    [Arguments(8)]
    public async Task Should_match_native_preflight_before_topology_conversion(int scenario)
    {
        var native = (await ReadReference())["record-preflight"];
        var record = MakeRecord(scenario >= 4);
        var cylinder = Array.FindIndex(record.Faces.ToArray(), face => face.SurfaceLabel is CylinderSurfaceRecord);
        switch (scenario)
        {
            case 1:
                record = record with { Shells = [] };
                break;
            case 2 or 3:
                var face = record.Faces[0];
                PlanarSurfaceRecord collapsed = scenario == 2
                    ? new PlaneSurfaceRecord(default, new(1, 0, 0), new(2, 0, 0))
                    : new PlaneThroughPointsRecord(default, new(1, 0, 0), new(2, 0, 0));
                record = record with
                {
                    Faces = record.Faces.SetItem(0, FaceRecord.FromPlane(collapsed, face.ModeledDomain ?? new(0, 0, 1, 1), face.Loops)),
                };
                break;
            case 4:
                var wall = record.Faces[cylinder];
                var label = (CylinderSurfaceRecord)wall.SurfaceLabel!;
                record = record with
                {
                    Faces = record.Faces.SetItem(cylinder, wall with { SurfaceLabel = label with { Frame = label.Frame with { XAxis = new(2, 0, 0) } } }),
                };
                break;
            case 5:
                var index = Array.FindIndex(record.Edges.ToArray(), edge => edge.Curve is SplineCurveRecord { Degree: 2 });
                var edge = record.Edges[index];
                var circle = new CircleRecord(default, new(1, 0, 0), new(1, 0, 0), 2);
                record = record with { Edges = record.Edges.SetItem(index, edge with { CurveLabel = circle }) };
                break;
            case 6 or 7 or 8:
                var revolution = new PlacedRevolutionSurfaceRecord(new SegmentRecord(new(2, 0, 0), new(2, 0, 3)), default,
                    new(0, 0, scenario == 7 ? 2 : 1),
                    [1, 0, 0, 0, 0, scenario == 8 ? 0 : 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], false);
                record = record with { Faces = record.Faces.SetItem(cylinder, record.Faces[cylinder] with { SurfaceLabel = revolution }) };
                break;
        }

        var expectedStructure = native[3 * scenario] != 0;
        var expectedGeometry = native[3 * scenario + 1] != 0;
        await Assert.That(native[3 * scenario + 2] != 0).IsEqualTo(expectedGeometry);
        var structure = ReadFailure(() => record.ValidateTopology(requireMatchingTrimParameters: true));
        var validation = ReadFailure(() => BrepConverter.ValidateRecord(record));
        await Assert.That(structure is null).IsEqualTo(expectedStructure).Because(structure ?? string.Empty);
        await Assert.That(validation is null).IsEqualTo(expectedGeometry).Because(validation ?? string.Empty);
    }

    [Test]
    public async Task Should_check_valid_box_selections_at_every_level()
    {
        // Replays solidcore-ops/src/tests.rs::a_local_check_passes_where_the_body_does.
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var record = BrepConverter.ToRecordWithRadialUses(box);
        (BrepFaceId[] Faces, BrepEdgeId[] Edges)[] selections =
        [
            ([new(0)], []),
            ([new(1), new(2)], [new(0), new(3)]),
            (Enumerable.Range(0, record.Faces.Length).Select(i => new BrepFaceId(i)).ToArray(),
                Enumerable.Range(0, record.Edges.Length).Select(i => new BrepEdgeId(i)).ToArray()),
        ];
        foreach (var level in Enum.GetValues<BrepValidationLevel>())
        foreach (var (faces, edges) in selections)
        {
            var report = BrepOperations.CheckLocal(record, faces, edges, level);
            await Assert.That(report.IsValid && report.GeometryChecked).IsTrue();
            await Assert.That(report.Findings.Count).IsEqualTo(0);
            await Assert.That(report.TopologyIssues.Count).IsEqualTo(0);
            await Assert.That(report.ToleranceGaps is { Passes: true }).IsTrue();
        }
    }

    [Test]
    public async Task Should_measure_moved_edge_gaps_only_when_that_edge_is_selected()
    {
        // Replays solidcore-ops/src/tests.rs::a_local_check_tests_the_gaps_of_the_edges_it_is_given.
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        var moved = new BrepEdgeId(0);
        var entity = record.Edges[moved.Index];
        var carrier = entity.Curve is SegmentRecord line ? line : throw new InvalidOperationException("The stock has straight edges.");
        var damaged = record with
        {
            Edges = record.Edges.SetItem(moved.Index, entity with
            {
                Curve = new SegmentRecord(Shift(carrier.Start), Shift(carrier.End)),
                CurveLabel = null,
                NativeCarrier = null,
            }),
        };
        damaged.ValidateTopology(requireMatchingTrimParameters: true);
        var snapshot = JsonSerializer.Serialize(damaged);
        var movedEdge = stock.GetEdge(moved);
        var owners = stock.GetRadialEdgeUses(moved).ToArray().Select(use => use.Face).ToHashSet();
        var away = Enumerable.Range(1, record.Edges.Length - 1).Select(i => new BrepEdgeId(i)).First(IsRemote);
        await Assert.That(BrepOperations.Check(damaged).IsValid).IsFalse();

        var checkedMoved = BrepOperations.CheckLocal(damaged, [], [moved]);
        await Assert.That(checkedMoved.GeometryChecked).IsTrue();
        await Assert.That(checkedMoved.IsValid).IsFalse();
        var gaps = RequiredGaps(checkedMoved);
        var kinds = gaps.Issues.ToArray().Select(issue => issue.Kind).ToHashSet();
        await Assert.That(kinds.SetEquals([BrepToleranceGapKind.StartVertexEdge, BrepToleranceGapKind.EndVertexEdge,
            BrepToleranceGapKind.EdgeFace])).IsTrue();
        foreach (var gap in gaps.Issues.ToArray())
        {
            var use = gap.Occurrence;
            var loop = stock.GetLoop(stock.GetFace(use.Face).Loops[use.LoopIndex]);
            await Assert.That(loop.GetTrim(use.TrimIndex).Edge).IsEqualTo((BrepEdgeId?)moved);
        }

        var repeated = BrepOperations.CheckLocal(damaged, [], [moved, moved]);
        await Assert.That(repeated.Findings.SequenceEqual(checkedMoved.Findings)).IsTrue();
        await Assert.That(RequiredGaps(repeated).Issues.SequenceEqual(gaps.Issues)).IsTrue();

        var remote = BrepOperations.CheckLocal(damaged, [], [away]);
        await Assert.That(remote.IsValid && RequiredGaps(remote).Passes).IsTrue();
        var face = owners.OrderBy(id => id.Index).First();
        var faceOnly = BrepOperations.CheckLocal(damaged, [face, face], []);
        await Assert.That(faceOnly.IsValid).IsFalse();
        await Assert.That(faceOnly.Findings.Any(finding => finding.Kind == BrepValidationKind.LoopClosure)).IsTrue();
        await Assert.That(faceOnly.Findings.SequenceEqual(BrepOperations.CheckLocal(damaged, [face], []).Findings)).IsTrue();
        await Assert.That(RequiredGaps(faceOnly).Issues.Length).IsEqualTo(0);
        await Assert.That(JsonSerializer.Serialize(damaged)).IsEqualTo(snapshot);

        bool IsRemote(BrepEdgeId id)
        {
            var edge = stock.GetEdge(id);
            return edge.StartVertex != movedEdge.StartVertex && edge.StartVertex != movedEdge.EndVertex &&
                edge.EndVertex != movedEdge.StartVertex && edge.EndVertex != movedEdge.EndVertex &&
                stock.GetRadialEdgeUses(id).ToArray().All(use => !owners.Contains(use.Face));
        }

        static Coordinate3 Shift(Coordinate3 point) => new(point.X + .01, point.Y + .01, point.Z + .01);
    }

    [Test]
    public async Task Should_pass_an_empty_local_selection_and_reject_invalid_ids()
    {
        var stock = MakeRecord(cylinder: false);
        var unowned = stock with { Vertices = stock.Vertices.Add(new(new(5, 5, 5), null)) };
        await Assert.That(BrepOperations.Check(unowned).IsValid).IsFalse();
        var empty = BrepOperations.CheckLocal(unowned, [], [], BrepValidationLevel.Full);
        await Assert.That(empty.IsValid && empty.GeometryChecked && RequiredGaps(empty).Passes).IsTrue();
        await Assert.That(empty.Findings.Count + empty.TopologyIssues.Count + empty.VertexToleranceIssues.Count).IsEqualTo(0);
        await Assert.That(() => BrepOperations.CheckLocal(stock, [new(0), new(stock.Faces.Length)], [new(0)]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CheckLocal(stock, [new(0)], [new(0), new(-1)]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CheckLocal(stock, [], [new(stock.Edges.Length)]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CheckLocal(stock, [], [], (BrepValidationLevel)100))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CheckLocal(stock, [], [], cancellationToken: new CancellationToken(canceled: true)))
            .Throws<OperationCanceledException>();
    }

    private static BrepToleranceGapReport RequiredGaps(BrepValidationReport report) =>
        report.ToleranceGaps ?? throw new InvalidOperationException("The local tolerance pass must report its measurements.");

    private static BrepRecord MakeRecord(bool cylinder) => BrepConverter.ToRecord(cylinder
        ? BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3)
        : BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("portable_validation", "TEDTOOLKIT_PORTABLE_VALIDATION_REFERENCE");

    private static string? ReadFailure(Action check)
    {
        try
        {
            check();
            return null;
        }
        catch (ArgumentException error)
        {
            return error.Message;
        }
    }
}
