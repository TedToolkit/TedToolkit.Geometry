using TedToolkit.Geometry.Record;
using Change = TedToolkit.Geometry.Record.BrepHistoryChange;
using FaceOrigin = TedToolkit.Geometry.Record.BrepHistoryFaceOrigin;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class BrepHistoryTests
{
    private const string Fixture = "native_binary_brep";
    private const string Reference = "TEDTOOLKIT_NATIVE_BINARY_BREP_REFERENCE";

    [Test]
    public async Task Should_trace_split_merged_offset_and_meeting_origins_through_an_operand()
    {
        var (outer, inner) = BuildComposition();
        var saved = Observe(outer);
        var result = outer.SubstituteOperand(1, inner);
        result.ValidateCounts(new(6, 3), [new(3, 1), new(4, 4), new(5, 8), new(6, 1)]);
        await Compare("substitute", result);
        await Assert.That(saved.SequenceEqual(Observe(outer))).IsTrue();
    }

    [Test]
    public async Task Should_coalesce_renumbered_operands_and_compose_through_shared_inputs()
    {
        var a = FaceOrigin.Face(0, 1);
        var b = FaceOrigin.Face(1, 1);
        var outer = new BrepHistory(2, [Face(Change.Merged, b, a)],
            [Edge([0], new BrepHistoryEdgeOrigin.Meeting(new([b, a, b]), new([b])), Source(1, 0), Source(0, 0))]);
        var old = new BrepHistory(1, [Face(Change.Kept, a), Face(Change.Kept, a)], [Edge([0], Source(0, 2))]);
        await Compare("renumber", outer.RenumberOperands([0, 0], 1));
        await Compare("compose", outer.Compose([old, old]));

        var sketch = new BrepHistory(0, [Face(Change.Generated, FaceOrigin.Profile(8))], []);
        var later = new BrepHistory(3, [Face(Change.Kept, FaceOrigin.Face(1, 0)), Face(Change.Modified, FaceOrigin.Face(2, 2))],
            [Edge([0, 1], Source(2, 3))]);
        await Compare("profile", later.SubstituteOperand(1, sketch).RenumberOperands([null, 0], 1));

        var shared = new BrepHistory(1, [Face(Change.Kept, a), Face(Change.Modified, a), Face(Change.Generated, a),
            Face(Change.Kept, FaceOrigin.Face(0, 2))], []);
        await Compare("shared", shared.MarkSharedSplits());
        var generated = new BrepHistory(1, [Face(Change.Kept, FaceOrigin.Face(0, 0))], []).Compose([sketch]);
        await Assert.That(generated.OperandCount).IsEqualTo(0);
        await Assert.That(generated.Faces.Single().Change).IsEqualTo(Change.Generated);
    }

    [Test]
    public async Task Should_refuse_unrepresentable_lineage_without_mutating_the_source()
    {
        var (outer, inner) = BuildComposition();
        var empty = new BrepHistory(0, [Face(Change.Generated)], [Edge([])]);
        var offset = new BrepHistory(1, [Face(Change.Generated, FaceOrigin.Offset(0, 0))], []);
        var blend = new BrepHistory(1, [Face(Change.Generated, FaceOrigin.Edge(0, 0))], []);
        var meeting = new BrepHistory(1, [], [Edge([], Meet(FaceOrigin.Face(0, 0), FaceOrigin.Cap(true)))]);
        var invalid = new BrepHistory(1, [Face(Change.Kept, FaceOrigin.Face(0, 8))], []);
        var row = Observe(offset);
        var flags = new[]
        {
            Refuses<ArgumentOutOfRangeException>(() => outer.SubstituteOperand(3, inner)),
            Refuses<InvalidOperationException>(() => offset.SubstituteOperand(0, empty)),
            row.SequenceEqual(Observe(offset)) ? 1d : 0d,
            Refuses<InvalidOperationException>(() => blend.SubstituteOperand(0, empty)),
            Refuses<InvalidOperationException>(() => meeting.SubstituteOperand(0, empty)),
            Refuses<InvalidOperationException>(() => invalid.SubstituteOperand(0, empty)),
            Refuses<ArgumentException>(() => invalid.ValidateCounts(new(1, 0), [new(2, 0)])),
            Refuses<InvalidOperationException>(() => invalid.RenumberOperands([null], 0)),
            Refuses<ArgumentException>(() => invalid.RenumberOperands([1], 1)),
        };
        var observations = await SolidCoreReference.ReadObservations(Fixture, Reference);
        await Assert.That(flags.SequenceEqual(observations["exact-history-refusals"])).IsTrue();
        await Assert.That(() => outer.Compose([inner, inner, empty])).Throws<ArgumentException>();
        await Assert.That(() => new BrepHistorySide([])).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_exchange_typed_history_without_altering_native_geometry_or_other_metadata()
    {
        var (value, _) = await SolidCoreReference.ReadRecord(Fixture, Reference, "box-wire");
        var file = SolidCoreNativeBrepFile.Decode(System.Convert.FromHexString(value.GetString()!));
        var history = file.ReadHistory()!;
        history.ValidateCounts(new(6, 12), [new(6, 12), new(0, 0)]);
        await Assert.That(history.Faces[0].Origins.Single()).IsEqualTo(FaceOrigin.Face(0, 0));
        var meeting = (BrepHistoryEdgeOrigin.Meeting)history.Edges[0].Origins.Single();
        await Assert.That(meeting.First.Origins.Single()).IsEqualTo(FaceOrigin.Profile(0));
        await Assert.That(meeting.Second.Origins.Single()).IsEqualTo(FaceOrigin.Cap(true));

        var changed = history.RenumberOperands([0, null], 1);
        var written = file.WithHistory(changed);
        var restored = SolidCoreNativeBrepFile.Decode(written.Encode());
        await Assert.That(Observe(restored.ReadHistory()!).SequenceEqual(Observe(changed))).IsTrue();
        await Assert.That(restored.Solid.GetRawText()).IsEqualTo(file.Solid.GetRawText());
        await Assert.That(restored.Metadata.GetProperty("paint").GetRawText()).IsEqualTo(file.Metadata.GetProperty("paint").GetRawText());
        await Assert.That(restored.MeasuredSize).IsEqualTo(file.MeasuredSize);
        await Assert.That(file.ReadHistory()!.OperandCount).IsEqualTo(2);
        await Assert.That(restored.WithHistory(null).ReadHistory()).IsNull();
        await Assert.That(() => file.WithHistory(new(0, [], []))).Throws<InvalidDataException>();
    }

    private static (BrepHistory Outer, BrepHistory Inner) BuildComposition()
    {
        var inner = new BrepHistory(2, [Face(Change.Kept, FaceOrigin.Face(0, 3)), Face(Change.Merged, FaceOrigin.Face(0, 1), FaceOrigin.Face(1, 4))],
            [Edge([0], Source(1, 7)), Edge([0, 1], Source(1, 7), Meet(FaceOrigin.Face(1, 4), FaceOrigin.Face(0, 1)))]);
        var outer = new BrepHistory(3, [Face(Change.Kept, FaceOrigin.Face(1, 0)), Face(Change.Modified, FaceOrigin.Face(1, 0)),
            Face(Change.Kept, FaceOrigin.Face(1, 1)), Face(Change.Generated, FaceOrigin.Offset(1, 0), FaceOrigin.Edge(1, 0)),
            Face(Change.Kept, FaceOrigin.Face(2, 5)), Face(Change.Generated, FaceOrigin.Cap(true), FaceOrigin.Profile(1))],
            [Edge([0, 2], Source(1, 1), Source(0, 0)),
             Edge([2, 4], Meet(FaceOrigin.Face(1, 1), FaceOrigin.Face(0, 2)), Meet(FaceOrigin.Face(0, 2), FaceOrigin.Face(1, 1))), Edge([5])]);
        return (outer, inner);
    }

    private static BrepFaceHistory Face(Change change, params FaceOrigin[] origins) => new([..origins], change);
    private static BrepEdgeHistory Edge(int[] faces, params BrepHistoryEdgeOrigin[] origins) => new([..faces], [..origins]);
    private static BrepHistoryEdgeOrigin Source(int operand, int edge) => new BrepHistoryEdgeOrigin.Edge(operand, edge);
    private static BrepHistoryEdgeOrigin Meet(FaceOrigin first, FaceOrigin second) => new BrepHistoryEdgeOrigin.Meeting(new([first]), new([second]));

    private static double Refuses<T>(Action action) where T : Exception
    {
        try { action(); }
        catch (T) { return 1; }
        return 0;
    }

    private static async Task Compare(string key, BrepHistory history)
    {
        var observations = await SolidCoreReference.ReadObservations(Fixture, Reference);
        var actual = Observe(history);
        var expected = observations[$"exact-history-{key}"];
        await Assert.That(actual.SequenceEqual(expected)).IsTrue()
            .Because($"expected [{string.Join(", ", expected)}], observed [{string.Join(", ", actual)}]");
    }

    private static double[] Observe(BrepHistory history)
    {
        var row = new List<double> { history.OperandCount, history.Faces.Length, history.Edges.Length };
        foreach (var face in history.Faces)
        {
            row.Add((int)face.Change);
            AddFaceOrigins(face.Origins);
        }
        foreach (var edge in history.Edges)
        {
            row.Add(edge.Faces.Length);
            row.AddRange(edge.Faces.Select(face => (double)face));
            row.Add(edge.Origins.Length);
            foreach (var origin in edge.Origins)
            {
                if (origin is BrepHistoryEdgeOrigin.Edge source)
                    row.AddRange([0, source.OperandIndex, source.EdgeIndex]);
                else if (origin is BrepHistoryEdgeOrigin.Meeting meeting)
                {
                    row.Add(1);
                    AddFaceOrigins(meeting.First.Origins);
                    AddFaceOrigins(meeting.Second.Origins);
                }
            }
        }
        return [..row];

        void AddFaceOrigins(System.Collections.Immutable.ImmutableArray<FaceOrigin> origins)
        {
            row.Add(origins.Length);
            foreach (var origin in origins)
                row.AddRange([(int)origin.Kind, origin.OperandIndex ?? -1, origin.Index]);
        }
    }
}
