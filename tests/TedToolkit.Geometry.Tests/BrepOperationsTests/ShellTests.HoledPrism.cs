using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class ShellTests
{
    /// <summary>Compares source face roles, source edge multiplicities, and generated seams with the native shell history.</summary>
    [Test]
    [Arguments("shell-crossing")]
    [Arguments("shell-clear")]
    [Arguments("shell-closed-crossing")]
    [Arguments("notch-thin")]
    [Arguments("notch-crossing")]
    public async Task Should_record_the_source_topology_of_a_holed_prism_shell(string name)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("crossing_offset_loops", "TEDTOOLKIT_CROSSING_OFFSET_LOOPS_REFERENCE", name + "-input");
        var source = BrepConverter.FromSolidCoreRecord(raw);
        source = source with
        {
            Faces = [.. source.Faces.Select((face, i) => face with { MassAttribute = new MassAttributeRecord(i + 2, .1) })],
        };
        var row = observations[name];
        BrepFaceId[] opening = row[2] >= 0 ? [new((int)row[2])] : [];
        var result = BrepOperations.ShellWithHistory(source, row[1], opening);
        var history = result.History;
        history.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        await Assert.That(JsonSerializer.Serialize(result.Body)).IsEqualTo(JsonSerializer.Serialize(BrepOperations.Shell(source, row[1], opening)));

        var faces = new int[2 * source.Faces.Length];
        for (var i = 0; i < history.Faces.Length; i++)
        {
            var origin = history.Faces[i].Origins.Single();
            await Assert.That(origin.Kind is BrepHistoryFaceOriginKind.Face or BrepHistoryFaceOriginKind.Offset).IsTrue();
            faces[2 * origin.Index + (origin.Kind == BrepHistoryFaceOriginKind.Offset ? 1 : 0)]++;
            await Assert.That(result.Body.Faces[i].MassAttribute).IsEqualTo(source.Faces[origin.Index].MassAttribute);
        }
        var edges = new int[source.Edges.Length];
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        foreach (var edge in history.Edges)
        {
            var walls = edge.Faces.SelectMany(face => history.Faces[face].Origins).Select(origin => origin.Index).ToHashSet();
            foreach (var origin in edge.Origins.Cast<BrepHistoryEdgeOrigin.Edge>())
            {
                edges[origin.EdgeIndex]++;
                var sourceUses = original.GetRadialEdgeUses(new(origin.EdgeIndex)).ToArray();
                await Assert.That(sourceUses.All(use => walls.Contains(use.Face.Index))).IsTrue();
            }
        }
        int[] compared = [history.Faces.Length, history.Edges.Length, history.Faces.Count(face => face.Origins.IsEmpty),
            history.Edges.Count(edge => edge.Origins.IsEmpty), .. faces, .. edges];
        var expected = observations[$"history-{name}"].Select(value => (int)value);
        await Assert.That(compared.SequenceEqual(expected)).IsTrue();
    }
}
