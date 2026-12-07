using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepUnlistedBodyTests
{
    [Test]
    public async Task Should_discover_unlisted_topology_in_solid_shell_and_face_order_like_solidcore()
    {
        var exchange = Exchange();
        var expected = (await Native())["roots"];
        var actual = StepGeometryReader.GetUnlistedBodyIds(exchange);
        await Assert.That(actual.SequenceEqual(expected.Select(id => (ulong)id))).IsTrue();
        await Assert.That(actual.Contains(50UL)).IsFalse();
        await Assert.That(actual.Contains(9004UL)).IsFalse();
        await Assert.That(actual.Contains(9008UL)).IsFalse();
        await Assert.That(actual.Contains(9005UL)).IsTrue();
        await Assert.That(actual.Contains(9006UL)).IsTrue();
    }

    [Test]
    [Arguments(63UL)]
    [Arguments(9005UL)]
    [Arguments(9006UL)]
    public async Task Should_read_standalone_shells_and_faces_at_the_pinned_topology_counts(ulong id)
    {
        var expected = (await Native())["bodies"].Chunk(5).Where(row => (ulong)row[0] == id).ToArray();
        var reader = new StepGeometryReader(Exchange());
        var actual = reader.ReadBody(id);
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
        {
            var record = actual[i];
            record.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That(record.Vertices.Length).IsEqualTo((int)expected[i][1]);
            await Assert.That(record.Edges.Length).IsEqualTo((int)expected[i][2]);
            await Assert.That(record.Faces.Length).IsEqualTo((int)expected[i][3]);
            await Assert.That(record.Shells.Length).IsEqualTo((int)expected[i][4]);
            var measures = BrepOperations.Measure(record);
            await Assert.That(measures.SurfaceArea).IsGreaterThan(0);
        }
    }

    private static StepExchange Exchange()
    {
        var directory = Path.Combine(AppContext.BaseDirectory, "Reference");
        var fixture = File.ReadAllText(Path.Combine(directory, "step_voids.stp")).ReplaceLineEndings("\n");
        var addendum = File.ReadAllText(Path.Combine(directory, "step_unlisted_addendum.txt"));
        return StepPart21.Parse(fixture.Replace("ENDSEC;\nEND-ISO-10303-21;", addendum + "ENDSEC;\nEND-ISO-10303-21;",
            StringComparison.Ordinal));
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("step_unlisted", "TEDTOOLKIT_STEP_UNLISTED_REFERENCE");
}
