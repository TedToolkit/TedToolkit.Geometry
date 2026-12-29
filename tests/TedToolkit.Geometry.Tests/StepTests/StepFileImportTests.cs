using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepFileImportTests
{
    [Test]
    public async Task Should_import_local_solid_and_sheet_bodies_in_the_pinned_order()
    {
        var actual = StepGeometryReader.ReadSolids(Exchange());
        var (names, native) = await SolidCoreReference.ReadRecord("step_file_import", "TEDTOOLKIT_STEP_FILE_IMPORT_REFERENCE", "names");
        var expected = native["bodies"].Chunk(11).ToArray();
        await Assert.That(actual.Bodies.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
        {
            var body = actual.Bodies[i];
            var row = expected[i];
            var record = body.Record;
            await Assert.That(body.FindTopologyIssues().IsEmpty).IsTrue();
            record.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That(body.EntityId).IsEqualTo((ulong)row[0]);
            await Assert.That(record.Vertices.Length).IsEqualTo((int)row[1]);
            await Assert.That(record.Edges.Length).IsEqualTo((int)row[2]);
            await Assert.That(record.Faces.Length).IsEqualTo((int)row[3]);
            await Assert.That(record.Shells.Length).IsEqualTo((int)row[4]);
            await Assert.That(record.Regions.Length).IsEqualTo((int)row[5]);
            await Assert.That(record.Regions.All(region => region.IsExterior || region.IsVoid)).IsEqualTo(row[6] == 1);
            await Assert.That(body.ToleranceMillimeters).IsEqualTo(row[7]).Within(1e-14);
            // step_file_import.rs records the file-tolerance diagnostic in column 8.
            // FileImport.cs::ReadAtFeatureTolerance starts its corresponding note this way.
            var statedTolerance = body.Notes.Any(note => note.StartsWith("The file states ", StringComparison.Ordinal));
            await Assert.That(statedTolerance).IsEqualTo(row[8] == 1);
            if (body.EntityId == 52)
                await Assert.That(body.Notes.Single()).IsEqualTo("solid turned outward: its shells faced inward");
            await Assert.That(record.Vertices.Min(vertex => vertex.Point.X)).IsEqualTo(row[9]).Within(1e-12);
            await Assert.That(record.Vertices.Max(vertex => vertex.Point.X)).IsEqualTo(row[10]).Within(1e-12);
            await Assert.That(body.Name).IsEqualTo(names[i][0].GetString());
            await Assert.That(body.ProductName).IsEqualTo(names[i][1].GetString());
        }
        var origins = actual.Bodies.SelectMany(body => body.FaceOrigins);
        await Assert.That(origins.SequenceEqual(native["face-origins"].Select(id => (ulong)id))).IsTrue();
        await Assert.That(actual.Failures.Select(failure => failure.EntityId).SequenceEqual(native["failures"].Select(id => (ulong)id))).IsTrue();
        await Assert.That(actual.Failures.All(failure => !string.IsNullOrWhiteSpace(failure.Message))).IsTrue();
    }

    [Test]
    public async Task Should_inherit_context_for_each_mixed_piece_and_keep_the_single_open_piece_name()
    {
        var actual = StepGeometryReader.ReadSolids(Exchange());
        var inch = actual.Bodies.Single(body => body.EntityId == 50);
        await Assert.That(inch.RepresentationContextId).IsEqualTo(8107UL);
        await Assert.That(BrepOperations.Measure(inch.Record).Volume).IsEqualTo(992 * Math.Pow(25.4, 3)).Within(1e-6);
        var split = actual.Bodies.Where(body => body.SourceEntityId == 63).ToArray();
        await Assert.That(split.Select(body => body.EntityId).SequenceEqual(new ulong[] { 20, 60, 61 })).IsTrue();
        await Assert.That(split.All(body => body.RepresentationContextId == 8108 && body.ProductName == "Carrier family")).IsTrue();
        var remainingOpen = actual.Bodies.Single(body => body.EntityId == 67);
        await Assert.That(remainingOpen.SourceEntityId).IsEqualTo(67UL);
        await Assert.That(remainingOpen.Name).IsEqualTo("Closed with one open shell");
        await Assert.That(remainingOpen.Record.Faces.Length).IsEqualTo(1);
        var refused = actual.Failures.Single(failure => failure.SourceEntityId == 68);
        await Assert.That(refused.EntityId).IsEqualTo(68UL);
        await Assert.That(actual.Bodies.Single(body => body.SourceEntityId == 68).EntityId).IsEqualTo(20UL);
    }

    [Test]
    public async Task Should_read_short_edges_at_the_pinned_feature_tolerance()
    {
        var actual = StepGeometryReader.ReadSolids(Exchange());
        var body = actual.Bodies.Single(body => body.EntityId == 65);
        await Assert.That(body.RepresentationContextId).IsEqualTo(8109UL);
        await Assert.That(body.ToleranceMillimeters).IsEqualTo(.00025).Within(1e-15);
        await Assert.That(body.Notes.Single()).Contains("resolve its short edges");
        await Assert.That(body.Record.Vertices.Length).IsEqualTo(16);
        var measures = BrepOperations.Measure(body.Record);
        await Assert.That(measures.SolidCount).IsEqualTo(2);
        await Assert.That(measures.Volume).IsEqualTo(9e-9).Within(1e-18);
    }

    private static StepExchange Exchange()
    {
        var directory = Path.Combine(AppContext.BaseDirectory, "Reference");
        var fixture = File.ReadAllText(Path.Combine(directory, "step_voids.stp")).ReplaceLineEndings("\n")
            .Replace("One cavity", "", StringComparison.Ordinal);
        var addendum = File.ReadAllText(Path.Combine(directory, "step_file_import_addendum.txt"));
        return StepPart21.Parse(fixture.Replace("ENDSEC;\nEND-ISO-10303-21;", addendum + "ENDSEC;\nEND-ISO-10303-21;",
            StringComparison.Ordinal));
    }
}
