using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepRecoveryTests
{
    [Test]
    [Arguments("cavity", 50UL, 1037UL)]
    [Arguments("oriented", 9012UL, 9010UL)]
    [Arguments("underlying", 9012UL, 1037UL)]
    [Arguments("skip-unknown", 9015UL, 9013UL)]
    [Arguments("unused-id", 50UL, 99UL)]
    public async Task Should_omit_selected_faces_and_preserve_shared_topology_like_solidcore(string name, ulong id, ulong face)
    {
        var native = await Native();
        var body = Reader().ReadBodyExcludingFaces(id, [face]);
        await CheckBody(body, native[name]);
        if (name == "cavity")
            await Assert.That(BrepOperations.Measure(body.Record).SurfaceArea).IsEqualTo(524).Within(1e-10);
    }

    [Test]
    [Arguments("open-as-sheets", 9017UL)]
    [Arguments("closed-as-sheets", 50UL)]
    public async Task Should_read_the_whole_shell_as_sheets_like_solidcore(string name, ulong id)
    {
        var native = await Native();
        await CheckBody(Reader().ReadBodyAsSheets(id), native[name]);
    }

    [Test]
    [Arguments("unknown-faces", 9015UL)]
    [Arguments("oriented-faces", 9012UL)]
    public async Task Should_recover_individual_faces_and_identify_the_failed_use_like_solidcore(string name, ulong id)
    {
        var native = await Native();
        var expected = native[name].Chunk(5).ToArray();
        var faces = Reader().ReadBodyFaces(id);
        await Assert.That(faces.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < faces.Length; i++)
        {
            var actual = faces[i];
            var row = expected[i];
            await Assert.That(actual.FaceId).IsEqualTo((ulong)row[0]);
            await Assert.That(actual.Record is not null).IsEqualTo(row[1] == 1);
            if (actual.Record is { } record)
            {
                record.ValidateTopology(requireMatchingTrimParameters: true);
                await Assert.That(record.Vertices.Length).IsEqualTo((int)row[2]);
                await Assert.That(record.Edges.Length).IsEqualTo((int)row[3]);
                await Assert.That(record.Faces.Length).IsEqualTo((int)row[4]);
                await Assert.That(actual.Failure).IsNull();
            }
            else
            {
                await Assert.That(StepGeometryReader.TryGetNamedFace(actual.Failure!, out var failedFace)).IsTrue();
                await Assert.That(failedFace).IsEqualTo(actual.FaceId);
            }
        }
    }

    [Test]
    public async Task Should_keep_ordinary_solid_errors_and_read_face_numbers_from_diagnostics()
    {
        var native = await Native();
        var reader = Reader();
        await Assert.That(native["ordinary-refusals"].SequenceEqual(new double[] { 1, 1 })).IsTrue();
        await Assert.That(() => reader.ReadSolid(9015)).Throws<StepGeometryException>();
        await Assert.That(() => reader.ReadSolid(9017)).Throws<StepGeometryException>();
        string[] messages = ["face #invalid; face #403", "face #18446744073709551616, face #09", "edge #8", "face #0"];
        var rows = native["diagnostics"].Chunk(2).ToArray();
        for (var i = 0; i < messages.Length; i++)
        {
            var found = StepGeometryReader.TryGetNamedFace(messages[i], out var id);
            await Assert.That(found).IsEqualTo(rows[i][0] == 1);
            await Assert.That(id).IsEqualTo((ulong)rows[i][1]);
        }
    }

    [Test]
    public async Task Should_refuse_recovery_that_removes_an_entire_shell_like_solidcore()
    {
        var native = await Native();
        var reader = Reader();
        ulong[] outer = [1037, 1058, 1073, 1085, 1097, 1106];
        ulong[] all = [.. outer, 2037, 2058, 2073, 2085, 2097, 2106];
        await Assert.That(native["omit-outer-shell"].Single()).IsEqualTo(-1);
        await Assert.That(native["omit-all-faces"].Single()).IsEqualTo(-1);
        await Assert.That(() => reader.ReadBodyExcludingFaces(50, outer)).Throws<StepGeometryException>();
        await Assert.That(() => reader.ReadBodyExcludingFaces(50, all)).Throws<StepGeometryException>();
    }

    private static async Task CheckBody(StepRecoveredBody body, double[] row)
    {
        var record = body.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsSheet).IsEqualTo(row[0] == 1);
        await Assert.That(record.Vertices.Length).IsEqualTo((int)row[1]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)row[2]);
        await Assert.That(record.Faces.Length).IsEqualTo((int)row[3]);
        await Assert.That(record.Shells.Length).IsEqualTo((int)row[4]);
        await Assert.That(record.Regions.Length).IsEqualTo((int)row[5]);
        await Assert.That(record.Regions.Count(region => region.IsVoid)).IsEqualTo((int)row[6]);
        var kernel = BrepConverter.ToKernel(record);
        var free = Enumerable.Range(0, kernel.Edges.Length).Count(i => kernel.GetRadialEdgeUses(new(i)).Length == 1);
        await Assert.That(free).IsEqualTo((int)row[7]);
        await Assert.That(body.FaceOrigins.SequenceEqual(row.Skip(8).Select(id => (ulong)id))).IsTrue();
    }

    private static StepGeometryReader Reader()
    {
        var directory = Path.Combine(AppContext.BaseDirectory, "Reference");
        var text = File.ReadAllText(Path.Combine(directory, "step_voids.stp")).ReplaceLineEndings("\n");
        var addendum = File.ReadAllText(Path.Combine(directory, "step_recovery_addendum.txt"));
        return new StepGeometryReader(StepPart21.Parse(text.Replace("ENDSEC;\nEND-ISO-10303-21;",
            addendum + "ENDSEC;\nEND-ISO-10303-21;", StringComparison.Ordinal)));
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("step_recovery", "TEDTOOLKIT_STEP_RECOVERY_REFERENCE");
}
