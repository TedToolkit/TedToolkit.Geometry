using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepMappedTopologyTests
{
    [Test]
    [Arguments("sheet")]
    [Arguments("vertex-loop")]
    [Arguments("missing-face")]
    [Arguments("missing-loop-edge")]
    [Arguments("missing-loop-vertex")]
    [Arguments("missing-endpoint")]
    [Arguments("no-shells")]
    [Arguments("combined")]
    public async Task Should_match_solidcore_mapped_body_diagnostics(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("step_mapped_topology", "TEDTOOLKIT_STEP_MAPPED_TOPOLOGY_REFERENCE");
        var native = observations[name];
        var body = ReadSheet();
        var record = body.Record;
        if (name is "missing-face" or "combined")
            record = record with { Shells = record.Shells.SetItem(0, record.Shells[0] with { Faces = [.. record.Shells[0].Faces, new(99, false)] }) };
        if (name is "missing-loop-edge" or "combined")
            record = AddLoop(record, new([record.Loops[0].Trims[0] with { Edge = 98 }]));
        if (name is "vertex-loop" or "missing-loop-vertex" or "combined")
            record = AddLoop(record, new([]) { Vertex = name == "vertex-loop" ? 0 : 97 });
        if (name is "missing-endpoint" or "combined")
            record = record with { Edges = record.Edges.SetItem(0, record.Edges[0] with { StartVertex = 96, EndVertex = 95 }) };
        if (name == "no-shells")
            record = record with { Shells = [] };

        var issues = (body with { Record = record }).FindTopologyIssues();
        await Assert.That(body.EntityId).IsEqualTo((ulong)native[0]);
        await Assert.That(issues.Length).IsEqualTo((int)native[1]);
        for (var i = 0; i < issues.Length; i++)
        {
            var expected = native[i + 2] switch
            {
                1 => new StepBodyTopologyIssue(StepBodyTopologyIssueKind.NoShells, null, null, null),
                2 => new(StepBodyTopologyIssueKind.MissingFace, 0, 99, null),
                3 => new(StepBodyTopologyIssueKind.MissingLoopEdge, 0, 98, 6),
                4 => new(StepBodyTopologyIssueKind.MissingLoopVertex, 0, 97, 6),
                5 => new(StepBodyTopologyIssueKind.MissingEdgeEndpoint, 0, 96, null),
                _ => throw new InvalidDataException("The pinned diagnostic is unrecognized."),
            };
            await Assert.That(issues[i]).IsEqualTo(expected);
        }
        if (issues.Length == 0)
            record.ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    public async Task Should_report_a_managed_face_loop_index_and_a_missing_endpoint()
    {
        var body = ReadSheet();
        var source = body.Record;
        var edited = source with
        {
            Faces = source.Faces.SetItem(0, source.Faces[0] with { Loops = [.. source.Faces[0].Loops, -1] }),
            Edges = source.Edges.SetItem(0, source.Edges[0] with { EndVertex = null }),
        };
        StepBodyTopologyIssue[] expected = [new(StepBodyTopologyIssueKind.MissingLoop, 0, -1, 6),
            new(StepBodyTopologyIssueKind.MissingEdgeEndpoint, 0, null, null)];
        await Assert.That((body with { Record = edited }).FindTopologyIssues().SequenceEqual(expected)).IsTrue();
    }

    private static StepImportedBody ReadSheet()
    {
        const string text = """
            ISO-10303-21;HEADER;FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));ENDSEC;DATA;
            #6=FACE('',(#7));#7=FACE_OUTER_BOUND('',#8,.T.);#8=POLY_LOOP('',(#9,#10,#11));
            #9=CARTESIAN_POINT('',(0.,0.,0.));#10=CARTESIAN_POINT('',(3.,0.,0.));#11=CARTESIAN_POINT('',(0.,4.,0.));
            ENDSEC;END-ISO-10303-21;
            """;
        var reader = new StepGeometryReader(StepPart21.Parse(text));
        return new(6, 6, null, "", null, reader.ReadBody(6).Single(), [6], 1e-5, []);
    }

    private static BrepRecord AddLoop(BrepRecord record, LoopRecord loop) => record with
    {
        Loops = record.Loops.Add(loop),
        Faces = record.Faces.SetItem(0, record.Faces[0] with { Loops = record.Faces[0].Loops.Add(record.Loops.Length) }),
    };
}
