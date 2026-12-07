using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepFileTopologyTests
{
    /// <summary>Resolves the same trimmed source label through decoded names and four oriented wrappers.</summary>
    [Test]
    public async Task Should_read_the_common_decoded_name_of_source_faces()
    {
        const string text = """
            ISO-10303-21;DATA;
            #1=ADVANCED_FACE('  Inspection \X2\00E9\X0\  ',(),$,.T.);
            #2=FACE_SURFACE('Inspection \X2\00E9\X0\',(),$,.T.);
            #3=FACE('Inspection \X2\00E9\X0\',());
            #4=ORIENTED_FACE('Wrapper',*,#1,.F.);
            #5=ORIENTED_FACE('',*,#4,.T.);
            #6=ORIENTED_FACE('',*,#5,.T.);
            #7=ORIENTED_FACE('',*,#6,.T.);
            #8=ORIENTED_FACE('',*,#7,.T.);
            #10=ADVANCED_FACE('Other surface',(),$,.T.);
            #11=ADVANCED_FACE('   ',(),$,.T.);
            #12=ADVANCED_FACE(' nOnE ',(),$,.T.);
            #13=ADVANCED_FACE($,(),$,.T.);
            #14=ORIENTED_FACE('',*,#14,.T.);
            #15=ORIENTED_FACE('',*,$,.T.);
            #16=CARTESIAN_POINT('Inspection \X2\00E9\X0\',(0.,0.,0.));
            #17=FACE('inspection \X2\00E9\X0\',());
            ENDSEC;END-ISO-10303-21;
            """;
        var exchange = StepPart21.Parse(text);

        await Assert.That(exchange.GetCommonFaceName([1, 2, 3, 4, 7, 1])).IsEqualTo("Inspection é");
        await Assert.That(exchange.GetCommonFaceName([7])).IsEqualTo("Inspection é");
        await Assert.That(exchange.GetCommonFaceName([])).IsNull();
        foreach (var id in new ulong[] { 8, 10, 11, 12, 13, 14, 15, 16, 17, 999 })
            await Assert.That(exchange.GetCommonFaceName([1, id])).IsNull().Because($"source face #{id}");
        await Assert.That(((StepParameter.Text)exchange.Entities[1].Parameters[0]).Value).IsEqualTo("  Inspection é  ");
        await Assert.That(((StepParameter.Text)exchange.Entities[4].Parameters[0]).Value).IsEqualTo("Wrapper");
    }

    /// <summary>Reads names from actual file topology IDs and refuses a mixed body-wide label.</summary>
    [Test]
    public async Task Should_read_a_face_name_from_the_step_record_topology_ids()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_file_mapped_geometry.stp");
        var exchange = StepPart21.Parse(await File.ReadAllTextAsync(path));
        var body = new StepGeometryRecordReader(exchange).ReadFileTopology().Bodies.Single(candidate => candidate.Id == 80);
        var selected = body.Faces.Single(face => face.Id == 69);

        await Assert.That(exchange.GetCommonFaceName([selected.Id, selected.BasisId])).IsEqualTo("Shared polygon");
        await Assert.That(exchange.GetCommonFaceName(body.Shells.Single().FaceIds.AsSpan())).IsNull();
    }

    [Test]
    public async Task File_topology_matches_the_pinned_body_graph_and_first_use_order()
    {
        var exchange = ReadExchange();
        var file = new StepGeometryRecordReader(exchange).ReadFileTopology();
        var (names, native) = await SolidCoreReference.ReadRecord("step_file_import", "TEDTOOLKIT_STEP_FILE_IMPORT_REFERENCE", "topology-names");
        var bodies = new List<double>();
        var shells = new List<double>();
        var faces = new List<double>();
        var edges = new List<double>();
        var vertices = new List<double>();
        var units = new List<double>();
        foreach (var body in file.Bodies)
        {
            bodies.AddRange([body.Id, (int)body.Kind, body.Shells.Length, body.Faces.Length, body.Edges.Length, body.Vertices.Length]);
            foreach (var shell in body.Shells)
            {
                shells.AddRange([body.Id, shell.Id ?? 0, shell.IsClosed ? 1 : 0, shell.IsForward ? 1 : 0, shell.FaceIds.Length]);
                shells.AddRange(shell.FaceIds.Select(static id => (double)id));
            }
            foreach (var face in body.Faces)
                AddFace(faces, body.Id, face);
            foreach (var edge in body.Edges)
                edges.AddRange([body.Id, edge.Id, edge.StartVertexId, edge.EndVertexId, edge.SameSense ? 1 : 0]);
            foreach (var vertex in body.Vertices)
                vertices.AddRange([body.Id, vertex.Id]);

            var millimeters = file.RepresentationContexts.TryGetValue(body.Id, out var context)
                ? StepRepresentationContext.Read(exchange, context).MillimetersPerLengthUnit
                : 1;
            units.AddRange([body.Id, millimeters]);
        }
        await Compare(bodies, native["topology-bodies"], "bodies");
        await Compare(shells, native["topology-shells"], "shells");
        await Compare(faces, native["topology-faces"], "faces and loops");
        await Compare(edges, native["topology-edges"], "shared edges");
        await Compare(vertices, native["topology-vertices"], "shared vertices");
        await Compare(units, native["topology-units"], "explicit units");
        for (var i = 0; i < file.Bodies.Length; i++)
            await Assert.That(file.Bodies[i].Name).IsEqualTo(names[i].GetString());

        await Assert.That(file.Header).IsEqualTo(exchange.Header);
        await Assert.That(file.RepresentationContexts[50]).IsEqualTo(9042UL);
        await Assert.That(file.RepresentationContexts[9007]).IsEqualTo(9042UL);
        await Assert.That(file.Bodies.Any(body => body.Id is 9005 or 9006 or 9065)).IsFalse();
    }

    [Test]
    public async Task File_topology_keeps_independent_failures_and_deduplicates_dangling_pairs()
    {
        var reader = new StepGeometryRecordReader(ReadExchange());
        var file = reader.ReadFileTopology();
        var native = await SolidCoreReference.ReadObservations("step_file_import", "TEDTOOLKIT_STEP_FILE_IMPORT_REFERENCE");
        await Compare(file.Failures.Select(failure => (double)failure.Id).ToArray(), native["topology-failures"], "skipped roots");
        await Compare([file.AssemblyInstanceCount], native["topology-assembly"], "local assembly occurrences");
        await Compare(file.DanglingReferences.SelectMany(reference => new[] { (double)reference.EntityId, reference.TargetId }).ToArray(),
            native["topology-dangling"], "dangling pairs");
        await Assert.That(file.Failures.All(failure => failure.EntityType == "MANIFOLD_SOLID_BREP" && failure.Reason.Length > 0)).IsTrue();
        await Assert.That(() => reader.ReadTopologyBody(9064)).Throws<StepGeometryDataException>();
    }

    [Test]
    public async Task Kernel_conversion_reuses_nested_shell_and_edge_orientation()
    {
        var exchange = ReadExchange();
        var recordReader = new StepGeometryRecordReader(exchange);
        var geometryReader = new StepGeometryReader(exchange);
        var body = recordReader.ReadTopologyBody(9062);
        var shell = body.Shells.Single();
        await Assert.That(shell.Id).IsEqualTo(9061UL);
        await Assert.That(shell.BasisId).IsEqualTo(10UL);
        await Assert.That(shell.IsForward).IsTrue();
        var record = geometryReader.ReadSolid(9062);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces.Length).IsEqualTo(body.Faces.Length);
        await Assert.That(record.Edges.Length).IsEqualTo(body.Edges.Length);
        await Assert.That(BrepOperations.Measure(record).Volume).IsEqualTo(1000).Within(1e-8);

        var use = recordReader.ReadTopologyEdgeUse(9002);
        await Assert.That(use.EdgeId).IsEqualTo(1019UL);
        await Assert.That(use.IsForward).IsTrue();
        await Assert.That(geometryReader.ReadEdgeUse(9002)).IsEqualTo(geometryReader.ReadEdgeUse(1020));
    }

    private static void AddFace(List<double> values, ulong bodyId, StepTopologyFace face)
    {
        values.AddRange([bodyId, face.Id, face.SurfaceId ?? 0, face.SameSense == face.IsForward ? 1 : 0, face.Bounds.Length]);
        foreach (var bound in face.Bounds)
        {
            values.AddRange([bound.IsOuter ? 1 : 0, bound.IsForward == face.IsForward ? 1 : 0]);
            switch (bound.Loop)
            {
                case StepTopologyLoop.Edges loop:
                    values.AddRange([0, loop.Uses.Length]);
                    foreach (var use in loop.Uses)
                        values.AddRange([use.EdgeId, use.IsForward ? 1 : 0]);
                    break;
                case StepTopologyLoop.Polygon loop:
                    var points = new List<ulong>();
                    foreach (var point in loop.PointIds)
                        if (points.Count == 0 || points[^1] != point)
                            points.Add(point);
                    if (points[0] == points[^1])
                        points.RemoveAt(points.Count - 1);
                    values.AddRange([1, points.Count]);
                    values.AddRange(points.Select(static id => (double)id));
                    break;
                case StepTopologyLoop.Vertex loop:
                    values.AddRange([2, loop.VertexId]);
                    break;
            }
        }
    }

    private static async Task Compare(IReadOnlyList<double> actual, IReadOnlyList<double> expected, string subject)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Count).Because(subject);
        var firstMismatch = Enumerable.Range(0, actual.Count).FirstOrDefault(i => actual[i] != expected[i], -1);
        await Assert.That(firstMismatch).IsEqualTo(-1)
            .Because(firstMismatch < 0 ? subject : $"{subject} value {firstMismatch} was {actual[firstMismatch]} instead of {expected[firstMismatch]}");
    }

    private static StepExchange ReadExchange()
    {
        var directory = Path.Combine(AppContext.BaseDirectory, "Reference");
        var fixture = File.ReadAllText(Path.Combine(directory, "step_voids.stp")).ReplaceLineEndings("\n");
        var addendum = File.ReadAllText(Path.Combine(directory, "step_file_topology_addendum.txt"));
        return StepPart21.Parse(fixture.Replace("ENDSEC;\nEND-ISO-10303-21;", addendum + "ENDSEC;\nEND-ISO-10303-21;",
            StringComparison.Ordinal));
    }
}
