using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSplineSeamTests
{
    [Test]
    public async Task Should_import_and_weld_the_explicit_seam_of_a_closed_spline_sheet()
    {
        var reader = Reader(Source());
        var record = reader.ReadSplineShell(87);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var kernel = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        var restored = BrepConverter.ToRecord(kernel);
        await Assert.That(JsonSerializer.Serialize(restored)).IsEqualTo(json);
        var native = await Reference();
        var shell = native["shell"];
        await Assert.That(restored.Vertices.Length).IsEqualTo((int)shell[0]);
        await Assert.That(restored.Edges.Length).IsEqualTo((int)shell[1]);
        await Assert.That(restored.Faces.Length).IsEqualTo((int)shell[2]);
        const double relativeTolerance = 1e-7;
        var area = BrepOperations.Measure(restored, relativeTolerance).SurfaceArea;
        await Assert.That(area).IsEqualTo(shell[3]).Within(relativeTolerance * shell[3]);
        await Assert.That(area).IsEqualTo(4 * Math.PI).Within(relativeTolerance * shell[3]);
        await CompareSeamUses(restored, native);
        var seam = SeamUses(restored).First().Edge!.Value;
        var mesh = BrepTessellator.TessellateAll(restored, new BrepTessellationOptions(.005));
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        var nativeMesh = native["mesh"];
        await Assert.That(measured.Euler).IsEqualTo((int)nativeMesh[4]);
        await Assert.That(measured.InvalidEdges).IsEqualTo((int)nativeMesh[3]);
        await Assert.That(measured.OpenEdges)
            .IsEqualTo(mesh.EdgeVertices.Where((_, i) => i != seam).Sum(edgeVertices => edgeVertices.Length - 1));
        await Assert.That(measured.Area).IsEqualTo(nativeMesh[5]).Within(.05);
    }

    /// <summary>Reads SEAM_EDGE wrappers with the original shared edge, traversal, and spline trims.</summary>
    [Test]
    public async Task Should_read_explicit_seam_edge_occurrences_on_a_periodic_spline_face()
    {
        var source = Source();
        var input = source
            .Replace("#81=ORIENTED_EDGE('',*,*,#66,.T.);", "#81=SEAM_EDGE('',*,*,#66,.T.,#125);", StringComparison.Ordinal)
            .Replace("#83=ORIENTED_EDGE('',*,*,#66,.F.);",
                """
                #83=SEAM_EDGE('',*,*,#66,.F.,#114);
                #904=ORIENTED_EDGE('',*,*,#83,.F.);
                """, StringComparison.Ordinal);
        var baseline = Reader(source);
        var reader = Reader(input);
        var forward = reader.ReadEdgeUse(81);
        var backward = reader.ReadEdgeUse(83);
        await Assert.That(forward.Edge.Id).IsEqualTo(66UL);
        await Assert.That(backward.Edge).IsSameReferenceAs(forward.Edge);
        await Assert.That(forward.Start.Id).IsEqualTo(50UL);
        await Assert.That(forward.End.Id).IsEqualTo(51UL);
        await Assert.That(backward.Start).IsEqualTo(forward.End);
        await Assert.That(backward.End).IsEqualTo(forward.Start);
        await Assert.That(reader.ReadEdgeUse(904)).IsEqualTo(forward);

        var face = reader.ReadSplineFace(86);
        var shell = reader.ReadSplineShell(87);
        face.ValidateTopology(requireMatchingTrimParameters: true);
        shell.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(face)).IsEqualTo(JsonSerializer.Serialize(baseline.ReadSplineFace(86)));
        await Assert.That(JsonSerializer.Serialize(shell)).IsEqualTo(JsonSerializer.Serialize(baseline.ReadSplineShell(87)));
        await CompareSeamUses(face, await Reference());
    }

    [Test]
    public async Task Should_choose_same_seam_branches_with_the_seam_listed_first_and_associations_swapped()
    {
        var source = Source().Replace("(#80,#81,#82,#83)", "(#81,#82,#83,#80)", StringComparison.Ordinal)
            .Replace("(#114,#125)", "(#125,#114)", StringComparison.Ordinal);
        await CompareSeamUses(Reader(source).ReadSplineFace(86), await Reference());
    }

    [Test]
    public async Task Should_restart_a_full_spline_edge_at_its_vertex_and_a_partial_edge_across_its_seam()
    {
        var reader = Reader(Source());
        var native = await Reference();
        var full = reader.ReadEdge(68);
        await Assert.That(full.Interval).IsEqualTo(new ParameterInterval(1, 5));
        await Assert.That(full.Start).IsEqualTo(full.End);
        await Assert.That(full.Curve.Evaluate(5)).IsEqualTo(full.Start.Point);
        await CompareSpatial(full, native["restarted-1"]);

        foreach (var id in new[] { 69UL, 70UL })
        {
            var edge = reader.ReadEdge(id);
            await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(3, 5));
            await Assert.That(edge.IsReversed).IsEqualTo(id == 70);
            await Assert.That(edge.Curve.Evaluate(5)).IsEqualTo(edge.End.Point);
            await CompareSpatial(edge, native["restarted-3"]);
        }
    }

    [Test]
    public async Task Should_use_the_two_passes_through_one_vertex_on_an_open_spline()
    {
        const string geometry = """
            #201=CARTESIAN_POINT('',(-1.,0.,0.));
            #202=CARTESIAN_POINT('',(0.,0.,0.));
            #203=CARTESIAN_POINT('',(0.,1.,0.));
            #204=CARTESIAN_POINT('',(1.,1.,0.));
            #205=CARTESIAN_POINT('',(1.,0.,0.));
            #206=CARTESIAN_POINT('',(0.,-1.,0.));
            #211=B_SPLINE_CURVE_WITH_KNOTS('',1,(#201,#202,#203,#204,#205,#202,#206),.UNSPECIFIED.,.F.,.F.,(2,1,1,1,1,1,2),(0.,1.,2.,3.,4.,5.,6.),.UNSPECIFIED.);
            #212=VERTEX_POINT('',#202);
            #213=EDGE_CURVE('',#212,#212,#211,.T.);
            """;
        var source = Source().Replace("#50=VERTEX_POINT", $"{geometry}\n#50=VERTEX_POINT", StringComparison.Ordinal);
        var edge = Reader(source).ReadEdge(213);
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(1, 5));
        await Assert.That(edge.Curve.Evaluate(1)).IsEqualTo(edge.Start.Point);
        await Assert.That(edge.Curve.Evaluate(5)).IsEqualTo(edge.Start.Point);
        await Assert.That(edge.Curve.Evaluate(3)).IsEqualTo(new Point3d(1, 1, 0));
    }

    private static async Task CompareSpatial(StepEdgeCurve edge, double[] samples)
    {
        for (var i = 0; i < samples.Length; i += 4)
        {
            var point = edge.Curve.Evaluate(samples[i]);
            await GeometryAssert.Close(point.X, samples[i + 1], "restarted X");
            await GeometryAssert.Close(point.Y, samples[i + 2], "restarted Y");
            await GeometryAssert.Close(point.Z, samples[i + 3], "restarted Z");
        }
    }

    private static async Task CompareSeamUses(BrepRecord record, IReadOnlyDictionary<string, double[]> native)
    {
        var uses = SeamUses(record).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(uses[0].Edge).IsEqualTo(uses[1].Edge);
        await Assert.That(uses.Count(use => use.IsReversed)).IsEqualTo(1);
        foreach (var use in uses)
        {
            var curve = (SplineCurve2dRecord)use.ParameterCurve;
            await Assert.That(curve.Degree).IsEqualTo(use.IsReversed ? 1 : 2);
            var uv = UvCurveConverter.ToKernel(curve);
            var expected = native[use.IsReversed ? "seam-reverse" : "seam-forward"];
            for (var i = 0; i < expected.Length; i += 2)
            {
                var point = uv.Evaluate(uv.DomainStart + (uv.DomainEnd - uv.DomainStart) * i / (expected.Length - 2));
                await GeometryAssert.Close(point.X, expected[i], "seam U");
                await GeometryAssert.Close(point.Y, expected[i + 1], "seam V");
            }
        }
    }

    private static IEnumerable<TrimRecord> SeamUses(BrepRecord record) =>
        record.Loops[0].Trims.Where(use => record.Edges[use.Edge!.Value].StartVertex != record.Edges[use.Edge.Value].EndVertex);

    private static StepGeometryReader Reader(string source) => new(StepPart21.Parse(source));

    private static string Source() => File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_spline_seam.stp"));

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("step_spline_seam", "TEDTOOLKIT_SOLIDCORE_STEP_SPLINE_SEAM_REFERENCE");
}
