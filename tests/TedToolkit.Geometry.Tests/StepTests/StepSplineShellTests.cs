using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSplineShellTests
{
    [Test]
    [Arguments(87UL, "")]
    [Arguments(312UL, "twin-")]
    public async Task Should_repair_only_the_shared_edge_use_on_the_affected_rational_support(ulong shellId, string prefix)
    {
        var reader = Reader(Source());
        var raw = reader.ReadParameterCurve(124);
        await Assert.That(raw.Evaluate(7)).IsEqualTo(new Point2d(-.00001, 1));
        var record = reader.ReadSplineShell(shellId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var kernel = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        var restored = BrepConverter.ToRecord(kernel);
        await Assert.That(JsonSerializer.Serialize(restored)).IsEqualTo(json);
        await Assert.That(raw.Evaluate(7)).IsEqualTo(new Point2d(-.00001, 1));
        await Assert.That(reader.ReadParameterCurve(124).Evaluate(11)).IsEqualTo(new Point2d(-.00001, 0));

        var native = await SolidCoreReference.ReadObservations("step_spline_shell", "TEDTOOLKIT_SOLIDCORE_STEP_SPLINE_SHELL_REFERENCE");
        var shell = native[$"{prefix}shell"];
        await Assert.That(restored.Vertices.Length).IsEqualTo((int)shell[0]);
        await Assert.That(restored.Edges.Length).IsEqualTo((int)shell[1]);
        await Assert.That(restored.Faces.Length).IsEqualTo((int)shell[2]);
        const double relativeTolerance = 1e-7;
        var area = BrepOperations.Measure(restored, relativeTolerance).SurfaceArea;
        await Assert.That(area).IsEqualTo(shell[3]).Within(relativeTolerance * shell[3]);

        var first = restored.Loops[restored.Faces[0].Loops[0]].Trims;
        var second = restored.Loops[restored.Faces[1].Loops[0]].Trims;
        var sharedEdge = first.Select(use => use.Edge).Intersect(second.Select(use => use.Edge)).Single()!.Value;
        var edge = restored.Edges[sharedEdge];
        await Assert.That(edge.Start).IsEqualTo(2);
        await Assert.That(edge.End).IsEqualTo(5);
        var uses = new[] { first.Single(use => use.Edge == sharedEdge), second.Single(use => use.Edge == sharedEdge) };
        for (var i = 0; i < uses.Length; i++)
        {
            var use = uses[i];
            var expected = native[$"{prefix}shared-use-{i}"];
            await Assert.That(use.IsReversed).IsEqualTo(expected[0] == 1);
            var trim = UvCurveConverter.ToKernel((UvCurveRecord)use.ParameterCurve);
            var support = SurfaceConverter.ToKernel(restored.Faces[i].Surface!);
            await Assert.That(trim.DomainStart).IsEqualTo(edge.Start);
            await Assert.That(trim.DomainEnd).IsEqualTo(edge.End);
            for (var j = 0; j <= 4; j++)
            {
                var t = edge.Start + (edge.End - edge.Start) * j / 4;
                var uv = trim.Evaluate(t);
                var lifted = support.Evaluate(uv.X, uv.Y);
                var actual = new[] { uv.X, uv.Y, lifted.X, lifted.Y, lifted.Z };
                for (var component = 0; component < actual.Length; component++)
                    await GeometryAssert.Close(actual[component], expected[1 + j * actual.Length + component], $"use {i}, station {j}");
            }
        }

        var mesh = BrepTessellator.TessellateAll(restored, new BrepTessellationOptions(.005));
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        var nativeMesh = native[$"{prefix}mesh"];
        await Assert.That(measured.Euler).IsEqualTo((int)nativeMesh[4]);
        await Assert.That(measured.InvalidEdges).IsEqualTo((int)nativeMesh[3]);
        await Assert.That(measured.OpenEdges)
            .IsEqualTo(mesh.EdgeVertices.Where((_, i) => i != sharedEdge).Sum(edgeVertices => edgeVertices.Length - 1));
        await GeometryAssert.Close(measured.Area, nativeMesh[5], "welded sheet area");
    }

    [Test]
    [Arguments(85UL, 87UL, 51)]
    [Arguments(310UL, 312UL, 303)]
    public async Task Should_refuse_an_out_of_tolerance_trim_only_when_its_support_is_used(ulong unaffectedFace, ulong shell, int edge)
    {
        var reader = Reader(Source().Replace("-0.00001", "-0.001", StringComparison.Ordinal));
        var unaffected = reader.ReadSplineFace(unaffectedFace);
        await Assert.That(unaffected.Faces.Length).IsEqualTo(1);
        Action read = () => reader.ReadSplineShell(shell);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching($"*#{edge}*support #21*");
    }

    [Test]
    public async Task Should_recover_a_trim_when_the_edge_has_no_pcurve_for_this_support()
    {
        var reader = Reader(Source().Replace("(#124,#132)", "(#132)", StringComparison.Ordinal));
        var shell = reader.ReadSplineShell(87);
        var use = shell.Loops[shell.Faces[1].Loops[0]].Trims[^1];
        var trim = UvCurveConverter.ToKernel((UvCurveRecord)use.ParameterCurve);
        var middle = trim.Evaluate(3.5);
        await GeometryAssert.Close(middle.X, 0, "recovered shared U");
        await GeometryAssert.Close(middle.Y, .5, "recovered shared V");
        await Assert.That(use.IsReversed).IsTrue();
    }

    [Test]
    public async Task Should_detect_a_misaligned_trim_in_a_short_knot_span()
    {
        var source = Source().Replace(
            "#130=B_SPLINE_CURVE_WITH_KNOTS('',1,(#128,#129),.UNSPECIFIED.,.F.,.F.,(2,2),(7.,11.),.UNSPECIFIED.);",
            """
            #500=CARTESIAN_POINT('',(1.,0.3275));
            #501=CARTESIAN_POINT('',(0.99,0.33));
            #502=CARTESIAN_POINT('',(1.,0.3325));
            #130=B_SPLINE_CURVE_WITH_KNOTS('',1,(#128,#500,#501,#502,#129),.UNSPECIFIED.,.F.,.F.,(2,1,1,1,2),(7.,8.31,8.32,8.33,11.),.UNSPECIFIED.);
            """, StringComparison.Ordinal);
        var reader = Reader(source);
        Action read = () => reader.ReadSplineFace(85);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*#51*support #20*");
    }

    private static StepGeometryReader Reader(string source) => new(StepPart21.Parse(source), 27);

    private static string Source() => File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_spline_shell.stp"));
}
