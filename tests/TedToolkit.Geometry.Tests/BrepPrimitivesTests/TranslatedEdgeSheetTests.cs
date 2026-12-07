using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class TranslatedEdgeSheetTests
{
    [Test]
    [Arguments("trimmed-rational")]
    [Arguments("closed-circle")]
    [Arguments("parallel")]
    [Arguments("interior-tangent")]
    [Arguments("short-length")]
    [Arguments("above-threshold")]
    [Arguments("below-body-tolerance")]
    public async Task Should_match_solidcore_translation_and_validate_the_sheet(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("translated_edge_sheet", "TEDTOOLKIT_TRANSLATED_EDGE_REFERENCE");
        var native = observations[name];
        var (curve, interval, displacement) = Scenario(name);
        var closed = name == "closed-circle";
        var tiny = name == "below-body-tolerance";
        var startTolerance = tiny ? 0 : name is "short-length" or "above-threshold" ? .25 : .015;
        var start = new BrepVertex(curve.Evaluate(interval.Min)) { Tolerance = startTolerance };
        var end = new BrepVertex(curve.Evaluate(interval.Max)) { Tolerance = tiny ? 0 : .02 };
        var edge = new BrepEdge(curve, interval, new(0), new(closed ? 0 : 1)) { Tolerance = tiny ? 0 : .01 };
        var wire = new Brep(closed ? [start] : [start, end], [edge], [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var succeeded = wire.TryTranslateEdgeAsSheet(new(0), displacement, out var result);
        await Assert.That(succeeded).IsEqualTo(native[0] == 1);
        if (!succeeded || result is null)
        {
            await Assert.That(result).IsNull();
            return;
        }

        var sheet = result.Sheet;
        await Assert.That(sheet.Tolerance).IsEqualTo(wire.Tolerance);
        await Assert.That(sheet.Faces.Length).IsEqualTo(1);
        await Assert.That(sheet.Edges.Length).IsEqualTo(closed ? 3 : 4);
        await Assert.That(sheet.Vertices.Length).IsEqualTo(closed ? 2 : 4);
        await Assert.That(result.EndRail.HasValue).IsEqualTo(native[1] == 1);
        await Assert.That(sheet.GetEdge(result.SourceBoundary).Tolerance).IsEqualTo(native[2]);
        await Assert.That(sheet.GetEdge(result.TranslatedBoundary).Tolerance).IsEqualTo(native[2]);
        await Assert.That(sheet.GetEdge(result.StartRail).Tolerance).IsEqualTo(native[3]);
        if (result.EndRail is { } last)
            await Assert.That(sheet.GetEdge(last).Tolerance).IsEqualTo(native[4]);
        var nativeNormal = new Vector3d(native[5], native[6], native[7]);
        await Assert.That(result.StartNormal.Subtract(nativeNormal).Length).IsLessThan(2e-9);
        await Assert.That(wire.GetEdge(new(0))).IsEqualTo(edge);

        var face = sheet.GetFace(new(0));
        var surface = face.Surface;
        var chart = surface.ActiveSurfaceBounds;
        (double U, double V)[] samples = [(0, 0), (0, 1), (1, 0), (1, 1), (.5, .5)];
        for (var i = 0; i < samples.Length; i++)
        {
            var sample = samples[i];
            var position = surface.Evaluate(chart.U.Evaluate(sample.U), chart.V.Evaluate(sample.V));
            var offset = 8 + 3 * i;
            await Assert.That(position.OffsetFrom(new(native[offset], native[offset + 1], native[offset + 2])).Length).IsLessThan(2e-9);
        }
        var loop = sheet.GetLoop(face.Loops[0]);
        foreach (var trim in loop.Edges.ToArray())
        {
            var boundary = sheet.GetEdge(trim.Edge);
            var t = boundary.Interval.Evaluate(.37);
            var parameters = trim.ParameterCurve.Evaluate(t);
            var lift = surface.Evaluate(parameters.X, parameters.Y);
            await Assert.That(lift.OffsetFrom(boundary.Curve.Evaluate(t)).Length).IsLessThan(1e-10);
        }

        var record = BrepConverter.ToRecord(sheet);
        var reloaded = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        reloaded.ValidateTopology(requireMatchingTrimParameters: true);
        var mesh = BrepTessellator.TessellateAll(reloaded, 24);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(1);
    }

    private static (ICurve3d Curve, ParameterInterval Interval, Vector3d Displacement) Scenario(string name)
    {
        double[] knots = [0, 0, 0, 1, 1, 1];
        var line = new LineSegment3d(default, new(2, 0, 0));
        return name switch
        {
            "trimmed-rational" => (new BSplineCurve(2, [new(0, 0, 0), new(2, 2, 1), new(5, 0, 2)], knots, [1, .6, 1]),
                new(.2, .8), new(.1, -.3, 3)),
            "closed-circle" => MakeClosed(),
            "parallel" => (line, new(0, 1), new(1, 0, 0)),
            "interior-tangent" => (new BSplineCurve(2, [new(0, 0, 0), new(1, 0, 2), new(2, 0, 0)], knots),
                new(0, 1), new(1, 0, 0)),
            "short-length" => (line, new(0, 1), new(0, 0, .5)),
            "above-threshold" => (line, new(0, 1), new(0, 0, .5001)),
            "below-body-tolerance" => (line, new(0, 1), new(0, 0, 4e-6)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };

        static (ICurve3d, ParameterInterval, Vector3d) MakeClosed()
        {
            var curve = new Circle3d(Frame3d.Identity, 2).ToBSplineCurve();
            return (curve, new(curve.DomainStart, curve.DomainEnd), new(0, 0, 3));
        }
    }
}
