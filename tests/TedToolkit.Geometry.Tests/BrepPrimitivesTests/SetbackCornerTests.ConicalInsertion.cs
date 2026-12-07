using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    public async Task Should_insert_the_conical_setback_across_the_native_frustum_seam()
    {
        var (source, preparation) = await SolidCoreReference.ReadRecord("setback_conical_preparation",
            "TEDTOOLKIT_SETBACK_CONICAL_PREPARATION_REFERENCE", "cone-frustum-raw");
        var (kept, native) = await SolidCoreReference.ReadRecord("setback_conical_insertion",
            "TEDTOOLKIT_SETBACK_CONICAL_INSERTION_REFERENCE", "cone-frustum-insertion-prepared");
        var body = ReadLimitSource(source, preparation["cone-frustum-edge-tolerances"]);
        var (corner, guides) = ReadConicalSetbackGuides(body);
        var firstArc = body.GetEdge(guides[2].Edge);
        var seam = firstArc.StartVertex == corner ? firstArc.EndVertex : firstArc.StartVertex;
        var continuation = Enumerable.Range(0, body.Edges.Length).Single(index =>
        {
            var edge = body.Edges[index];
            return index != guides[2].Edge.Index && (edge.StartVertex == seam || edge.EndVertex == seam) &&
                Math.Abs(edge.Curve.Evaluate(edge.Interval.Midpoint).Z - 6) < 1e-9;
        });
        BrepEdgeRound[] selected = [new(new(continuation), guides[2].Radius), guides[2], guides[0], guides[1]];
        var tolerance = preparation["cone-frustum-tolerance"][0];
        var setback = preparation["cone-frustum-stations"][2];
        var reference = BrepConverter.ToKernel(SolidCoreBrepReference.Read(kept), validateTopology: true);

        selected[0] = selected[0] with { Radius = 1.5 };
        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(body, corner, selected, setback,
            out var refused, tolerance)).IsFalse();
        await Assert.That(refused).IsNull();
        selected[0] = selected[0] with { Radius = guides[2].Radius };
        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(body, corner, selected, setback,
            out var solid, tolerance)).IsTrue();
        await Assert.That(solid!.IsManifoldSolid).IsTrue();
        var expected = native["cone-frustum-insertion-closed"];
        await Assert.That(solid.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(solid.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(solid.Faces.Length).IsEqualTo((int)expected[2]);
        await CheckNativeRetainedSetback(solid, reference, tolerance);
        await CheckClosedSetbackExchange(solid, expected);
    }

    private static async Task CheckNativeRetainedSetback(Brep solid, Brep reference, double tolerance)
    {
        await CheckSeamLifts(solid, reference.Faces.Length, tolerance);
        var matched = new HashSet<int>();
        foreach (var edge in reference.Edges.ToArray())
        {
            var a = reference.GetVertex(edge.StartVertex!.Value).Point;
            var b = reference.GetVertex(edge.EndVertex!.Value).Point;
            var id = Enumerable.Range(0, solid.Edges.Length).Single(i => Matches(solid.GetEdge(new(i)), a, b) ||
                Matches(solid.GetEdge(new(i)), b, a));
            await Assert.That(matched.Add(id)).IsTrue();
            var actual = solid.GetEdge(new(id));
            var charts = solid.GetRadialEdgeUses(new(id)).ToArray().Select(use =>
            {
                var face = solid.GetFace(use.Face);
                var trim = solid.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                return (use.Face, face.Surface, Trim: trim, Chart: SurfaceBoundaryExtent.ExtentChart.FromSurface(face.Surface));
            }).ToArray();
            foreach (var t in new[] { .2, .5, .8 })
            {
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(t));
                await Assert.That(solid.ClosestPointOnEdge(new(id), point, tolerance / 8)?.Distance ?? double.PositiveInfinity)
                    .IsLessThan(tolerance).Because($"retained edge {id} at {t:R}");
                var spatial = actual.Curve.Evaluate(actual.Interval.Evaluate(t));
                foreach (var chart in charts)
                {
                    var trim = chart.Trim;
                    var parameter = trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, t));
                    var uv = chart.Chart.WrapForEvaluation(new(parameter.X, parameter.Y));
                    await Assert.That(chart.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(spatial).Length)
                        .IsLessThan(tolerance).Because($"retained edge {id}, face {chart.Face.Index}, at {t:R}");
                }
            }
        }

        bool Matches(BrepEdge edge, Point3d a, Point3d b) =>
            solid.GetVertex(edge.StartVertex!.Value).Point.OffsetFrom(a).Length < tolerance &&
            solid.GetVertex(edge.EndVertex!.Value).Point.OffsetFrom(b).Length < tolerance;
    }

    private static async Task CheckClosedSetbackExchange(Brep solid, double[] expected)
    {
        var record = BrepConverter.ToRecordWithRadialUses(solid);
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(exchanged, validateTopology: true).IsManifoldSolid).IsTrue();
        var measures = BrepOperations.Measure(exchanged, 1e-7);
        await Assert.That(measures.SurfaceArea).IsEqualTo(expected[3]).Within(2e-4);
        await Assert.That(measures.Volume).IsEqualTo(expected[4]).Within(2e-4);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(exchanged, new BrepTessellationOptions(.045)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
    }
}
