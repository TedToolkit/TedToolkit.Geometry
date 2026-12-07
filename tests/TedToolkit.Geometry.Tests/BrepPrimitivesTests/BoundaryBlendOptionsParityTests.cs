using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class BoundaryBlendOptionsParityTests
{
    /// <summary>Compares cross-body blends on cubic supports, including the sampled endpoint jets and knot refinement.</summary>
    [Test]
    [Arguments("curved-g1")]
    [Arguments("curved-g2")]
    [Arguments("curved-g3")]
    [Arguments("start-cusp")]
    [Arguments("end-cusp")]
    [Arguments("both-cusps")]
    [Arguments("tangent-factors")]
    [Arguments("natural-tangent")]
    [Arguments("automatic-opposed")]
    [Arguments("explicit-opposed")]
    [Arguments("ruled-dampened")]
    public async Task Should_match_the_native_transition_between_independent_bodies(string key)
    {
        var options = key switch
        {
            "curved-g1" => new BoundaryBlendOptions(BoundaryBlendContinuity.G1),
            "curved-g3" => new(BoundaryBlendContinuity.G3),
            "start-cusp" => new(Cusps: BoundaryBlendCusps.Start),
            "end-cusp" => new(Cusps: BoundaryBlendCusps.End),
            "both-cusps" => new(BoundaryBlendContinuity.G3, BoundaryBlendCusps.Both),
            "tangent-factors" => new(BoundaryBlendContinuity.G3, FirstStationTangentFactor: .5, LastStationTangentFactor: 1.8),
            "natural-tangent" => new(BoundaryBlendContinuity.G1, FirstStationTangentFactor: 0, LastStationTangentFactor: 0),
            "automatic-opposed" => new(Direction: BoundaryBlendDirection.Automatic),
            "explicit-opposed" => new(Direction: BoundaryBlendDirection.Opposite),
            "ruled-dampened" => new(BoundaryBlendContinuity.Ruled, BoundaryBlendCusps.Both, BoundaryBlendDirection.Opposite),
            _ => new(),
        };
        var ruled = options.Continuity == BoundaryBlendContinuity.Ruled;
        var reverse = key is "automatic-opposed" or "explicit-opposed";
        var (first, firstEdge) = Sheet(0, [0, .15, .4, 1.2], cubic: ruled);
        var (second, secondEdge) = Sheet(2, [1, 1.2, 1.75, 2], reversed: reverse, cubic: ruled);
        var blend = BrepOperations.CreateBoundaryBlendSurface(first, new(0), firstEdge, second, new(0), secondEdge, options);
        var json = JsonSerializer.Serialize<SurfaceRecord>(blend);
        var surface = (BSplineSurface)SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(surface))).IsEqualTo(json);

        var native = (await Reference())[key];
        var chart = surface.ActiveSurfaceBounds;
        await Assert.That(chart).IsEqualTo(new Bounds2d(native[2], native[3], native[4], native[5]));
        await Assert.That(surface.DegreeU).IsEqualTo((int)native[0]);
        await Assert.That(surface.DegreeV).IsEqualTo((int)native[1]);
        // The native loft approximates some opposed-rail stations while the managed loft interpolates them.
        var positionTolerance = reverse ? 3e-6 : 2e-6;
        var i = 6;
        foreach (var u in new[] { 0d, .19, .41, .9, 1 })
            foreach (var v in new[] { 0d, .27, .65, 1 })
            {
                var point = surface.Evaluate(chart.U.Evaluate(u), chart.V.Evaluate(v));
                var expected = new Point3d(native[i], native[i + 1], native[i + 2]);
                await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(positionTolerance);
                i += 3;
            }

        if (ruled)
        {
            await Assert.That(surface.KnotsV.ToArray().Distinct().Count()).IsEqualTo((int)native[i]);
            await Assert.That(surface.KnotsV.Length).IsGreaterThan(9);
        }
        else
        {
            var order = (int)options.Continuity;
            var jets = new Vector3d[order];
            foreach (var v in new[] { chart.Min.Y, chart.Max.Y })
            {
                surface.EvaluateDerivatives(chart.U.Evaluate(.41), v, 0, order, jets);
                foreach (var derivative in jets)
                {
                    var expected = new Vector3d(native[i], native[i + 1], native[i + 2]);
                    await Assert.That(derivative.Subtract(expected).Length).IsLessThan(2e-5);
                    i += 3;
                }
            }
        }

        if (key is "curved-g3" or "ruled-dampened")
        {
            var record = BrepConverter.ToRecord(BrepPrimitives.CreateSurfaceSheet(surface));
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02, maximumEdgeLength: .25)
            {
                UseStructuredFaceGrids = true,
            });
            await Assert.That(mesh.GetFacesWithTriangles(1).Single()).IsTrue();
        }
    }

    private static (BrepRecord Body, BrepEdgeId Edge) Sheet(double y, double[] heights, bool reversed = false, bool cubic = false)
    {
        var xs = cubic ? new[] { 0d, .15, .32, .7, 1 } : new[] { 0d, 1 };
        double[] knotsU = cubic ? [0, 0, 0, 0, .1, 1, 1, 1, 1] : [0, 0, 1, 1];
        var points = xs.SelectMany(x => heights.Select((height, i) => new Point3d(reversed ? 1 - x : x, y + i / 3d, height))).ToArray();
        var support = new BSplineSurface(cubic ? 3 : 1, 3, points, knotsU, [0, 0, 0, 0, 1, 1, 1, 1]);
        var body = BrepPrimitives.CreateSurfaceSheet(support);
        var edge = Array.FindIndex(body.Edges.ToArray(), candidate => Math.Abs(candidate.Curve.Evaluate(candidate.Interval.Midpoint).Y - y) < 1e-9);
        return (BrepConverter.ToRecord(body), new(edge));
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("boundary_blend_options", "TEDTOOLKIT_BOUNDARY_BLEND_OPTIONS_REFERENCE");
}
