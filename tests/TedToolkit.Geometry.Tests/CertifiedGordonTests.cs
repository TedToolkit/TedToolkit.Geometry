using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedGordonTests
{
    private static readonly Point3d[] Quad = [default, new(10, 0, 0), new(0, 10, 0), new(10, 10, 5)];
    private static readonly double[] CubicKnots = [0, 0, 0, 0, 1, 1, 1, 1];

    [Test]
    [Arguments("bilinear", 1e-6)]
    [Arguments("translated", 1e-6)]
    [Arguments("cubic", 1e-6)]
    [Arguments("multi-span", 1e-6)]
    [Arguments("deck", 1e-3)]
    public async Task Should_match_pinned_networks_and_bound_each_original_curve(string scenario, double tolerance)
    {
        var (u, v, originalPatch) = GetNetwork(scenario);
        var fit = BSplineSurface.CreateCertifiedGordonSurface(u, v, tolerance);
        var native = await LoftCircleMatchingTests.ReadNative();
        var diagnostics = native["gordon-" + scenario + "-bound"];
        var nativeBound = diagnostics[0];
        var surface = fit.Surface;
        var refitted = scenario == "deck";
        await Assert.That(fit.WasRefitted).IsEqualTo(refitted);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(tolerance);
        await Assert.That(nativeBound).IsLessThanOrEqualTo(tolerance);
        if (!refitted)
            await Assert.That(fit.DeviationBound).IsEqualTo(nativeBound).Within(5e-9);

        var strictNative = native["gordon-" + scenario];
        var row = strictNative;
        if (refitted && surface.ControlPointCountU != (int)diagnostics[1])
        {
            // The two interval certificates can accept a different refinement step.
            // Compare exact geometry at the same fitted grid and verify the tighter target separately.
            var coarse = native["gordon-deck-coarse-bound"];
            await Assert.That(surface.ControlPointCountU).IsEqualTo((int)coarse[1]);
            await Assert.That(surface.ControlPointCountV).IsEqualTo((int)coarse[2]);
            row = native["gordon-deck-coarse"];
        }
        var chart = surface.ActiveSurfaceBounds;
        await Assert.That(chart.Min.X).IsEqualTo(row[0]).Within(1e-11);
        await Assert.That(chart.Min.Y).IsEqualTo(row[1]).Within(1e-11);
        await Assert.That(chart.Max.X).IsEqualTo(row[2]).Within(1e-11);
        await Assert.That(chart.Max.Y).IsEqualTo(row[3]).Within(1e-11);
        var index = 4;
        foreach (var a in new[] { 0d, .137, .4002, .723, 1 })
            foreach (var b in new[] { 0d, .193, .4002, .834, 1 })
            {
                var uu = chart.U.Evaluate(a);
                var vv = chart.V.Evaluate(b);
                var actual = surface.Evaluate(uu, vv);
                var expected = new Point3d(row[index], row[index + 1], row[index + 2]);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(refitted ? 5e-8 : 1e-8)
                    .Because($"the Gordon surface should match the Rust fit on the same grid at ({a}, {b})");
                if (refitted)
                {
                    var strict = new Point3d(strictNative[index], strictNative[index + 1], strictNative[index + 2]);
                    await Assert.That(actual.OffsetFrom(strict).Length).IsLessThan(tolerance);
                }
                if (originalPatch is not null)
                    await Assert.That(actual.OffsetFrom(originalPatch.Evaluate(uu, vv)).Length).IsLessThan(1e-9);
                index += 3;
            }

        if (refitted)
        {
            foreach (var curve in u.Concat(v))
                for (var i = 0; i <= 8; i++)
                {
                    var point = curve.Evaluate(i / 8d);
                    await Assert.That(surface.TryDropPoint(point, out var foot)).IsTrue();
                    await Assert.That(foot.Distance).IsLessThanOrEqualTo(fit.DeviationBound + 1e-9);
                }
        }
        else
        {
            await CheckFamily(u, fit.ParametersV, constantU: false);
            await CheckFamily(v, fit.ParametersU, constantU: true);
        }

        if (scenario is "bilinear" or "translated")
        {
            var result = BrepOperations.CreateGordonSheet(ToRecords(u), ToRecords(v));
            var expected = native["gordon-" + scenario + "-sheet"];
            await Assert.That(result.Sheet.Faces.Length).IsEqualTo((int)expected[0]);
            await Assert.That(result.Sheet.Edges.Length).IsEqualTo((int)expected[1]);
            await Assert.That(result.Sheet.Vertices.Length).IsEqualTo((int)expected[2]);
            await Assert.That(result.DeviationBound).IsEqualTo(expected[3]).Within(5e-9);
            result.Sheet.ValidateTopology(requireMatchingTrimParameters: true);
            var body = BrepConverter.ToKernel(result.Sheet, validateTopology: true);
            await Assert.That(body.IsManifoldSolid).IsFalse();
            var centre = body.GetFace(new(0)).Surface.Evaluate(.5, .5);
            await Assert.That(centre.OffsetFrom(surface.Evaluate(.5, .5)).Length).IsLessThan(1e-9);
            if (scenario == "bilinear")
            {
                var mesh = BrepTessellator.TessellateAll(result.Sheet, new BrepTessellationOptions(.03, maximumEdgeLength: 2));
                await Assert.That(mesh.GetFacesWithTriangles(1).Single()).IsTrue();
            }
        }

        async Task CheckFamily(BSplineCurve[] family, IReadOnlyList<double> cross, bool constantU)
        {
            for (var i = 0; i < family.Length; i++)
                for (var j = 0; j <= 12; j++)
                {
                    var t = j / 12d;
                    var actual = constantU ? surface.Evaluate(cross[i], t) : surface.Evaluate(t, cross[i]);
                    await Assert.That(actual.OffsetFrom(family[i].Evaluate(t)).Length).IsLessThanOrEqualTo(fit.DeviationBound + 1e-9);
                }
        }
    }

    [Test]
    public async Task Should_name_missing_multiple_and_interior_endpoint_crossings()
    {
        var p = Quad.ToArray();
        p[3] = new(10, 10, 0);
        var first = new[] { Line(p[0], p[1]), Line(p[2], p[3]) };
        var last = new[] { Line(p[0], p[2]), Line(p[1], p[3]) };
        var native = (await LoftCircleMatchingTests.ReadNative())["gordon-refusals"];
        await CheckCrossings([last[0], Line(p[1], new(10, 5, 0))], 0);
        var multiple = new BSplineCurve(3, [new(5, 0, 0), new(5, -4, 0), new(5, 4, 0), new(5, 10, 0)], CubicKnots);
        await CheckCrossings([last[0], multiple, last[1]], 3);
        try
        {
            _ = BSplineSurface.CreateCertifiedGordonSurface(first, [last[0], Line(p[1], new(6, 10, 0))], 1e-6);
            throw new InvalidOperationException("An outer curve ending inside the other family should be refused.");
        }
        catch (GordonNetworkException failure)
        {
            await Assert.That(failure.Reason).IsEqualTo(GordonNetworkFailure.CrossingGap);
            await Assert.That(failure.UCurveIndex).IsEqualTo((int)native[6]);
            await Assert.That(failure.VCurveIndex).IsEqualTo((int)native[7]);
            await Assert.That(failure.DeviationBound.GetValueOrDefault()).IsEqualTo(native[8]).Within(1e-9);
        }
        await Assert.That(native[9..]).IsEquivalentTo(new[] { 1d, 1d, 1d, 1d });
        try
        {
            _ = BSplineSurface.CreateCertifiedGordonSurface([first[1], first[0]], last, 1e-6);
            throw new InvalidOperationException("Reversed family order should be refused.");
        }
        catch (GordonNetworkException failure)
        {
            await Assert.That(failure.Reason).IsEqualTo(GordonNetworkFailure.CrossingOrder);
        }
        await Assert.That(() => BSplineSurface.CreateCertifiedGordonSurface(first.AsSpan(0, 1), last)).Throws<ArgumentException>();
        var rational = new BSplineCurve(1, first[0].ControlPoints, first[0].Knots, [1, 2]);
        await Assert.That(() => BSplineSurface.CreateCertifiedGordonSurface([rational, first[1]], last)).Throws<NotSupportedException>();
        var equal = new BSplineCurve(1, first[0].ControlPoints, first[0].Knots, [2, 2]);
        var polynomial = BSplineSurface.CreateCertifiedGordonSurface([equal, first[1]], last);
        await Assert.That(polynomial.Surface.Weights.IsEmpty).IsTrue();
        await Assert.That(() => BSplineSurface.CreateCertifiedGordonSurface(first, last, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();

        async Task CheckCrossings(BSplineCurve[] second, int index)
        {
            try
            {
                _ = BSplineSurface.CreateCertifiedGordonSurface(first, second, 1e-6);
                throw new InvalidOperationException("The network should have refused its crossing count.");
            }
            catch (GordonNetworkException failure)
            {
                await Assert.That(failure.Reason).IsEqualTo(GordonNetworkFailure.CrossingCount);
                await Assert.That(failure.UCurveIndex).IsEqualTo((int)native[index]);
                await Assert.That(failure.VCurveIndex).IsEqualTo((int)native[index + 1]);
                await Assert.That(failure.CrossingCount).IsEqualTo((int)native[index + 2]);
            }
        }
    }

    private static (BSplineCurve[] U, BSplineCurve[] V, BSplineSurface? Patch) GetNetwork(string scenario)
    {
        switch (scenario)
        {
            case "bilinear":
            case "translated":
            {
                var offset = scenario == "translated" ? new Vector3d(1e5, -2e5, 3e4) : default;
                var p = Array.ConvertAll(Quad, q => q.Along(offset, 1));
                return ([Line(p[0], p[1]), Line(p[2], p[3])], [Line(p[0], p[2]), Line(p[1], p[3])],
                    BSplineSurface.CreateBilinear(p[0], p[1], p[2], p[3]));
            }
            case "cubic":
            {
                double[][] heights = [[0, 2, -1, 0], [1, -2, 3, 1]];
                var u = Enumerable.Range(0, 2).Select(y => new BSplineCurve(3,
                    Enumerable.Range(0, 4).Select(i => new Point3d(10d * i / 3, 10 * y, heights[y][i])).ToArray(), CubicKnots)).ToArray();
                return (u, new[] { 0d, .5, 1 }.Select(t => Line(u[0].Evaluate(t), u[1].Evaluate(t))).ToArray(), null);
            }
            case "multi-span":
            {
                var controls = new Point3d[24];
                for (var i = 0; i < 6; i++)
                    for (var j = 0; j < 4; j++)
                        controls[i * 4 + j] = new(2 * i, 3 * j, (i * 7 + j * 3) % 5 - 2);
                var patch = new BSplineSurface(3, 3, controls, [0, 0, 0, 0, 1d / 3, 2d / 3, 1, 1, 1, 1], CubicKnots);
                return (new[] { 0d, .3, .7, 1 }.Select(t => patch.CreateIsoCurveAtV(t)).ToArray(),
                    new[] { 0d, .25, .6, 1 }.Select(t => patch.CreateIsoCurveAtU(t)).ToArray(), patch);
            }
            default:
            {
                double[] x = [0, 10, 25, 40, 50], roof = [0, 6, 9, 7, 5], shoulder = [0, 2, 1, 4, 5];
                BSplineCurve Rail(double y, double[] heights) => BSplineCurve.Interpolate(
                    x.Select((at, i) => new Point3d(at, y, heights[i])).ToArray(), 3, SplineInterpolationParameterization.ChordLength);
                BSplineCurve Section(int i) => new(3, [new(x[i], 0, roof[i]), new(x[i], 3, roof[i] + 2),
                    new(x[i], 7, shoulder[i] + 2), new(x[i], 10, shoulder[i])], CubicKnots);
                return ([Rail(0, roof), Rail(10, shoulder)], [Section(0), Section(2), Section(4)], null);
            }
        }
    }

    private static BSplineCurve Line(Point3d a, Point3d b) => new LineSegment3d(a, b).ToBSplineCurve();

    private static CurveRecord[] ToRecords(BSplineCurve[] family) => Array.ConvertAll(family, CurveConverter.ToRecord);
}
