// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the square and interior sites from solidcore-tess/src/mesher/cdt.rs::refine_sag_evaluates_each_interior_edge_once.

using TedToolkit.Geometry.Tess;
using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SurfaceChartRefinementProbeCachingTests
{
    /// <summary>Reuses midpoint geometry across refinement and diagnostic passes while retaining the size-call order.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_size_call_sequence_and_reuse_interior_midpoint_samples(bool split)
    {
        List<Point2d> parameters = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
        for (var i = 1; i <= 3; i++)
            for (var j = 1; j <= 3; j++)
                parameters.Add(new(i * .25, j * .25));
        int[][] rings = [[0, 1, 2, 3]];
        HashSet<Side> fixedSides = [Side.Of(0, 1), Side.Of(1, 2), Side.Of(2, 3), Side.Of(3, 0)];
        var initial = Triangulate(parameters.ToList(), rings) ?? throw new InvalidOperationException("The square could not be triangulated.");
        var held = parameters.Take(4).Select(point => new Point3d(point.X, point.Y, 0)).ToArray();
        var target = new Point2d(.625, .5);
        var stable = new Point2d(.25, .375);
        var sizeCalls = new List<Point2d>();
        var options = new BrepTessellationOptions(.001) { MaximumEdgeLengthAt = LengthAt };
        var plane = BSplineSurface.CreatePlanePatch(Frame3d.Identity, new Bounds2d(0, 0, 1, 1));
        var face = new BrepFace(plane, []);
        var refinement = new SurfaceChartRefinement(face, new(double.PositiveInfinity, new(1, 1)), options, 0);

        var result = refinement.Run(parameters, held, rings, requestSplit: null, poleCandidates: null, keepVertexParameters: true);

        var final = result.VertexParameters ?? throw new InvalidOperationException("The refinement did not retain its chart.");
        var initialCalls = Midpoints(initial, parameters);
        var finalCalls = Midpoints(result.Triangles, final);
        Point2d[] expected = split ? [.. initialCalls, .. finalCalls, .. finalCalls] : [.. finalCalls, .. finalCalls];
        await Assert.That(initialCalls.Contains(target) && initialCalls.Contains(stable)).IsTrue();
        await Assert.That(finalCalls.Contains(target)).IsEqualTo(!split);
        await Assert.That(sizeCalls.Count(point => point == stable)).IsEqualTo(split ? 3 : 2);
        await Assert.That(sizeCalls.SequenceEqual(expected)).IsTrue();

        var evaluations = new List<Point2d>();
        var cache = new SurfaceChartRefinement.MidpointSampleCache(point =>
        {
            evaluations.Add(point);
            return new(new(point.X, point.Y, 0), new Vector3d(0, 0, 1));
        });
        foreach (var midpoint in expected)
            _ = cache.Read(midpoint);
        await Assert.That(evaluations.SequenceEqual(expected.Distinct())).IsTrue();
        await Assert.That(evaluations.Count(point => point == stable)).IsEqualTo(1);

        await Assert.That(result.Diagnostic.HasValue).IsFalse();
        await Assert.That(initial.Length).IsEqualTo(20);
        await Assert.That(initialCalls.Length).IsEqualTo(28);
        await Assert.That(result.Triangles.Length).IsEqualTo(split ? 22 : 20);
        await Assert.That(finalCalls.Length).IsEqualTo(split ? 31 : 28);
        await Assert.That(result.InteriorPoints.Length).IsEqualTo(split ? 10 : 9);
        await Assert.That(final.Take(parameters.Count).SequenceEqual(parameters)).IsTrue();
        if (split)
            await Assert.That(final[^1]).IsEqualTo(target);

        var incidence = ReadSides(result.Triangles).ToLookup(side => side);
        await Assert.That(incidence.Count(side => side.Count() == 1)).IsEqualTo(4);
        await Assert.That(incidence.All(side => side.Count() == (fixedSides.Contains(side.Key) ? 1 : 2))).IsTrue();
        await Assert.That(result.Triangles.Sum(triangle => Area(triangle, final))).IsEqualTo(1d).Within(1e-12);

        double LengthAt(Point3d point)
        {
            var uv = new Point2d(point.X, point.Y);
            sizeCalls.Add(uv);
            return split && uv == target ? .1 : double.PositiveInfinity;
        }

        Point2d[] Midpoints(ChartTriangle[] triangles, IReadOnlyList<Point2d> vertices) =>
            ReadSides(triangles).Where(side => !fixedSides.Contains(side)).Distinct()
                .Select(side => new Point2d((vertices[side.A].X + vertices[side.B].X) * .5,
                    (vertices[side.A].Y + vertices[side.B].Y) * .5)).ToArray();
    }

    /// <summary>Continues evaluating new midpoints after the per-face cache reaches its storage limit.</summary>
    [Test]
    public async Task Should_reuse_saved_midpoints_and_evaluate_new_ones_at_the_cache_limit()
    {
        const int limit = 4096;
        var evaluations = 0;
        var cache = new SurfaceChartRefinement.MidpointSampleCache(point =>
        {
            evaluations++;
            return new(new(point.X, point.Y, 0), null);
        });

        for (var i = 0; i < limit; i++)
            _ = cache.Read(new(i, 0));
        var atLimit = cache.Read(new(limit, 0));
        var replay = cache.Read(new(limit, 0));
        var saved = cache.Read(new(0, 0));

        await Assert.That(atLimit.Position).IsEqualTo(new Point3d(limit, 0, 0));
        await Assert.That(replay).IsEqualTo(atLimit);
        await Assert.That(saved.Position).IsEqualTo(default(Point3d));
        await Assert.That(evaluations).IsEqualTo(limit + 2);
    }

    private static IEnumerable<Side> ReadSides(IEnumerable<ChartTriangle> triangles) =>
        triangles.SelectMany(triangle => new[] { triangle.GetSide(0), triangle.GetSide(1), triangle.GetSide(2) });

    private static double Area(ChartTriangle triangle, IReadOnlyList<Point2d> vertices)
    {
        var (a, b, c) = (vertices[triangle.A], vertices[triangle.B], vertices[triangle.C]);
        return .5 * Math.Abs((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X));
    }
}
