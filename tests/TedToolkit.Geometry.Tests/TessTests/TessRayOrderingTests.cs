using System.Numerics;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class TessRayOrderingTests
{
    // Derived from ray.rs::Scene::front, prepared and choose, using the pinned Rust 1.99.1
    // ipnsort paths. These synthetic scenes have no saved native rows.
    [Test]
    [Arguments(16, -1, 1)]
    [Arguments(17, -1, 1)]
    [Arguments(18, 17, 1)]
    [Arguments(20, 3, 1)]
    [Arguments(21, 3, 1)]
    [Arguments(32, 3, 1)]
    [Arguments(32, 0, 2)] // A drop followed by equal depths cannot reverse the whole run.
    [Arguments(33, -1, 1)]
    [Arguments(65, 64, 1)]
    [Arguments(65, -1, 64)] // The second plane still needs all 64 units.
    public Task Should_preserve_tied_visit_costs_on_short_and_cached_rays(int count, int fartherIndex, int tensorIndex)
    {
        var heights = new double[count];
        if (fartherIndex >= 0)
            heights[fartherIndex] = -1;
        return CheckVisits(heights, tensorIndex, fartherIndex == 0 ? tensorIndex - 1 : tensorIndex);
    }

    [Test]
    // At 33, the first pivot is the middle sample of 0, 16, 28. With a longer
    // right partition the repeated pivot instead moves to the end of the tie.
    [Arguments(33, 3, 16, 0)]
    [Arguments(33, 0, 16, 0)] // One strict drop followed by ties cannot reverse the run.
    [Arguments(34, 3, 2, 1)]
    [Arguments(34, 3, 17, 32)]
    [Arguments(63, 3, 28, 0)]
    // At 64 the outer samples are the medians of three groups of three.
    [Arguments(64, 3, 36, 0)]
    [Arguments(65, 36, 32, 0)]
    [Arguments(65, 3, 37, 63)]
    public Task Should_visit_unsorted_ties_in_the_native_partition_order(int count, int fartherIndex, int tensorIndex,
        int precedingPlanes)
    {
        var heights = new double[count];
        heights[fartherIndex] = -1;
        return CheckVisits(heights, tensorIndex, precedingPlanes);
    }

    [Test]
    public Task Should_partition_the_nearer_group_before_visiting_a_farther_pivot()
    {
        // The pivot at index 63 has 43 nearer faces. Their first two visits are 31 and 4.
        var heights = Enumerable.Range(0, 65).Select(i => i % 3 == 0 ? -1d : 0d).ToArray();
        return CheckVisits(heights, tensorIndex: 4, precedingPlanes: 1);
    }

    [Test]
    public Task Should_reverse_a_strictly_decreasing_depth_run_and_stop_after_the_nearest_hit()
    {
        var heights = Enumerable.Range(0, 33).Select(i => (i - 32) / 32d).ToArray();
        return CheckVisits(heights, tensorIndex: 32, precedingPlanes: 0);
    }

    private static async Task CheckVisits(double[] heights, int tensorIndex, int precedingPlanes)
    {
        var count = heights.Length;
        var plane = Square(0);
        var faces = heights.Select(z => z == 0 ? plane : Square(z)).ToArray();
        var surface = new SplineSurfaceRecord(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1], []);
        var tensor = plane.Faces[0] with { Plane = null, Surface = surface, ModeledDomain = new(0, 0, 1, 1) };
        faces[tensorIndex] = plane with { Faces = [tensor] };

        var n = (ulong)count;
        var work = n + (n - 1) * 64 + 56; // world_bounds for planes and one 2x2 spline.
        var ok = BrepRayScene<int>.TryPrepare(faces[0], [37], faces.AsSpan(1), ref work, out var scene, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(work).IsEqualTo(0UL);

        // Each face pays for one visit, its chart, four 23-unit trims and a 528-unit tile proof.
        // The spline chart starts with 16 for the grid then 4 per knot vector validation or scan.
        const ulong planeVisit = 1 + 64 + 4 * 23 + 528;
        const ulong tensorVisit = 1 + 16 + 6 * 4 + 4 * 23 + 528;
        var prefix = n * (8UL + (ulong)BitOperations.Log2((uint)count) + 2);
        var beforeTensor = prefix + (ulong)precedingPlanes * planeVisit + 1;
        // Only the first farther face pays a visit before the break. Arbitration still charges all n.
        var nearest = (ulong)heights.Count(z => z == 0);
        var full = prefix + (nearest - 1) * planeVisit + tensorVisit + (nearest < n ? 1UL : 0UL) + n;
        var expected = heights[0] < 0
            ? new BrepRaySceneResult<int>(BrepRaySceneOutcome.Occluded, Depth: new(2, 2))
            : new BrepRaySceneResult<int>(BrepRaySceneOutcome.Unresolved);
        var origin = new Point3d(.25, .625, 2);
        var direction = new Vector3d(0, 0, -1);
        for (var pass = 0; pass < 2; pass++)
        {
            if (precedingPlanes > 1)
            {
                await Exhaust(prefix + planeVisit + 1 + 16, 16);
                await Exhaust(prefix + planeVisit + 1 + 19, 19);
            }
            await Exhaust(beforeTensor + 16, 0);
            await Exhaust(beforeTensor + 19, 3);
            await Exhaust(full - 1, n - 1);

            work = full;
            ok = scene!.TryFront(origin, direction, 0, 4, ref work, out var result, out error);
            await Assert.That(ok).IsTrue();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
            await Assert.That(work).IsEqualTo(0UL);
            await Assert.That(result).IsEqualTo(expected);
        }

        async Task Exhaust(ulong initial, ulong remaining)
        {
            var budget = initial;
            var complete = scene!.TryFront(origin, direction, 0, 4, ref budget, out _, out var failure);
            await Assert.That(complete).IsFalse();
            await Assert.That(failure).IsEqualTo(BrepRaySceneError.ProofWorkExhausted);
            await Assert.That(budget).IsEqualTo(remaining).Because($"initial work {initial}");
        }
    }

    private static BrepRecord Square(double z) => BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(
        new PlanarSurface3d(new(0, 0, z), new(1, 0, 0), new(0, 1, 0)), new(0, 0, 1, 1)));
}
