using System.Numerics;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class TessRayOrderingTests
{
    // Derived from ray.rs::Scene::front, prepared and choose, using the pinned Rust 1.99.1
    // small sort and ordered-run paths. These synthetic scenes have no saved native rows.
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
    public async Task Should_preserve_tied_visit_costs_on_short_and_cached_rays(int count, int fartherIndex, int tensorIndex)
    {
        var plane = Square(0);
        var faces = Enumerable.Repeat(plane, count).ToArray();
        if (fartherIndex >= 0)
            faces[fartherIndex] = Square(-1);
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
        var beforeSecondChart = prefix + planeVisit + 1;
        var secondIsTensor = tensorIndex == (fartherIndex == 0 ? 2 : 1);
        // A farther face pays one visit before the early break. Arbitration still charges all n.
        var far = fartherIndex >= 0 ? 1UL : 0UL;
        var full = prefix + (n - 1 - far) * planeVisit + tensorVisit + far + n;
        var expected = fartherIndex == 0
            ? new BrepRaySceneResult<int>(BrepRaySceneOutcome.Occluded, Depth: new(2, 2))
            : new BrepRaySceneResult<int>(BrepRaySceneOutcome.Unresolved);
        var origin = new Point3d(.25, .625, 2);
        var direction = new Vector3d(0, 0, -1);
        for (var pass = 0; pass < 2; pass++)
        {
            await Exhaust(beforeSecondChart + 16, secondIsTensor ? 0UL : 16UL);
            await Exhaust(beforeSecondChart + 19, secondIsTensor ? 3UL : 19UL);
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
