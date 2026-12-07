namespace TedToolkit.Geometry.Tests.ValidationSpatialIndexTests;

internal sealed class CandidateSearchTests
{
    /// <summary>Matches SolidCore's candidate ordinals and retains boxes with unknown bounds.</summary>
    [Test]
    public async Task Should_match_the_native_point_and_box_queries_in_original_order()
    {
        var native = await ValidationGapReference.Read();
        var boxes = new Bounds3d?[33];
        for (var i = 0; i < boxes.Length; i++)
        {
            var x = (32 - i) * .25;
            boxes[i] = i is 3 or 25 ? null : new(x, -1, 0, x + .25, 1, 0);
        }
        var index = new ValidationSpatialIndex(boxes);

        await Assert.That(index.NearPoint(new(4.5, 0, 0), .25).SequenceEqual(native["search-point"].Select(x => (int)x))).IsTrue();
        await Assert.That(index.Overlapping(new(4, 0, .25, 5, 0, .25), .25)
            .SequenceEqual(native["search-box"].Select(x => (int)x))).IsTrue();
        await Assert.That(index.NearPoint(default, double.NaN).SequenceEqual(native["search-invalid"].Select(x => (int)x))).IsTrue();
    }

    /// <summary>Accepts finite bounds whose aggregate width exceeds the representable double range.</summary>
    [Test]
    public async Task Should_match_the_native_result_when_the_tree_width_overflows()
    {
        var native = (await ValidationGapReference.Read())["search-overflow"];
        var boxes = Enumerable.Range(-8, 17).Select(i => (Bounds3d?)new Bounds3d(new(i == 0 ? double.MaxValue : i / 8d * double.MaxValue, 0, 0)))
            .ToArray();
        var candidates = new ValidationSpatialIndex(boxes).NearPoint(new(double.MaxValue, 0, 0), double.MaxValue);
        await Assert.That(candidates.SequenceEqual(native.Select(x => (int)x))).IsTrue();
    }

    /// <summary>Retains every point that satisfies the native strict squared-distance test.</summary>
    [Test]
    public async Task Should_never_prune_a_strict_distance_match_at_extreme_coordinates()
    {
        double[] values = [0, double.Epsilon, 1e-300, 1e-7, 1, double.BitIncrement(1), 1e100, 1e300, double.MaxValue,
            double.PositiveInfinity, double.NaN];
        var points = values.SelectMany(v => new Point3d[] { new(v, 0, 0), new(-v, v, v) }).ToArray();
        var index = new ValidationSpatialIndex(points.Select(p => (Bounds3d?)new Bounds3d(p)).ToArray());
        foreach (var point in points)
        foreach (var tolerance in values)
        {
            var candidates = index.NearPoint(point, tolerance);
            await Assert.That(candidates.SequenceEqual(candidates.Order())).IsTrue();
            for (var i = 0; i < points.Length; i++)
                if (points[i].OffsetFrom(point).LengthSquared < tolerance * tolerance)
                    await Assert.That(candidates).Contains(i);
        }
    }
}

internal static class ValidationGapReference
{
    internal static Task<IReadOnlyDictionary<string, double[]>> Read() =>
        SolidCoreReference.ReadObservations("validation_gap_bounds", "TEDTOOLKIT_VALIDATION_GAP_BOUNDS_REFERENCE");
}
