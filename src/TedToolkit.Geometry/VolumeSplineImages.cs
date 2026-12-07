namespace TedToolkit.Geometry;

internal static class VolumeSplineImages
{
    internal static bool TryReadHomogeneousMap(VolumeMap3d map, ReadOnlySpan<HomogeneousPoint3d> controls,
        VolumeInputSpace inputSpace, out Transform3d transform)
    {
        // An affine volume applies directly to the numerators, including controls at infinity.
        if (map is AffineVolume)
            return map.TryGetSplineAffine([], inputSpace, out transform);
        transform = default;
        return TryReadPositiveControls(controls, out var points, out _) &&
            map.TryGetSplineAffine(points, inputSpace, out transform);
    }

    internal static bool TryReadPositiveControls(ReadOnlySpan<HomogeneousPoint3d> controls, out Point3d[] points,
        out double[] weights)
    {
        points = new Point3d[controls.Length];
        weights = new double[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var (numerator, weight) = controls[i];
            if (!(weight > 0))
                return false;
            var point = numerator.Divide(weight).AsPoint();
            if (!point.IsFinite)
                return false;
            points[i] = point;
            weights[i] = weight;
        }
        return true;
    }
}
