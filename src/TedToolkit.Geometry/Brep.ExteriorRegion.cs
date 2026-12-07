// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the unbounded-region ray search in SolidCore's topology/brep/p9.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Infers the unbounded region from the first contact of a ray fired from outside the body.</summary>
    /// <param name="cancellationToken">Cancels the target selection and ray search.</param>
    /// <returns>The inferred region ID, or null if no contact resolves the outside region.</returns>
    /// <remarks>When the body has only one region, that region is returned directly. In a partitioned body,
    /// the inferred ID may differ from the region currently marked exterior.</remarks>
    /// <exception cref="OperationCanceledException">The search was canceled.</exception>
    public BrepRegionId? InferExteriorRegion(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (_regions.Length <= 1)
            return _regions.Length == 1 ? new(0) : null;

        try
        {
            var zone = Math.Max(Tolerance, RayEffectiveZero);
            var geometry = PrepareRaySearch(zone);
            var bounds = geometry.Bounds;
            if (!bounds.IsValid)
                return null;

            var floor = 32 * (zone + (Math.BitIncrement(1) - 1) *
                Math.Max(bounds.Min.MaximumMagnitude, bounds.Max.MaximumMagnitude));
            var extent = bounds.Size;
            Vector3d step = new(Math.Max(floor, extent.X / 2), Math.Max(floor, extent.Y / 2), Math.Max(floor, extent.Z / 2));
            var upper = bounds.Max.Along(step, 1);
            var lower = bounds.Min.Along(step, -1);
            Point3d? target = null;
            var distance = double.PositiveInfinity;
            var rank = int.MaxValue;

            ReadOnlySpan<double> stations = [.12345, .34567, .56789, .78912, .86571];
            for (var i = 0; i < _edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = _edges[i];
                var uses = GetRadialEdgeUses(new(i));
                var seam = uses.Length == 2 && uses[0].Face == uses[1].Face;
                var candidateRank = (edge.Tolerance > 1.01 * Tolerance ? 1 : 0) + (seam ? 2 : 0);
                if (candidateRank > rank)
                    continue;
                foreach (var station in stations)
                {
                    var point = edge.Curve.Evaluate(edge.Interval.Evaluate(station));
                    var toUpper = point.OffsetFrom(upper).Length;
                    if (!double.IsFinite(toUpper) || candidateRank == rank && toUpper >= distance)
                        continue;
                    target = point;
                    rank = candidateRank;
                    distance = toUpper;
                }
            }

            if (target is { } nearest && Fire(upper, nearest) is { } inferred)
                return inferred;
            if (_edges.Length > 0)
            {
                var first = _edges[0];
                if (Fire(upper, first.Curve.Evaluate(first.Interval.Evaluate(.789))) is { } upperHit)
                    return upperHit;
                if (Fire(lower, first.Curve.Evaluate(first.Interval.Evaluate(.189))) is { } lowerHit)
                    return lowerHit;
            }
            for (var i = 0; i < _faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (TryGetFaceInteriorPoint(new(i), out var sample) &&
                    (Fire(upper, sample.Point) ?? Fire(lower, sample.Point)) is { } faceHit)
                    return faceHit;
            }
            return null;

            BrepRegionId? Fire(Point3d start, Point3d aim)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!aim.OffsetFrom(start).TryNormalizeDirection(out var direction))
                    return null;
                var ray = FireRay(new(start, direction), zone, null, geometry);
                return ray.Hit.HasValue ? ray.Region : null;
            }
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private Brep WithSplitExterior(BrepRegionId exterior)
    {
        var former = Array.FindIndex(_regions, region => region.IsExterior);
        if (former == exterior.Index)
            return this;
        if (former < 0)
            throw new InvalidOperationException("The split body has no previous exterior region.");
        var regions = (BrepRegion[])_regions.Clone();
        var outside = regions[exterior.Index];
        var previous = regions[former];
        regions[former] = new(false, previous.Shells.ToArray(), outside.IsVoid);
        regions[exterior.Index] = new(true, outside.Shells.ToArray());
        return new(_vertices, _edges, _loops, _faces, _shells, regions, _authoredRadialUses, tolerance: Tolerance);
    }
}
