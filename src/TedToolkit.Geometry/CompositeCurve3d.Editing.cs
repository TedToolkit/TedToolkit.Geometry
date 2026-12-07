// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts CompositeCurve::set_segment and CompositeCurve::transform in SolidCore. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class CompositeCurve3d
{
    /// <summary>Returns a composite with one segment replaced and the consecutive parameter domains rebuilt.</summary>
    /// <param name="segmentIndex">The zero-based index of the segment to replace.</param>
    /// <param name="segment">The replacement geometry, traversal direction, and optional outgoing gap.</param>
    /// <remarks>Changing the source curve or traversal direction clears the preceding segment's stored gap.</remarks>
    /// <exception cref="ArgumentException">The replacement curve, bounds or gap is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The segment index is outside the chain.</exception>
    /// <exception cref="ArithmeticException">The new parameter grid cannot be represented.</exception>
    public CompositeCurve3d WithSegment(int segmentIndex, CompositeCurveSegment segment)
    {
        _ = GetMap(segmentIndex);
        var existing = _segments[segmentIndex];
        if (existing == segment)
            return this;

        var segments = (CompositeCurveSegment[])_segments.Clone();
        segments[segmentIndex] = segment;
        var preceding = segmentIndex == 0 ? IsClosed ? segments.Length - 1 : -1 : segmentIndex - 1;
        if (preceding >= 0 && preceding != segmentIndex &&
            (!Equals(existing.Curve, segment.Curve) || existing.Reversed != segment.Reversed))
            segments[preceding] = segments[preceding] with { GapToNext = null };
        return new(segments, IsClosed);
    }

    /// <summary>Applies a spatial affine mapping to every segment while retaining the traversal and parameter grid.</summary>
    /// <param name="transform">The finite affine mapping.</param>
    /// <returns>The transformed composite and original stored gap metadata.</returns>
    /// <exception cref="ArgumentException">The affine mapping is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A transformed definition exceeds the finite range.</exception>
    public CompositeCurve3d Transform(Transform3d transform)
    {
        if (!transform.Origin.IsFinite || !transform.XAxis.IsFinite || !transform.YAxis.IsFinite || !transform.ZAxis.IsFinite)
            throw new ArgumentException("The affine mapping must have finite components.", nameof(transform));
        return transform == Transform3d.Identity ? this : TransformSegments(transform, 0);
    }

    private CompositeCurve3d TransformSegments(Transform3d transform, int depth)
    {
        if (depth >= GeometryNesting.MaximumDepth)
            throw new ArgumentException("The composite geometry is nested too deeply.");
        var segments = new CompositeCurveSegment[_segments.Length];
        for (var i = 0; i < segments.Length; i++)
        {
            var segment = _segments[i];
            var curve = segment.Curve is CompositeCurve3d child
                ? child.TransformSegments(transform, depth + 1) : Brep.MapCurve(segment.Curve, transform);
            segments[i] = segment with { Curve = curve };
        }
        return new(this, segments);
    }

    private CompositeCurve3d(CompositeCurve3d source, CompositeCurveSegment[] segments)
    {
        foreach (var segment in segments)
            GeometryDepth = Math.Max(GeometryDepth, GeometryNesting.Include(segment.Curve, nameof(segments)));
        _segments = segments;
        _boundaries = source._boundaries;
        _maps = source._maps;
        IsClosed = source.IsClosed;
    }
}
