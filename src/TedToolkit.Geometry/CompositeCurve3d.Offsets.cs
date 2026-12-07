// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the untrimmed path of SmCompositeCurve::CreateOffsetsOfManyCurves, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The side of an offset relative to its source traversal and reference normal.</summary>
[Flags]
public enum CurveOffsetSide
{
    /// <summary>The side of the normal crossed with the traversal tangent.</summary>
    Left = 1,
    /// <summary>The side of the traversal tangent crossed with the normal.</summary>
    Right = 2,
    /// <summary>Generate separate offsets on both sides.</summary>
    Both = Left | Right,
}

/// <summary>How to fill an outside corner between adjacent offset segments.</summary>
public enum CurveOffsetCorner
{
    /// <summary>Extend the two endpoint tangents to their closest points.</summary>
    LinearExtension,
    /// <summary>Insert a circular arc centered on the source joint.</summary>
    Fillet,
    /// <summary>Clip the extensions at a plane perpendicular to the corner diagonal, one offset distance from the source joint.</summary>
    Chamfer,
    /// <summary>Continue the draft walls along their original supports until they meet. Available for directional extrusions.</summary>
    CurveExtension,
}

/// <summary>The geometry of a piece in an offset result.</summary>
public enum CurveOffsetPieceKind
{
    /// <summary>The directional offset of one segment.</summary>
    Segment,
    /// <summary>The extension from the preceding offset toward the corner.</summary>
    IncomingExtension,
    /// <summary>The circular transition.</summary>
    Fillet,
    /// <summary>The straight transition between two shortened extensions.</summary>
    Chamfer,
    /// <summary>The extension from the corner toward the following offset.</summary>
    OutgoingExtension,
    /// <summary>A line or polyline used when no requested corner piece has usable length.</summary>
    Fallback,
    /// <summary>The semicircle at the start of an open spline offset on both sides.</summary>
    StartCap,
    /// <summary>The semicircle at the end of an open spline offset on both sides.</summary>
    EndCap,
}

/// <summary>A composite and its requested offset sides.</summary>
/// <param name="Curve">The source composite.</param>
/// <param name="Sides">The requested side or sides, before a negative distance flips the choice.</param>
public readonly record struct CompositeOffsetRequest(CompositeCurve3d Curve, CurveOffsetSide Sides);

/// <summary>An interval in an original segment of an offset input.</summary>
/// <param name="SegmentIndex">The zero-based index within its composite.</param>
/// <param name="Interval">The retained original source domain or the endpoint that generated a corner or cap.</param>
/// <param name="Reversed">Whether the composite traverses that source in decreasing parameter order.</param>
public readonly record struct CurveOffsetSourceSpan(int SegmentIndex, ParameterInterval Interval, bool Reversed);

/// <summary>The source of an offset segment, outside corner, or end cap.</summary>
/// <param name="CompositeIndex">The zero-based index of the input composite request.</param>
/// <param name="Side">The actual offset side after applying the distance sign, or both for an end cap.</param>
/// <param name="Kind">The geometry of this piece.</param>
/// <param name="Source">The original segment, the segment preceding a corner, or the endpoint of an end cap.</param>
/// <param name="Following">The source endpoint following a corner, or null for a segment offset.</param>
public readonly record struct CurveOffsetProvenance(int CompositeIndex, CurveOffsetSide Side, CurveOffsetPieceKind Kind,
    CurveOffsetSourceSpan Source, CurveOffsetSourceSpan? Following = null);

/// <summary>An exact piece of a composite offset and its source information.</summary>
/// <param name="Curve">A directional offset or the exact spline geometry of a corner.</param>
/// <param name="Provenance">The original segments, source parameters, and actual offset side.</param>
public sealed record CompositeOffsetPiece(ICurve3d Curve, CurveOffsetProvenance Provenance)
{
    /// <summary>Fits the piece as a spline and carries its source information into the result.</summary>
    /// <param name="tolerance">A finite positive model-space deviation tolerance.</param>
    /// <param name="options">Optional fitting choices. Defaults retain exact corner splines.</param>
    /// <returns>The spline, its provenance, and the sampled deviation.</returns>
    public (BSplineCurve Curve, CurveOffsetProvenance Provenance, double MaximumSampledDeviation) ApproximateAsSpline(
        double tolerance, CurveApproximationOptions? options = null)
    {
        options ??= new(SplineRetention: SplineApproximationRetention.ReuseSource);
        var fit = Curve.ApproximateAsSpline(tolerance, options: options);
        if (fit.Curve is not BSplineCurve spline)
            throw new ArithmeticException("The piece could not be represented as a Cartesian B-spline.");
        return (spline, Provenance, fit.MaximumSampledDeviation);
    }
}

public sealed partial class CompositeCurve3d
{
    /// <summary>Creates untrimmed offsets and outside corner pieces for a collection of composites.</summary>
    /// <param name="requests">The composites and requested sides, in result grouping order.</param>
    /// <param name="normal">A finite nonzero reference normal for side selection and turn classification.</param>
    /// <param name="distance">The finite offset magnitude. A negative value swaps left and right requests.</param>
    /// <param name="corner">The outside corner construction.</param>
    /// <param name="tolerance">The positive minimum endpoint gap and retained length for corner pieces.</param>
    /// <returns>For each request, the segment offsets in traversal order, then the corner pieces in joint order.
    /// At a segment with both sides, the right offset precedes the left offset. An empty input returns no pieces.</returns>
    /// <remarks>
    /// Near-coincident natural endpoints or a declared closed composite include the closing joint. The pieces are untrimmed,
    /// so their traces can overlap or have gaps on the inside of a turn. Degenerate segment offsets are retained.
    /// A corner is considered only for a projected turn strictly between 1e-6 and π minus 1e-6 radians in magnitude.
    /// </remarks>
    /// <exception cref="ArgumentException">The normal or a composite reference is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance, tolerance, side choice, or corner kind is invalid.</exception>
    /// <exception cref="ArithmeticException">A required corner location or its geometry cannot be represented.</exception>
    public static CompositeOffsetPiece[] CreateUntrimmedOffsets(ReadOnlySpan<CompositeOffsetRequest> requests,
        Vector3d normal, double distance, CurveOffsetCorner corner = CurveOffsetCorner.LinearExtension, double tolerance = 1e-5)
    {
        if (!normal.TryNormalizeDirection(out var unitNormal))
            throw new ArgumentException("A finite nonzero normal is required.", nameof(normal));
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (corner is not (CurveOffsetCorner.LinearExtension or CurveOffsetCorner.Fillet or CurveOffsetCorner.Chamfer))
            throw new ArgumentOutOfRangeException(nameof(corner));

        var result = new List<CompositeOffsetPiece>();
        for (var i = 0; i < requests.Length; i++)
        {
            var (composite, sides) = requests[i];
            if (composite is null)
                throw new ArgumentException("Each request requires a composite.", nameof(requests));
            if (sides is not (CurveOffsetSide.Left or CurveOffsetSide.Right or CurveOffsetSide.Both))
                throw new ArgumentOutOfRangeException(nameof(requests), "The offset side is invalid.");
            if (distance < 0 && sides != CurveOffsetSide.Both)
                sides = sides == CurveOffsetSide.Left ? CurveOffsetSide.Right : CurveOffsetSide.Left;
            composite.CollectOffsets(i, sides, normal, unitNormal, Math.Abs(distance), corner, tolerance, result);
        }
        return result.ToArray();
    }

    private void CollectOffsets(int compositeIndex, CurveOffsetSide sides, Vector3d normal, Vector3d unitNormal, double distance,
        CurveOffsetCorner corner, double tolerance, List<CompositeOffsetPiece> result)
    {
        if (_segments.Length == 0)
            return;

        var right = (sides & CurveOffsetSide.Right) != 0 ? new OffsetCurve3d[_segments.Length] : null;
        var left = (sides & CurveOffsetSide.Left) != 0 ? new OffsetCurve3d[_segments.Length] : null;
        for (var i = 0; i < _segments.Length; i++)
        {
            var segment = _segments[i];
            var interval = _maps[i].Source;
            if (right is not null)
                right[i] = AddSegment(CurveOffsetSide.Right, distance);
            if (left is not null)
                left[i] = AddSegment(CurveOffsetSide.Left, -distance);

            OffsetCurve3d AddSegment(CurveOffsetSide side, double signedDistance)
            {
                var curve = new OffsetCurve3d(segment.Curve, normal, segment.Reversed ? -signedDistance : signedDistance);
                if (segment.Reversed)
                    curve = curve.Reverse();
                result.Add(new(curve, new(compositeIndex, side, CurveOffsetPieceKind.Segment, new(i, interval, segment.Reversed))));
                return curve;
            }
        }

        var start = Evaluate(DomainStart);
        var end = Evaluate(DomainEnd);
        var closed = IsClosed || HaveClosedOffsetEnds(start, end);
        var traces = (right ?? left)!;
        for (var i = closed ? 0 : 1; i < _segments.Length; i++)
        {
            var previous = i == 0 ? _segments.Length - 1 : i - 1;
            var incoming = traces[previous].GetProjectedTraversalDirection(traces[previous].DomainEnd, SplineKnotSide.Left);
            var outgoing = traces[i].GetProjectedTraversalDirection(traces[i].DomainStart, SplineKnotSide.Right);
            var angle = Math.Atan2(unitNormal.Dot(incoming.Cross(outgoing)), incoming.Dot(outgoing));
            const double angularTolerance = 1e-6;
            if (!(angularTolerance < Math.Abs(angle) && Math.Abs(angle) < Math.PI - angularTolerance))
                continue;
            var selected = angle > 0 ? right : left;
            if (selected is null)
                continue;
            var first = selected[previous].EvaluateWithDerivative(selected[previous].DomainEnd, SplineKnotSide.Left);
            var second = selected[i].EvaluateWithDerivative(selected[i].DomainStart, SplineKnotSide.Right);
            if (second.Point.OffsetFrom(first.Point).Length < tolerance)
                continue;

            var before = _segments[previous];
            var after = _segments[i];
            var endParameter = before.Reversed ? before.Curve.DomainStart : before.Curve.DomainEnd;
            var startParameter = after.Reversed ? after.Curve.DomainEnd : after.Curve.DomainStart;
            var vertex = before.Curve.Evaluate(endParameter, before.Reversed ? SplineKnotSide.Right : SplineKnotSide.Left);
            var provenance = new CurveOffsetProvenance(compositeIndex, angle > 0 ? CurveOffsetSide.Right : CurveOffsetSide.Left,
                CurveOffsetPieceKind.Fallback, new(previous, new(endParameter), before.Reversed), new(i, new(startParameter), after.Reversed));
            AddOffsetCorner(first, second, vertex, corner, distance, tolerance, provenance, result);
        }
    }

    private static bool HaveClosedOffsetEnds(Point3d start, Point3d end) =>
        end.OffsetFrom(start).Length < 1e-12 * (1 + start.MaximumMagnitude);
}
