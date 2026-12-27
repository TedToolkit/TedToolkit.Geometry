// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::runs_back_through_nothing,
// crossing_verdict and crosses_the_face to polynomial prismatic sheets.

namespace TedToolkit.Geometry;

/// <summary>The relationship between the added strip and the face that it extends.</summary>
public enum SheetExtensionReturnStatus
{
    /// <summary>The split or contact test was unavailable, including when there was no proposed body.</summary>
    SelfCrossingUnchecked,

    /// <summary>The two supports are separated away from the selected seam.</summary>
    Clear,

    /// <summary>An interior transverse crossing was established away from the original boundary.</summary>
    Crossing,
}

public sealed partial class Brep
{
    /// <summary>Checks whether a continuation runs back through its original sheet.</summary>
    /// <param name="edge">The original outer side used to produce the extension.</param>
    /// <param name="result">The result of growing this sheet at that side.</param>
    /// <param name="continuation">The continuation requested by the caller.</param>
    /// <param name="cancellationToken">Cancels the profile subdivision or intersection search.</param>
    /// <returns>A separation proof, a transverse crossing, or an explicit unresolved result.</returns>
    /// <remarks>For a right prism in any spatial orientation, the full-height meeting test reduces
    /// to the two planar profiles at one end. Separating control hulls and a monotone join certify
    /// clearance. Straight profile pieces admit an exact cut into strips. Other unresolved contacts
    /// require a face split and retain the proposed sheet with the unchecked outcome.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The selected edge or continuation is invalid.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public SheetExtensionReturnStatus CheckSheetExtensionReturn(BrepEdgeId edge, BrepSheetExtension result,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        RequireEdgeForQuery(edge);
        if (continuation is not (CertifiedSurfaceContinuation.Natural or CertifiedSurfaceContinuation.Tangent or
            CertifiedSurfaceContinuation.Curvature or CertifiedSurfaceContinuation.Ruled))
            throw new ArgumentOutOfRangeException(nameof(continuation));

        const SheetExtensionReturnStatus open = SheetExtensionReturnStatus.SelfCrossingUnchecked;
        if (result.Status != CertifiedSurfaceExtensionStatus.Extended || result.Body is not { } grown ||
            _faces.Length != 1 || grown._faces.Length != 1 || _edges.Length != 4 || grown._edges.Length != 4 ||
            !IsOrientedSheet || !grown.IsOrientedSheet || result.UnprovedMovedPieces != 0)
            return open;

        var face = _faces[0];
        var after = grown._faces[0];
        if (face.Plane is { } plane && plane.Equals(after.Plane))
            return SheetExtensionReturnStatus.Clear;
        if (face.SurfaceLabel is not null || after.SurfaceLabel is not null || face.Loops.Length != 1 ||
            after.Loops.Length != 1 || face.Surface.ActiveSurfaceBounds != face.NurbsForm.ActiveSurfaceBounds ||
            after.Surface.ActiveSurfaceBounds != after.NurbsForm.ActiveSurfaceBounds)
            return open;

        try
        {
            var (support, sides) = ReadSplineSheetSides();
            var (continued, _) = grown.ReadSplineSheetSides();
            var index = Array.FindIndex(sides, candidate => candidate.Trim.Edge == edge);
            if (index < 0)
                return open;
            var selected = sides[index];
            if (!selected.FixedU)
            {
                support = support.SwapUV();
                continued = continued.SwapUV();
            }
            var atStart = selected.Side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV;
            if (continuation == CertifiedSurfaceContinuation.Ruled &&
                HasSeparatedRationalRunout(support, continued, atStart, cancellationToken))
                return SheetExtensionReturnStatus.Clear;
            if (!IsPrismaticContinuation(support, continued, atStart, cancellationToken))
                return open;

            var section = support.CreateIsoCurveAtV(support.DomainV.Start);
            var added = atStart ? new ParameterInterval(continued.DomainU.Start, section.DomainStart)
                : new ParameterInterval(section.DomainEnd, continued.DomainU.End);
            var strip = continued.CreateIsoCurveAtV(continued.DomainV.Start, added);
            if (atStart)
            {
                // Normalize only the two section curves. Reversing the source
                // and extended charts about different sums would move the seam.
                section = section.Reverse();
                strip = strip.Reverse();
            }
            var tol = Math.Max(10 * Math.Max(Tolerance, grown.Tolerance), 1e-7 * grown.GetBounds().Size.Length);
            if (IsStripSeparate(section, strip, tol, cancellationToken))
                return SheetExtensionReturnStatus.Clear;

            // A common generator of two intersecting straight profile segments
            // is the exact cut edge. Its middle is also the surface witness.
            if (section.Degree == 1 && strip.Degree == 1 && HasStripCrossing(section, strip, support, tol, cancellationToken))
                return SheetExtensionReturnStatus.Crossing;
        }
        catch (Exception failure) when (failure is NotSupportedException or ArithmeticException)
        {
            cancellationToken.ThrowIfCancellationRequested();
        }
        return open;
    }

    // The grown chart must keep every original knot except the end clamp
    // copy consumed at the joint, together with all original control rows.
    private static bool IsPrismaticContinuation(BSplineSurface source, BSplineSurface grown, bool atStart,
        CancellationToken token)
    {
        if (source.DegreeU != grown.DegreeU || source.KnotsU[0] != source.DomainU.Start ||
            source.KnotsU[^1] != source.DomainU.End || grown.KnotsU[^1] != grown.DomainU.End ||
            grown.KnotsU[0] != grown.DomainU.Start ||
            source.KnotsV[0] != source.DomainV.Start || source.KnotsV[^1] != source.DomainV.End ||
            grown.ControlPointCountU != source.ControlPointCountU + source.DegreeU ||
            !source.Weights.IsEmpty || !grown.Weights.IsEmpty || source.DegreeV != 1 || grown.DegreeV != 1 ||
            source.ControlPointCountV != 2 || grown.ControlPointCountV != 2 || !source.KnotsV.SequenceEqual(grown.KnotsV))
            return false;

        var count = source.ControlPoints.Length;
        var offset = atStart ? 2 * source.DegreeU : 0;
        var active = atStart ? grown.KnotsU[(source.DegreeU + 1)..] : grown.KnotsU[..^(source.DegreeU + 1)];
        var old = atStart ? source.KnotsU[1..] : source.KnotsU[..^1];
        if (!old.SequenceEqual(active) || !source.ControlPoints.SequenceEqual(grown.ControlPoints.Slice(offset, count)) ||
            !(atStart ? grown.DomainU.Start < source.DomainU.Start : grown.DomainU.End > source.DomainU.End))
            return false;

        // A section crossing supplies a whole transverse cut only when
        // every ruling translates the same planar profile by the same vector.
        // Use the exact pole coordinates to rule out tiny shears.
        var net = grown.ControlPoints;
        var height = RunoutVector(net[1], net[0]);
        if (height.X.IsZero && height.Y.IsZero && height.Z.IsZero)
            return false;
        for (var i = 2; i < net.Length; i += 2)
        {
            if ((i & 255) == 0)
                token.ThrowIfCancellationRequested();
            if (RunoutVector(net[i + 1], net[i]) != height || !RunoutProduct(height, RunoutVector(net[i], net[0])).IsZero)
                return false;
        }
        return true;
    }

    private static bool IsStripSeparate(BSplineCurve original, BSplineCurve strip, double tolerance, CancellationToken token)
    {
        var stripRange = new ParameterInterval(strip.DomainStart, strip.DomainEnd);
        if (!strip.TryGetCertifiedPieceBounds(stripRange, out var far) ||
            !strip.TryGetSpanDerivativeEnclosure(strip.Degree, stripRange, 1, out var drift, out _))
            return false;

        // At the shared generator the hulls necessarily meet. A strictly monotone
        // coordinate continuing across the joint separates the adjacent open pieces.
        var budget = 2048;
        for (var i = original.Degree; i < original.ControlPoints.Length; i++)
        {
            var a = original.Knots[i];
            var b = original.Knots[i + 1];
            if (a < b && !Prove(i, new(a, b), 0))
                return false;
        }
        return true;

        bool Prove(int span, ParameterInterval range, int depth)
        {
            token.ThrowIfCancellationRequested();
            if (--budget < 0 || !original.TryGetCertifiedPieceBounds(range, out var box))
                return false;
            if (box.Max.X + tolerance < far.Min.X || box.Min.X - tolerance > far.Max.X ||
                box.Max.Y + tolerance < far.Min.Y || box.Min.Y - tolerance > far.Max.Y ||
                box.Max.Z + tolerance < far.Min.Z || box.Min.Z - tolerance > far.Max.Z)
                return true;
            if (range.Max == original.DomainEnd &&
                original.TryGetSpanDerivativeEnclosure(span, range, 1, out var slope, out _) &&
                (slope.Min.X > 0 && drift.Min.X > 0 || slope.Max.X < 0 && drift.Max.X < 0 ||
                 slope.Min.Y > 0 && drift.Min.Y > 0 || slope.Max.Y < 0 && drift.Max.Y < 0 ||
                 slope.Min.Z > 0 && drift.Min.Z > 0 || slope.Max.Z < 0 && drift.Max.Z < 0))
                return true;
            var mid = range.Midpoint;
            return depth < 24 && range.Min < mid && mid < range.Max &&
                Prove(span, new(range.Min, mid), depth + 1) && Prove(span, new(mid, range.Max), depth + 1);
        }
    }

    // The extrusion direction is common, so the two profile tangents have
    // the same unsigned cosine as the two face normals on the cut edge.
    private bool HasStripCrossing(BSplineCurve original, BSplineCurve strip, BSplineSurface source, double tolerance,
        CancellationToken token)
    {
        const double crossingCosine = .999847695156391;
        var box = GetFaceBounds(new(0)).Size;
        var clear = Math.Max(100 * tolerance, .001 * Math.Min(box.X, Math.Min(box.Y, box.Z)));
        var height = source.ControlPoints[1].OffsetFrom(source.ControlPoints[0]);
        var stripEnd = strip.ControlPoints[^1];
        if (!stripEnd.OffsetFrom(strip.ControlPoints[0]).TryNormalizeDirection(out var stripDirection))
            return false;

        foreach (var point in original.IntersectCurve(strip, tolerance).Points)
        {
            token.ThrowIfCancellationRequested();
            if (point.Contact.Kind != CurveIntersectionContactKind.Crossing || point.Distance > tolerance ||
                point.SecondParameter <= strip.DomainStart || point.SecondParameter >= strip.DomainEnd)
                continue;

            var span = SplineBasis.FindSpan(original.Knots, 1, point.FirstParameter);
            if (!(original.Knots[span] < point.FirstParameter && point.FirstParameter < original.Knots[span + 1]))
                continue;
            var leg = original.ControlPoints[span].OffsetFrom(original.ControlPoints[span - 1]);
            if (!leg.TryNormalizeDirection(out var unit) || !(Math.Abs(unit.Dot(stripDirection)) < crossingCosine))
                continue;

            var on = point.FirstPoint.Along(height, .5);
            var interior = true;
            for (var i = 0; i < _edges.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                if (ClosestPointOnEdge(new(i), on, tolerance) is not { } nearest || !(nearest.Distance > clear))
                {
                    interior = false;
                    break;
                }
            }
            if (interior)
                return true;
        }
        return false;
    }
}
