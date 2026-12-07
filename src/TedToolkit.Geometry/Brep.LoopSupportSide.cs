// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/loopuse.rs::is_loopuse_side_in_surface and topology/edgeuse/p2.rs::is_edgeuse_side_in_surface.

namespace TedToolkit.Geometry;

/// <summary>Reports how the directed side of a trim meets the natural surface rectangle.</summary>
/// <param name="InSurface">Whether the samples provide no evidence of an outward side.</param>
/// <param name="OnNaturalBoundary">Whether the samples have a common natural boundary.</param>
/// <param name="IsMeasured">Whether enough samples could be evaluated to make the decision.</param>
public readonly record struct BrepEdgeUseSupportSide(bool InSurface, bool OnNaturalBoundary, bool IsMeasured);

/// <summary>Reports natural-domain side findings on a directed loop.</summary>
/// <param name="OnNaturalBoundary">Whether a measured trim follows a natural boundary.</param>
/// <param name="OutsideTrimIndex">The first outward trim in traversal order, when found.</param>
/// <param name="UnmeasuredTrimIndex">The first trim that could not be sampled, when found.</param>
public readonly record struct BrepLoopSupportSideCheck(bool OnNaturalBoundary, int? OutsideTrimIndex = null, int? UnmeasuredTrimIndex = null)
{
    /// <summary>Gets whether no evaluated trim points out of the natural domain.</summary>
    public bool InSurface => !OutsideTrimIndex.HasValue;
}

public sealed partial class Brep
{
    /// <summary>Checks whether a directed loop exposes an outward side on the natural surface boundary.</summary>
    /// <param name="faceUse">The face and side that determine trim traversal.</param>
    /// <param name="loop">The loop belonging to the face.</param>
    /// <param name="cancellationToken">Cancels spatial projection and sampling.</param>
    /// <returns>The natural-side decisions and the first outward or unmeasured trim.</returns>
    /// <remarks>Point loops have no directed spatial side. Singular UV trims are omitted.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="ArgumentException">The loop belongs to another face.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepLoopSupportSideCheck CheckLoopSupportSide(BrepFaceUse faceUse, BrepLoopId loop,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var face = RequireFaceForQuery(faceUse.Face);
        var boundary = GetFaceLoop(faceUse, loop);
        if (boundary.Vertex.HasValue)
            return default;

        var onBoundary = false;
        int? unmeasured = null;
        for (var i = 0; i < boundary.TrimCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = ReadDirectedLoopTrim(boundary, i, faceUse.IsReversed);
            if (trim.Edge is not { } id)
                continue;
            var side = ReadEdgeUseSupportSide(face, trim, GetEdge(id), cancellationToken);
            if (!side.IsMeasured)
                unmeasured ??= i;
            onBoundary |= side.OnNaturalBoundary;
            if (!side.InSurface)
                return new(onBoundary, i, unmeasured);
        }
        return new(onBoundary, null, unmeasured);
    }

    /// <summary>Projects six spatial edge stations and checks the trim's direction along any common natural side.</summary>
    /// <param name="faceUse">The face and side that determine trim traversal.</param>
    /// <param name="loop">The loop belonging to the face.</param>
    /// <param name="trimIndex">The zero-based trim index in that side's traversal order.</param>
    /// <param name="cancellationToken">Cancels spatial projection and sampling.</param>
    /// <returns>The side decision and whether it was measured.</returns>
    /// <remarks>The edge tolerance selects the band at a periodic seam. An untrimmed edge may run either way
    /// along such a seam. An unevaluable edge does not supply an outward-side finding.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or trim index is outside the snapshot.</exception>
    /// <exception cref="ArgumentException">The loop belongs to another face.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepEdgeUseSupportSide CheckEdgeUseSupportSide(BrepFaceUse faceUse, BrepLoopId loop, int trimIndex,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var boundary = RequireGapLoop(faceUse, loop, trimIndex);
        var trim = ReadDirectedLoopTrim(boundary, trimIndex, faceUse.IsReversed);
        return trim.Edge is { } id ? ReadEdgeUseSupportSide(GetFace(faceUse.Face), trim, GetEdge(id), cancellationToken)
            : new(true, false, false);
    }

    private BrepEdgeUseSupportSide ReadEdgeUseSupportSide(BrepFace face, BrepTrim trim, BrepEdge edge,
        CancellationToken cancellationToken)
    {
        var support = face.NurbsForm;
        var domain = support.ActiveSurfaceBounds;
        var unmeasured = new BrepEdgeUseSupportSide(true, false, false);
        if (face.ProceduralSweep is not null)
            return unmeasured;
        try
        {
            const int sampleCount = 6;
            var periodicU = face.Plane is null && support.IsPeriodic(SurfaceParameterAxis.U);
            var periodicV = face.Plane is null && support.IsPeriodic(SurfaceParameterAxis.V);
            var common = SurfaceBoundarySides.All;
            var bounds = Bounds3d.Empty;
            var upU = 0;
            var downU = 0;
            var upV = 0;
            var downV = 0;
            Point2d? previous = null;
            for (var i = 0; i < sampleCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var fraction = (double)i / (sampleCount - 1);
                if (trim.IsReversed)
                    fraction = 1 - fraction;
                var parameter = edge.Interval.Evaluate(fraction);
                var point = edge.Curve.Evaluate(parameter, fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
                var guess = previous;
                if (trim.ParameterCurve is { } curve)
                {
                    var hint = curve.Evaluate(parameter, fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
                    guess = new(hint.X, hint.Y);
                }
                if (!TryProject(point, guess, out var drop))
                    return unmeasured;

                var uv = drop.Parameters;
                var (_, du, dv) = face.ProceduralBlend?.EvaluateWithDerivatives(uv.X, uv.Y, SplineKnotSide.Left) ??
                    face.Plane?.EvaluateWithDerivatives(uv.X, uv.Y) ??
                    support.EvaluateWithDerivatives(uv.X, uv.Y, SplineKnotSide.Left, SplineKnotSide.Left);
                var coincidence = Math.Max(Tolerance, DefaultTolerance) + CertifiedGeometry.Gamma(32) * point.MaximumMagnitude;
                var tolU = MapTolerance(domain.Width, du.Length, periodicU ? edge.Tolerance : coincidence);
                var tolV = MapTolerance(domain.Height, dv.Length, periodicV ? edge.Tolerance : coincidence);
                common &= NearestSide(uv.X, domain.U, tolU, SurfaceBoundarySides.MinimumU, SurfaceBoundarySides.MaximumU) |
                    NearestSide(uv.Y, domain.V, tolV, SurfaceBoundarySides.MinimumV, SurfaceBoundarySides.MaximumV);
                if (common == SurfaceBoundarySides.None)
                    return new(true, false, true);
                bounds = bounds.Include(point);
                if (previous is { } last)
                {
                    upU += uv.X > last.X ? 1 : 0;
                    downU += uv.X < last.X ? 1 : 0;
                    upV += uv.Y > last.Y ? 1 : 0;
                    downV += uv.Y < last.Y ? 1 : 0;
                }
                previous = uv;
            }
            if (bounds.MaximumLength < 2 * Tolerance)
                return new(true, true, true);

            var allowUReverse = trim.ParameterCurve is null && periodicU;
            var allowVReverse = trim.ParameterCurve is null && periodicV;
            const int need = sampleCount - 2;
            var inside = (common & SurfaceBoundarySides.MinimumU) != 0 ? downV >= need || allowUReverse && upV >= need :
                (common & SurfaceBoundarySides.MaximumU) != 0 ? upV >= need || allowUReverse && downV >= need :
                (common & SurfaceBoundarySides.MinimumV) != 0 ? upU >= need || allowVReverse && downU >= need :
                downU >= need || allowVReverse && upU >= need;
            return new(inside, true, true);
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
        {
            return unmeasured;
        }

        bool TryProject(Point3d point, Point2d? hint, out SurfacePointDrop drop)
        {
            if (face.Plane is { } plane)
                return plane.TryDropPoint(point, out drop, domain);
            if (hint is { } uv &&
                support.TryDropPointFromSeed(point, domain, domain.Clamp(uv), out drop) &&
                drop.Distance <= Math.Max(Tolerance, edge.Tolerance))
            {
                return face.ProceduralBlend is not { } exact ||
                    TryRefineProceduralFoot(exact, domain, point, drop.Parameters, Tolerance, false, out drop, cancellationToken);
            }
            if (!support.TryDropPoint(point, out drop, domain, preferredParameters: hint))
                return false;
            return face.ProceduralBlend is not { } blend ||
                TryRefineProceduralFoot(blend, domain, point, drop.Parameters, Tolerance, false, out drop, cancellationToken);
        }

        static double MapTolerance(double width, double speed, double tolerance) =>
            speed < EdgeValidationZero ? width / 100 : tolerance / speed;
    }

    private static SurfaceBoundarySides NearestSide(double parameter, ParameterInterval interval, double tolerance,
        SurfaceBoundarySides low, SurfaceBoundarySides high)
    {
        var fromLow = Math.Abs(parameter - interval.Min);
        var fromHigh = Math.Abs(parameter - interval.Max);
        if (fromLow <= tolerance && (fromHigh > tolerance || fromLow < fromHigh))
            return low;
        if (fromHigh <= tolerance && (fromLow > tolerance || fromHigh < fromLow))
            return high;
        return SurfaceBoundarySides.None;
    }
}
