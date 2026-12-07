// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts IsDegenerate and the closed-surface exception in topology/face/p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Checks whether the face boundary is entirely collapsed or covered by coincident edge spans.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="zoneTolerance">A finite nonnegative model distance overriding the individual edge tolerances.</param>
    /// <param name="checkInterior">Whether to first look for an interior point stepped inward from the boundary.</param>
    /// <param name="cancellationToken">Cancels the boundary and coincidence checks.</param>
    /// <returns>True when the tested boundary is degenerate. Closed surfaces with only vertex loops retain their area.</returns>
    /// <remarks>Coincident spans can cover an edge together. An unresolved measurement keeps the face.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public bool IsFaceBoundaryDegenerate(BrepFaceId face, double? zoneTolerance = null, bool checkInterior = true,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        if (zoneTolerance is { } zone && !(zone >= 0 && double.IsFinite(zone)))
            throw new ArgumentOutOfRangeException(nameof(zoneTolerance));
        try
        {
            if (HasClosedPointLoopBoundary(entity))
                return false;
            var active = new List<FaceDegeneracyEdge>();
            foreach (var id in GetFaceEdgeIds(face))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = GetEdge(id);
                if (ExactBoundarySpline(edge) is not { } spline)
                    return false;
                var range = new ParameterInterval(spline.DomainStart, spline.DomainEnd);
                var tolerance = zoneTolerance ?? edge.Tolerance;
                var bounds = Bounds3d.Empty;
                foreach (var control in spline.ControlPoints)
                    bounds = bounds.Include(control);
                var collapsed = edge.Curve is Line3d or LineSegment3d
                    ? spline.ControlPoints[^1].OffsetFrom(spline.ControlPoints[0]).Length < Math.Max(tolerance, 1e-12)
                    : bounds.MaximumLength <= Math.Max(tolerance, 1e-12 * (1 + bounds.MaximumMagnitude));
                if (!collapsed)
                    active.Add(new(id, spline, range, bounds, tolerance));
            }
            if (active.Count == 0)
                return true;
            if (checkInterior && IsInwardBoundaryProbeInterior(face, entity, active[0].Id, zoneTolerance))
                return false;

            for (var first = 0; first < active.Count; first++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = active[first];
                for (var next = first + 1; next < active.Count; next++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var b = active[next];
                    var distance = Math.Max(1e-12, a.Zone + b.Zone);
                    if (!double.IsFinite(distance))
                        return false;
                    if (a.Bounds.IsDisjointFrom(b.Bounds, distance))
                        continue;
                    foreach (var span in a.Spline.FindCoincidentSpans(b.Spline, a.Range, b.Range, distance))
                    {
                        a.Coverage.Add(span.FirstParameters);
                        b.Coverage.Add(new(span.SecondStartParameter, span.SecondEndParameter));
                    }
                }
                if (!a.IsCovered())
                    return false;
            }
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private bool HasClosedPointLoopBoundary(BrepFace face)
    {
        if (face.Loops.IsEmpty)
            return false;
        foreach (var loop in face.Loops)
            if (GetLoop(loop).Vertex is null)
                return false;
        var surface = face.NurbsForm;
        var closedU = surface.IsClosed(SurfaceParameterAxis.U, distanceTolerance: 2 * Tolerance);
        var closedV = surface.IsClosed(SurfaceParameterAxis.V, distanceTolerance: 2 * Tolerance);
        if (closedU && closedV)
            return true;
        return (closedU || closedV) && IsClosedAtPointLoops(surface, closedU ? SurfaceSeamDirections.U : SurfaceSeamDirections.V);
    }

    private bool IsInwardBoundaryProbeInterior(BrepFaceId id, BrepFace face, BrepEdgeId edge, double? zoneTolerance)
    {
        foreach (var loopId in face.Loops)
        {
            var loop = GetLoop(loopId);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge != edge)
                    continue;
                var curve = trim.ParameterCurve;
                var t = double.Lerp(curve.DomainStart, curve.DomainEnd, trim.IsReversed ? .49 : .51);
                var jet = curve.EvaluateJet(t, trim.IsReversed ? SplineKnotSide.Left : SplineKnotSide.Right);
                var direction = trim.IsReversed ? jet.FirstDerivative.Scale(-1) : jet.FirstDerivative;
                var uv = new Point2d(jet.Position.X, jet.Position.Y);
                var (_, du, dv) = face.Surface.EvaluateWithDerivatives(uv.X, uv.Y);
                var length = dv.Scale(direction.X).Subtract(du.Scale(direction.Y)).Length;
                if (!(length > Tolerance))
                    return false;
                var step = 2 * (zoneTolerance ?? Tolerance) / length;
                return ClassifyFaceUv(id, new(uv.X - direction.Y * step, uv.Y + direction.X * step), GetEdge(edge).Tolerance)
                    .Location == BrepFacePointLocation.Interior;
            }
        }
        return false;
    }

    private sealed record FaceDegeneracyEdge(BrepEdgeId Id, BSplineCurve Spline, ParameterInterval Range, Bounds3d Bounds, double Zone)
    {
        internal List<ParameterInterval> Coverage { get; } = [];

        internal bool IsCovered()
        {
            if (Coverage.Count == 0)
                return false;
            Coverage.Sort(static (a, b) => a.Min.CompareTo(b.Min));
            var reached = Range.Min;
            foreach (var range in Coverage)
            {
                if (range.Min > reached && !IsPointSizedGap(reached, range.Min))
                    return false;
                reached = Math.Max(reached, range.Max);
                if (reached >= Range.Max)
                    return true;
            }
            return IsPointSizedGap(reached, Range.Max);
        }

        private bool IsPointSizedGap(double a, double b) =>
            Spline.TryGetCertifiedPieceBounds(new(a, b), out var gap) && gap.Size.Length <= Zone;
    }
}
