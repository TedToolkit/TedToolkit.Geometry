// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts edge_pipe_support in solidcore/src/blend/fillet_executive/session/tangent_rollover.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Creates a rolling-ball support on a straight convex edge between two planar material faces.</summary>
    /// <param name="edge">The authored edge ID in this snapshot.</param>
    /// <param name="radius">The finite ball radius in model units, greater than 1e-12.</param>
    /// <param name="support">The rolling-ball support on success, or <see langword="null"/> on refusal.</param>
    /// <param name="cancellationToken">Cancels material-sector evaluation and trim certification.</param>
    /// <returns>True when both planar faces supply outward normals and their trims follow the straight edge
    /// over its whole interval at matching parameters.</returns>
    /// <remarks>A line, line segment, or one-span unweighted degree-one spline can define the edge.
    /// The pipe's axial coordinate starts at the intrinsic first endpoint and increases in model units.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside this snapshot.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryCreateSharpEdgeRoundSupport(BrepEdgeId edge, double radius,
        [NotNullWhen(true)] out SharpEdgeRoundSupport? support, CancellationToken cancellationToken = default)
    {
        var guide = RequireEdgeForQuery(edge);
        cancellationToken.ThrowIfCancellationRequested();
        support = null;
        var interval = guide.Interval;
        if (!(radius > Line3d.EffectiveZero && double.IsFinite(radius)) ||
            guide.Curve is not (Line3d or LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true }) ||
            !(interval.Length > 0 && double.IsFinite(interval.Length) &&
              interval.Min >= guide.Curve.DomainStart && interval.Max <= guide.Curve.DomainEnd) ||
            guide.StartVertex is not { } startVertex || guide.EndVertex is not { } endVertex || startVertex == endVertex ||
            !TryReadStraightWedgeMaterial(edge, out var firstUse, out var firstSide, out var secondUse, out var secondSide) ||
            firstUse.Face == secondUse.Face)
            return false;

        try
        {
            var first = guide.Curve.Evaluate(interval.Min, SplineKnotSide.Right);
            var last = guide.Curve.Evaluate(interval.Max, SplineKnotSide.Left);
            if (!LineSegment3d.TryCreate(first, last, out var segment) ||
                !HoldsEndpoint(first, GetVertex(startVertex)) || !HoldsEndpoint(last, GetVertex(endVertex)))
                return false;

            var spatial = segment.ToBSplineCurve().Reparameterize(interval);
            if (!HoldsPlanarSharpEdge(firstUse, guide, spatial, cancellationToken) ||
                !HoldsPlanarSharpEdge(secondUse, guide, spatial, cancellationToken) ||
                IsRadialSectorConvex(firstUse, firstSide, 1, cancellationToken: cancellationToken) is not false)
                return false;

            // Sector convexity is read on the material side. The pipe uses the two outward normals.
            var at = interval.Evaluate(.5);
            if (!TryGetEdgeUseBinormal(firstUse, at, firstSide with { IsReversed = !firstSide.IsReversed }, out var a) ||
                !TryGetEdgeUseBinormal(secondUse, at, secondSide with { IsReversed = !secondSide.IsReversed }, out var b))
                return false;

            return ExactRoundBuilder.TryCreateSharpEdgeRoundSupport(segment, new(0, 1),
                a.FaceNormal, b.FaceNormal, .5, radius, out support);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        bool HoldsEndpoint(Point3d point, BrepVertex vertex)
        {
            var limit = Math.Max(Tolerance, Math.Max(guide.Tolerance, vertex.Tolerance));
            return (new RoundedVector3d(point) - new RoundedVector3d(vertex.Point)).ScaledLength().High <= limit;
        }
    }

    private bool HoldsPlanarSharpEdge(BrepEdgeUseReference use, BrepEdge edge, BSplineCurve spatial,
        CancellationToken cancellationToken)
    {
        var face = GetFace(use.Face);
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null)
            return false;
        var plane = face.Plane;
        if (plane is null)
        {
            if (SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0) is null)
                return false;
            var corners = face.Surface.ControlPoints;
            if (!SameSum(corners[0].X, corners[3].X, corners[1].X, corners[2].X) ||
                !SameSum(corners[0].Y, corners[3].Y, corners[1].Y, corners[2].Y) ||
                !SameSum(corners[0].Z, corners[3].Z, corners[1].Z, corners[2].Z))
                return false;
        }

        var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
        var range = edge.Interval;
        if (!range.HasSameBounds(trim.DomainStart, trim.DomainEnd) ||
            BrepCurveGeometry.ReadExactAffineSpline(trim, range) is not
                { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true } parameters)
            return false;

        var limit = Math.Max(Line3d.EffectiveZero, Math.Max(Tolerance, Math.Max(edge.Tolerance, face.Tolerance)));
        if (plane is { } chart)
        {
            var domain = face.Surface.ActiveSurfaceBounds;
            // The parameter curve and the edge share an affine parameter. The endpoint residuals
            // bound their entire affine difference, including when the trim lies on a chart boundary.
            return LiftEndpoint(parameters.ControlPoints[0], spatial.ControlPoints[0]) &&
                LiftEndpoint(parameters.ControlPoints[1], spatial.ControlPoints[1]);

            bool LiftEndpoint(Point3d uv, Point3d point)
            {
                if (uv.Z != 0 || !domain.Contains(new(uv.X, uv.Y)))
                    return false;
                var error = (new RoundedVector3d(chart.Origin) - new RoundedVector3d(point)) +
                    new RoundedVector3d(chart.AxisU) * uv.X + new RoundedVector3d(chart.AxisV) * uv.Y;
                return error.ScaledLength().High <= limit;
            }
        }
        var aligned = parameters.Reparameterize(range);
        return spatial.TryBoundLiftGap(aligned, face.Surface, out var gap, range, resolution: limit,
            sufficientBound: limit, cancellationToken: cancellationToken) && gap <= limit;

        static bool SameSum(double a, double b, double c, double d)
        {
            var first = FloatingPointExpansion.AddWithResidual(a, b);
            var second = FloatingPointExpansion.AddWithResidual(c, d);
            return double.IsFinite(first.Sum) && double.IsFinite(first.Residual) && first == second;
        }
    }
}
