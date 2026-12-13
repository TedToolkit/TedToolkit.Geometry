// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the equal-distance section at both original separate ends of a post foot.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record PostFootChamferArm(PlanarSurface3d Plane, BSplineSurface Surface,
        BSplineCurve OpeningParameters, Bounds2d OpeningDomain, PostFootFarCap Far);

    private sealed record PostFootChamferSections(PostFootChamferArm First, PostFootChamferArm Second);

    internal bool TryAssemblePostFootSeparateChamfers(BrepEdgeRound first, BrepEdgeRound second, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId[] added)
    {
        chamfered = null;
        added = [];
        token.ThrowIfCancellationRequested();
        try
        {
            // At the orthogonal supports the constant round and equal chamfer use the
            // same rails. The four rail vertices bound the facet inside the proved sweep.
            if (!TryPreparePostFootSeparateEnds(first, second, tolerance, token, out var geometry))
                return false;
            if (TryCertifyPostFootEndCorridor(geometry, tolerance, token, out var corridor) &&
                TryClosePostFootChamfers(geometry, corridor, first.Radius, tolerance, token, out chamfered, out added, placed: false))
                return true;
            return TryCertifyPostFootPlacedEndCorridor(geometry, tolerance, token, out corridor) &&
                TryClosePostFootChamfers(geometry, corridor, first.Radius, tolerance, token, out chamfered, out added, placed: true);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or
                                      KeyNotFoundException or NotSupportedException)
        {
            return false;
        }
    }

    internal bool TryProvePostFootChamferFit(BrepEdgeRound first, BrepEdgeRound second, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? retry, out (BrepEdgeId Edge, Point3d EdgeMidpoint, double RetrySetback) fit)
    {
        retry = null;
        fit = default;
        token.ThrowIfCancellationRequested();
        if (!TryPreparePostFootEndGeometry(first, second, tolerance, token, measureRimLimit: true, out var geometry, out var limit))
            return false;
        var edge = GetEdge(limit.Edge);
        var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
        if (!midpoint.IsFinite)
            return false;
        if (limit.Placed)
        {
            if (!TryAssemblePostFootSeparateChamfers(new(first.Edge, limit.Radius), new(second.Edge, limit.Radius),
                    tolerance, token, out retry, out _))
                return false;
        }
        else if (!TryCertifyPostFootEndCorridor(geometry, tolerance, token, out var corridor) ||
                 !TryClosePostFootChamfers(geometry, corridor, limit.Radius, tolerance, token, out retry, out _, placed: false))
            return false;
        token.ThrowIfCancellationRequested();
        fit = (limit.Edge, midpoint, limit.Radius);
        return true;
    }

    private bool TryClosePostFootChamfers(PostFootSeparateEnds geometry, PostFootEndCorridor corridor, double setback,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? chamfer, out BrepFaceId[] added, bool placed)
    {
        chamfer = null;
        added = [];
        if (placed && (geometry.First.ConsumedRimEnd.HasValue || geometry.Second.ConsumedRimEnd.HasValue))
            return false;
        return TryReadPostFootChamferArm(geometry.First, corridor.First, geometry.Corner, setback, tolerance, token, out var first) &&
            TryReadPostFootChamferArm(geometry.Second, corridor.Second, geometry.Corner, setback, tolerance, token, out var second) &&
            TryClosePostFootSeparateEndSections(geometry, corridor, new(first, second), tolerance, token, out chamfer, out added, placed);
    }

    private bool TryReadPostFootChamferArm(PostFootSeparateEnd end, PostFootFarCap far, BrepVertexId corner, double setback,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out PostFootChamferArm? facet)
    {
        facet = null;
        token.ThrowIfCancellationRequested();
        var a = end.Patch.FirstRail;
        var b = end.Patch.SecondRail;
        var nearPoint = GetVertex(corner).Point;
        var guide = GetEdge(end.Guide);
        var farVertex = guide.StartVertex == corner ? guide.EndVertex : guide.EndVertex == corner ? guide.StartVertex : null;
        if (farVertex is not { } vertex)
            return false;
        var farPoint = GetVertex(vertex).Point;
        var scale = Math.Max(a.Start.MaximumMagnitude, Math.Max(a.End.MaximumMagnitude,
            Math.Max(b.Start.MaximumMagnitude, b.End.MaximumMagnitude)));
        var roundoff = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(64) * scale));
        if (!(roundoff > 0) || !HasSetback(a.Start, nearPoint) || !HasSetback(b.Start, nearPoint) ||
            !HasSetback(a.End, farPoint) || !HasSetback(b.End, farPoint))
            return false;

        var plane = new PlanarSurface3d(a.Start, a.End.OffsetFrom(a.Start), b.Start.OffsetFrom(a.Start));
        var unit = new Bounds2d(0, 0, 1, 1);
        var surface = plane.CreatePatch(unit);
        // Both affine rail images are enclosed by the matched endpoint distances.
        if (!Matches(a.Start, 0, 0) || !Matches(a.End, 1, 0) || !Matches(b.Start, 0, 1) || !Matches(b.End, 1, 1) ||
            !ProjectEnd(end.OpeningWall, unit.U.Min, out var openingParameters, out var openingDomain) ||
            !ProjectEnd(far.Face, unit.U.Max, out var farParameters, out var farDomain))
            return false;
        facet = new(plane, surface, openingParameters, openingDomain, far with { Parameters = farParameters, Domain = farDomain });
        return true;

        bool HasSetback(Point3d contact, Point3d sharp) =>
            (new RoundedVector3d(contact) - new RoundedVector3d(sharp)).Length().TightSubtract(setback).Magnitude <= roundoff;

        bool Matches(Point3d contact, double u, double v) =>
            CurveGapQueries.TryBoundPointDistance(contact, plane.Evaluate(u, v), out var gap) && gap <= roundoff;

        bool ProjectEnd(BrepFaceId owner, double station, [NotNullWhen(true)] out BSplineCurve? parameters, out Bounds2d domain)
        {
            parameters = null;
            domain = default;
            var face = GetFace(owner);
            if (face.Plane is not { } cap || face.ModeledDomain is not { } original)
                return false;
            domain = original;
            var rib = surface.CreateIsoCurveAtU(station);
            var controls = new Point3d[rib.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var point = rib.ControlPoints[i];
                var uv = cap.GetParameters(point);
                if (!CurveGapQueries.TryBoundPointDistance(point, cap.Evaluate(uv.X, uv.Y), out var difference) || difference > roundoff)
                    return false;
                controls[i] = new(uv.X, uv.Y, 0);
                domain = domain.Include(uv);
            }
            var trim = BSplineCurve.FromControlNet(rib.Degree, controls, rib.Knots, rib.Weights);
            if (!rib.TryBoundLiftGap(trim, cap.CreatePatch(domain), out var gap, resolution: tolerance / 16,
                    sufficientBound: tolerance, cancellationToken: token) || gap > tolerance)
                return false;
            parameters = trim;
            return true;
        }
    }
}
