// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Carries the proved WR-510 contact stations through the retained perimeter pairing.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record TangentBoxPerimeter(Brep First, Brep Second, TangentBoxEndpointAuthority Endpoints,
        IReadOnlySet<(BrepEdgeId First, BrepEdgeId Second)> Pairs,
        IReadOnlySet<BrepFaceId> FirstFaces, IReadOnlySet<BrepFaceId> SecondFaces);

    private static TangentBoxPerimeter? ReadPositiveTangentPerimeter(TangentBoxEndpointAuthority? endpoints,
        ProtoFaceSectionImprint first, ProtoFaceSectionImprint second,
        HashSet<BrepFaceId> firstFaces, HashSet<BrepFaceId> secondFaces)
    {
        if (endpoints is not { } authority)
            return null;
        var links = new List<(BrepEdgeId First, BrepEdgeId Second)>();
        foreach (var (source, edge) in first.Edges)
            if (!source.IsSecond && second.Edges.TryGetValue((source.Edge, true), out var other) &&
                HasOneRetainedUse(first.Body, edge, firstFaces) && HasOneRetainedUse(second.Body, other, secondFaces))
                links.Add((edge, other));
        var left = links.ToLookup(pair => pair.First);
        var right = links.ToLookup(pair => pair.Second);
        var unique = links.Where(pair => left[pair.First].Count() == 1 && right[pair.Second].Count() == 1).ToHashSet();
        return unique.Count == 0 ? null : new(first.Body, second.Body, authority, unique, firstFaces, secondFaces);
    }

    private static BooleanEdgeMate? TryProvePositiveTangentMate(TangentBoxPerimeter? authority, Brep first, Brep second,
        BrepEdgeId id, BrepEdgeId other, bool reversed, double tolerance, CancellationToken cancellationToken)
    {
        if (reversed || authority is not { } proof || !ReferenceEquals(first, proof.First) ||
            !ReferenceEquals(second, proof.Second) || !proof.Pairs.Contains((id, other)))
            return null;
        var edge = first.GetEdge(id);
        var mate = second.GetEdge(other);
        var range = edge.Interval;
        var reach = proof.Endpoints.ContactReach;
        if (!(double.IsFinite(reach) && reach > tolerance) || range != mate.Interval ||
            edge.StartVertex is not { } a0 || edge.EndVertex is not { } a1 ||
            mate.StartVertex is not { } b0 || mate.EndVertex is not { } b1 ||
            !FitsStation(a0, b0, out var start) || !FitsStation(a1, b1, out var end) ||
            Math.Max(start, end) <= tolerance)
            return null;

        var gap = 0d;
        if (ReadClockedSpline(edge.Curve) is not { } spatial ||
            ReadClockedSpline(mate.Curve) is not { } otherSpatial ||
            !ReferenceEquals(edge.Curve, mate.Curve) &&
            !CurveGapQueries.TryProveSplineCorrespondence(spatial, otherSpatial, range, reach, cancellationToken, out gap))
            return null;

        BSplineCurve? replacement = null;
        if (!ProveBothLifts(spatial, out var lift))
        {
            // A retained raw arc can differ by rounding from the prepared, same-clock arc
            // whose homogeneous controls actually furnish the opposing planar trim proof.
            // Keep the original edge metadata and allow only an unlabelled spline carrier to change.
            if (ReferenceEquals(edge.Curve, mate.Curve) || edge.CurveLabel is not null || edge.NativeLineBasis is not null ||
                edge.IsNativeBareLine.HasValue || mate.Curve is not BSplineCurve || !ProveBothLifts(otherSpatial, out lift))
                return null;
            replacement = otherSpatial;
        }

        // Both retained pcurves already use the kept spatial edge's increasing clock.
        // Pay for the measured guide/trim debit and only the two proved endpoint welds.
        return new(id, other, false, Math.Max(gap, lift), EndpointTolerance: Math.Max(start, end),
            SpatialGuide: replacement) { UsesPositiveTangentStation = true };

        bool ProveBothLifts(BSplineCurve guide, out double bound)
        {
            bound = 0;
            if (!ProveRetainedLift(guide, first, id, proof.FirstFaces, out var firstLift) ||
                !ProveRetainedLift(guide, second, other, proof.SecondFaces, out var secondLift))
                return false;
            bound = Math.Max(firstLift, secondLift);
            return true;
        }

        BSplineCurve? ReadClockedSpline(ICurve3d curve) => curve switch
        {
            BSplineCurve form when range.Min >= form.DomainStart && range.Max <= form.DomainEnd => form,
            LineSegment3d line when range.Min >= 0 && range.Max <= 1 => line.ToBSplineCurve(),
            _ => null,
        };

        bool FitsStation(BrepVertexId a, BrepVertexId b, out double bound)
        {
            var u = first.GetVertex(a).Point;
            var v = second.GetVertex(b).Point;
            if (!CurveGapQueries.TryBoundPointDistance(u, v, out bound) || bound > reach)
                return false;
            if (bound <= tolerance)
                return true;
            var ends = proof.Endpoints;
            var boxId = ends.CylinderFirst ? b : a;
            var boxPoint = ends.CylinderFirst ? v : u;
            var cylinderPoint = ends.CylinderFirst ? u : v;
            var station = boxId == ends.Bottom.BoxCorner ? ends.Bottom : ends.Top;
            return boxId == station.BoxCorner && boxPoint == station.BoxPoint &&
                CurveGapQueries.TryBoundPointDistance(cylinderPoint, station.CylinderPoint, out var error) &&
                error <= ends.Roundoff;
        }

        bool ProveRetainedLift(BSplineCurve spatial, Brep body, BrepEdgeId edgeId, IReadOnlySet<BrepFaceId> retained, out double lift)
        {
            lift = 0;
            foreach (var use in body.GetRadialEdgeUses(edgeId))
            {
                if (!retained.Contains(use.Face))
                    continue;
                var face = body.GetFace(use.Face);
                var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                if (trim is null || !range.HasSameBounds(trim.DomainStart, trim.DomainEnd) ||
                    face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                    face.OffsetDefinition is not null || face.ScrewSweepDefinition is not null)
                    return false;
                while (trim is BoundedUvCurve bounded)
                    trim = bounded.Source;
                var form = face.NurbsForm;
                var domain = face.ModeledDomain ?? form.ActiveSurfaceBounds;
                if (face.Plane is null && trim is BSplineCurve uv &&
                    TryBoundPositiveTangentAffineCapLift(spatial, uv, form, domain, range, reach,
                        proof.Endpoints.Roundoff, cancellationToken, out lift))
                    return true;
                var debit = face.Plane is { } support ? BoundEdgeTrimPlaneForm(support, form) : 0;
                var room = ((Interval)reach).TightSubtract(debit).Low;
                if (!(room > 0) ||
                    !(face.Plane is { } plane &&
                        (TryBoundSharedWeightPlanarTrim(spatial, trim, plane, domain, range, room, out lift) ||
                         TryBoundPositiveTangentLineLift(spatial, trim, plane, domain, range, room, out lift))) &&
                    !CurveGapQueries.TryBoundLiftGapInDomain(spatial, trim, form, domain, range, room, cancellationToken, out lift,
                        usePolynomialPieces: true))
                    return false;
                lift = ((Interval)lift).TightAdd(debit).High;
                return lift <= reach;
            }
            return false;
        }
    }

    private static bool CertifiesPositiveTangentBoundary(Brep candidate, CancellationToken cancellationToken) =>
        candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
        candidate.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward;

    private static bool TryBoundPositiveTangentAffineCapLift(BSplineCurve spatial, BSplineCurve uv, BSplineSurface form,
        Bounds2d domain, ParameterInterval range, double limit, double roundoff, CancellationToken cancellationToken, out double bound)
    {
        bound = 0;
        if (domain != form.ActiveSurfaceBounds || SurfaceParameterCurves.TryReadAffinePatch(form) is not { } plane)
            return false;
        var debit = BoundEdgeTrimPlaneForm(plane, form);
        if (!(debit <= roundoff))
            return false;

        // Map the held rational UV net through an affine chart. Nonnegative normalized
        // basis values carry the largest control rounding error through the whole trim.
        var controls = new Point3d[uv.ControlPoints.Length];
        var origin = new RoundedVector3d(plane.Origin);
        var u = new RoundedVector3d(plane.AxisU);
        var v = new RoundedVector3d(plane.AxisV);
        var controlError = 0d;
        var spillU = 0d;
        var spillV = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            var point = uv.ControlPoints[i];
            if (point.Z != 0)
                return false;
            var expected = origin + u * point.X + v * point.Y;
            var rounded = plane.Evaluate(point.X, point.Y);
            controlError = Math.Max(controlError, (expected - new RoundedVector3d(rounded)).ScaledLength().High);
            spillU = Math.Max(spillU, Overflow(point.X, domain.U));
            spillV = Math.Max(spillV, Overflow(point.Y, domain.V));
            controls[i] = rounded;
        }
        // Match the nonperiodic UV roundoff clamp in edge trim validation. Each
        // coordinate's convex hull bounds its clamped excursion for every parameter.
        if (spillU > ClampLimit(domain.U) || spillV > ClampLimit(domain.V))
            return false;
        var error = ((Interval)debit).TightAdd(controlError).TightAdd(u.ScaledLength().TightMultiply(spillU))
            .TightAdd(v.ScaledLength().TightMultiply(spillV));
        var remaining = ((Interval)limit).TightSubtract(error).Low;
        if (!(remaining > 0) ||
            !CurveGapQueries.TryProveSplineCorrespondence(spatial, BSplineCurve.FromControlNet(uv.Degree, controls, uv.Knots, uv.Weights),
                range, remaining, cancellationToken, out var gap))
            return false;
        bound = ((Interval)gap).TightAdd(error).High;
        return bound <= limit;

        static double Overflow(double x, ParameterInterval range) => range.Contains(x) ? 0 :
            ((Interval)x).TightSubtract(range.Clamp(x)).Magnitude;

        static double ClampLimit(ParameterInterval range) => 32 * (double.BitIncrement(1) - 1) *
            Math.Max(range.Length, range.MaximumMagnitude);
    }

    private static bool TryBoundPositiveTangentLineLift(BSplineCurve spatial, ICurve3d parameters, PlanarSurface3d plane,
        Bounds2d domain, ParameterInterval range, double within, out double bound)
    {
        bound = 0;
        var affine = parameters switch
        {
            BSplineCurve spline => spline,
            LineSegment3d line when range == new ParameterInterval(0, 1) => line.ToBSplineCurve(),
            _ => null,
        };
        if (spatial is not { IsClamped: true, Degree: 1, ControlPoints.Length: 2 } ||
            (!spatial.Weights.IsEmpty && spatial.Weights[0] != spatial.Weights[1]) ||
            affine is not { IsClamped: true, Degree: 1, ControlPoints.Length: 2 } chart ||
            !range.HasSameBounds(chart.DomainStart, chart.DomainEnd) ||
            (!chart.Weights.IsEmpty && chart.Weights[0] != chart.Weights[1]) ||
            !spatial.Knots.SequenceEqual(chart.Knots))
            return false;
        var origin = new RoundedVector3d(plane.Origin);
        var u = new RoundedVector3d(plane.AxisU);
        var v = new RoundedVector3d(plane.AxisV);
        for (var i = 0; i < 2; i++)
        {
            var uv = chart.ControlPoints[i];
            if (uv.Z != 0 || !domain.Contains(new Point2d(uv.X, uv.Y)))
                return false;
            var gap = (new RoundedVector3d(spatial.ControlPoints[i]) - (origin + u * uv.X + v * uv.Y)).ScaledLength().High;
            bound = Math.Max(bound, gap);
        }
        return bound <= within;
    }
}
