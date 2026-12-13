// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the two ends on one cylinder in solidcore-ops/tests/blend.rs (#21416).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record CylinderNotchRib(OpenCapSite Site, BrepVertexId Vertex, BSplineCurve Curve,
        BSplineCurve BlendTrim, BSplineCurve CylinderTrim, ParameterInterval FirstClock, ParameterInterval SecondClock);

    internal static bool TryInsertSeamAwayCylinderNotchBlend(Brep body, BrepEdgeId guide, double size, bool chamfer,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId made)
    {
        result = null;
        made = default;
        token.ThrowIfCancellationRequested();
        if (body is not { Faces.Length: 5, Edges.Length: 9, Vertices.Length: 6, Loops.Length: 5, Shells.Length: 2 } ||
            (uint)guide.Index >= (uint)body.Edges.Length || !(size > tolerance && tolerance > 0 && double.IsFinite(size)) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var edge = body.GetEdge(guide);
            if (edge is not { Curve: LineSegment3d, MassAttribute: null, CurveLabel: null, IsNativeBareLine: null,
                    StartVertex: { } start, EndVertex: { } end } || start == end ||
                body.GetVertex(start) is not { Point: var from, MassAttribute: null } ||
                body.GetVertex(end) is not { Point: var to, MassAttribute: null } ||
                body.GetRadialEdgeUses(guide) is not [var a, var b] || a.Face == b.Face ||
                !TryReadPairedCylinderGuideAxis(body, guide, edge, from, to, tolerance / 8, token, out var along) ||
                !TryReadOpenCap(body, a.Face, b.Face, guide, start, out var near) ||
                !TryReadOpenCap(body, a.Face, b.Face, guide, end, out var far) || near.Id != far.Id || near.Loop != far.Loop ||
                new[] { near.First, near.Second, far.First, far.Second }.Distinct().Count() != 4 ||
                !body.TryReadRadialFaceSides(a.Face, b.Face, out var faceA, out var faceB, requireMaterial: true) ||
                !TryReadPlanarRoundFace(body, faceA, tolerance, out var first) ||
                !TryReadPlanarRoundFace(body, faceB, tolerance, out var second) ||
                Math.Abs(first.Inward.Dot(second.Inward)) > AngularRoundoff ||
                ReadOpenRoundSide(first, second, near.FirstEnd, near.SecondEnd, from) != -1 ||
                ReadOpenRoundSide(first, second, far.FirstEnd, far.SecondEnd, to) != -1)
                return false;

            var cap = body.GetFace(near.Id);
            if (cap is not { SurfaceLabel: CylinderFaceLabel cylinder, ProceduralBlend: null, ProceduralSweep: null,
                    NativeScrewProvenance: null, DraftedSurface: null, ScrewSweepDefinition: null } ||
                !IsCoordinateAxis(cylinder.Frame.ZAxis) || cylinder.Frame.ZAxis.Dot(along) != 0)
                return false;
            if (Math.Abs(second.Inward.Dot(cylinder.Frame.ZAxis)) >= 1 - AngularRoundoff)
            {
                (first, second) = (second, first);
                near = SwapCapOwners(near);
                far = SwapCapOwners(far);
            }
            if (Math.Abs(first.Inward.Dot(cylinder.Frame.ZAxis)) < 1 - AngularRoundoff ||
                Math.Abs(second.Inward.Dot(cylinder.Frame.ZAxis)) > AngularRoundoff)
                return false;
            var roundoff = Math.Min(tolerance / 64, Math.BitIncrement(CertifiedGeometry.Gamma(1024) *
                Math.Max(1, cap.Surface.GetControlNetBounds().Size.Length)));
            if (!(roundoff > 0) || !ProveNotchCylinderChart(cap, cylinder, roundoff) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !body.CheckOutwardSolid(cancellationToken: token).IsOutward ||
                !TryBuildStraightBlendSection(first, second, from, to, along, -1, size, chamfer, tolerance, out var profile, out var label))
                return false;
            foreach (var id in new[] { guide, near.Second, far.Second })
                if (!HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, token))
                    return false;
            foreach (var id in new[] { near.First, far.First })
                if (!HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, token) &&
                    !ProveNotchRimTrims(body, id, first.Id, near.Id, tolerance, roundoff, token))
                    return false;

            var reach = new ParameterInterval(0, to.OffsetFrom(from).Dot(along));
            foreach (var point in cap.Surface.ControlPoints)
                reach = reach.Include(point.OffsetFrom(from).Dot(along));
            var full = BSplineSurface.CreateParameterizedExtrusion(profile, along,
                new(reach.Min - tolerance, reach.Max + tolerance)).SwapUV();
            if (!TryFitNotchRib(body, near, start, along, cap, cylinder, full, tolerance, roundoff, token, out var left) ||
                !TryFitNotchRib(body, far, end, along, cap, cylinder, full, tolerance, roundoff, token, out var right))
                return false;

            var leftU = ReadProjectionRange(left.BlendTrim);
            var rightU = ReadProjectionRange(right.BlendTrim);
            var leftV = ReadProjectionRange(left.CylinderTrim, otherAxis: true);
            var rightV = ReadProjectionRange(right.CylinderTrim, otherAxis: true);
            if (!(leftU.Max + tolerance < rightU.Min) ||
                !(leftV.Max + roundoff < rightV.Min || rightV.Max + roundoff < leftV.Min))
                return false;
            var blend = full.Extract(new(new(leftU.Min, rightU.Max), full.ActiveSurfaceBounds.V));
            if (!ClearsOpenRoundFaces(body, first.Id, second.Id, near.Id, far.Id, blend, tolerance) ||
                !TrySewSeamAwayNotchRibs(body, guide, first, second, left, right, blend, label, tolerance, roundoff, token, out result))
                return false;
            made = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        static ParameterInterval ReadProjectionRange(BSplineCurve trim, bool otherAxis = false)
        {
            var range = ParameterInterval.Empty;
            foreach (var point in trim.ControlPoints)
                range = range.Include(otherAxis ? point.Y : point.X);
            return range;
        }

        static OpenCapSite SwapCapOwners(OpenCapSite site) => site with
        {
            First = site.Second,
            Second = site.First,
            FirstEnd = site.SecondEnd,
            SecondEnd = site.FirstEnd,
        };
    }

    private static bool ProveNotchCylinderChart(BrepFace face, CylinderFaceLabel label, double roundoff)
    {
        var form = face.Surface;
        var domain = form.ActiveSurfaceBounds;
        if (form is not { DegreeU: 1, DegreeV: 2, ControlPointCountU: 2, ControlPointCountV: 9 } ||
            face.ModeledDomain is { } modeled && modeled != domain || !HasConsumedWallClock(form.KnotsV, domain.V) ||
            !form.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)))
            return false;
        var reference = SurfaceSplineForm.Create(label, new Bounds2d(0, domain.U.Min, Math.Tau, domain.U.Max)).Spline.SwapUV();
        // The Boolean can reverse the wall's angular chart relative to the label.
        // Use either orientation as a certificate without changing the stored chart.
        return Matches(reference) || Matches(reference.ReverseV());

        bool Matches(BSplineSurface expected)
        {
            if (!form.Weights.SequenceEqual(expected.Weights))
                return false;
            for (var i = 0; i < form.ControlPoints.Length; i++)
                if (!CurveGapQueries.TryBoundPointDistance(form.ControlPoints[i], expected.ControlPoints[i], out var gap) || gap > roundoff)
                    return false;
            return true;
        }
    }

    private static bool ProveNotchRimTrims(Brep body, BrepEdgeId id, BrepFaceId floor, BrepFaceId cylinder,
        double tolerance, double roundoff, CancellationToken token)
    {
        var edge = body.GetEdge(id);
        if (edge.Curve is not BSplineCurve spatial ||
            !edge.Interval.HasSameBounds(spatial.DomainStart, spatial.DomainEnd) ||
            body.GetRadialEdgeUses(id) is not [var a, var b] ||
            (a.Face, b.Face) != (floor, cylinder) && (a.Face, b.Face) != (cylinder, floor))
            return false;
        foreach (var use in body.GetRadialEdgeUses(id))
        {
            token.ThrowIfCancellationRequested();
            var owner = body.GetFace(use.Face);
            var trim = body.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.Edge != id || trim.IsReversed != use.IsUpper || trim.ParameterCurve is not { } active ||
                !edge.Interval.HasSameBounds(active.DomainStart, active.DomainEnd))
                return false;
            var parameters = active is BoundedUvCurve held ? held.Source : active;
            var domain = owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds;
            if (use.Face == cylinder)
            {
                if (!CurveGapQueries.TryBoundLiftGapInDomain(spatial, parameters, owner.Surface, domain, edge.Interval,
                        tolerance, token, out var bound, allowPolynomialTaylor: true, usePolynomialPieces: true) || !(bound <= tolerance))
                    return false;
            }
            else if (!ProveAffineRimLift(spatial, parameters, owner, domain, tolerance, roundoff))
                return false;
        }
        return true;
    }

    private static bool ProveAffineRimLift(BSplineCurve spatial, ICurve3d parameters, BrepFace owner, Bounds2d domain,
        double tolerance, double roundoff)
    {
        if (owner.Plane is not { } plane || owner.Surface is not
                { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } ||
            !domain.IsValid || parameters is not HomogeneousBSplineCurve2d uv || spatial.Weights.IsEmpty ||
            spatial.Degree != uv.Degree || !spatial.Knots.SequenceEqual(uv.Knots) ||
            spatial.ControlPoints.Length != uv.ControlPoints.Length)
            return false;

        var origin = new RoundedVector3d(plane.Origin);
        var axisU = new RoundedVector3d(plane.AxisU);
        var axisV = new RoundedVector3d(plane.AxisV);
        var uScale = axisU.ScaledLength();
        var vScale = axisV.ScaledLength();
        var formDebit = Brep.BoundEdgeTrimPlaneForm(plane, owner.Surface);
        for (var i = 0; i < spatial.ControlPoints.Length; i++)
        {
            var control = uv.ControlPoints[i];
            var weight = spatial.Weights[i];
            if (!(weight > 0 && weight == control.Weight))
                return false;
            var u = ((RoundedInterval)control.Numerator.X).TightDivide(weight);
            var v = ((RoundedInterval)control.Numerator.Y).TightDivide(weight);
            var residual = (new RoundedVector3d(spatial.ControlPoints[i]) - origin - axisU * u - axisV * v).ScaledLength();
            // The shared positive rational basis bounds the affine lift and both chart-clamp
            // distances by their control maxima. Count the possible outward rounding at the rim.
            var clamp = uScale.TightMultiply(ClampDistance(u, domain.U)).TightAdd(vScale.TightMultiply(ClampDistance(v, domain.V)));
            if (!(clamp.High <= roundoff && residual.TightAdd(clamp).TightAdd(formDebit).High <= tolerance))
                return false;
        }
        return true;

        static double ClampDistance(RoundedInterval coordinate, ParameterInterval domain) =>
            Math.Max(0, Math.Max(((RoundedInterval)domain.Min).TightSubtract(coordinate).High,
                coordinate.TightSubtract(domain.Max).High));
    }

    private static bool TryFitNotchRib(Brep body, OpenCapSite end, BrepVertexId vertex, Vector3d along, BrepFace owner,
        CylinderFaceLabel cylinder, BSplineSurface blend, double tolerance, double roundoff, CancellationToken token,
        [NotNullWhen(true)] out CylinderNotchRib? result)
    {
        result = null;
        var cap = owner.Surface;
        var capDomain = cap.ActiveSurfaceBounds;
        var blendDomain = blend.ActiveSurfaceBounds;
        var uses = body.GetLoop(end.Loop).Edges.ToArray();
        var rim = uses.Single(use => use.Edge == end.First);
        var generator = uses.Single(use => use.Edge == end.Second);
        if (!ReadBoundary(rim, fixedU: true, out var rimNear, out var rimFar) ||
            !ReadBoundary(generator, fixedU: false, out var wallNear, out var wallFar) ||
            Math.Abs(rimNear.X - wallNear.X) > OpenChartRoundoff(capDomain.U) ||
            Math.Abs(rimNear.Y - wallNear.Y) > OpenChartRoundoff(capDomain.V))
            return false;
        var window = new Bounds2d(new ParameterInterval(rimNear.X, wallFar.X).Include(wallNear.X),
            new ParameterInterval(rimNear.Y, rimFar.Y).Include(wallNear.Y));
        if (!(window.Width > 0 && window.Height > 0) || !capDomain.Contains(window.Min) || !capDomain.Contains(window.Max))
            return false;

        var corner = body.GetVertex(vertex).Point;
        var axis = cylinder.Frame.ZAxis;
        var center = cylinder.Frame.Origin;
        var across = axis.Cross(along);
        var offset = corner.OffsetFrom(center);
        var branch = Math.Sign(offset.Dot(along));
        if (branch == 0 || !offset.Subtract(axis.Scale(offset.Dot(axis))).TryNormalizeDirection(out var reference))
            return false;
        var increasing = axis.Cross(reference);
        var profile = blend.CreateIsoCurveAtU(0);
        if (!ProveMonotone(across) || !ProveMonotone(axis))
            return false;
        var lateral = ParameterInterval.Empty;
        foreach (var point in profile.ControlPoints)
            lateral = lateral.Include(point.OffsetFrom(center).Dot(across));
        if (!(cylinder.Radius - lateral.MaximumMagnitude > 32 * tolerance) ||
            !(lateral.Min > roundoff || lateral.Max < -roundoff))
            return false;

        var sampledU = window.U.Midpoint;
        var phiA = Angle(cap.Evaluate(sampledU, window.V.Min));
        var phiB = Angle(cap.Evaluate(sampledU, window.V.Max));
        var axialStart = cap.Evaluate(capDomain.U.Min, window.V.Min).OffsetFrom(center).Dot(axis);
        var axialEnd = cap.Evaluate(capDomain.U.Max, window.V.Min).OffsetFrom(center).Dot(axis);
        var axialScale = (axialEnd - axialStart) / capDomain.Width;
        if (!(Math.Abs(phiB - phiA) > AngularRoundoff && Math.Abs(phiB - phiA) < Math.PI - AngularRoundoff) ||
            !(axialScale > 0 && double.IsFinite(axialScale)))
            return false;

        var fit = SurfaceIntersections.FitMonotoneSplineSection(blend, blendDomain, cap, capDomain, corner, blendDomain.V,
            Read, tolerance / 8, Derivative);
        if (!TryHoldContact(rim, fit.Curve.ControlPoints[0], out var firstPoint, out var firstUv, out var firstClock) ||
            !TryHoldContact(generator, fit.Curve.ControlPoints[^1], out var secondPoint, out var secondUv, out var secondClock))
            return false;
        var curve = WithOpenTrimEnds(fit.Curve, firstPoint, secondPoint);
        var onCap = WithOpenTrimEnds(fit.SecondParameters, firstUv, secondUv);
        var onBlend = WithOpenTrimEnds(fit.FirstParameters, BlendEndpoint(firstPoint, blendDomain.V.Min),
            BlendEndpoint(secondPoint, blendDomain.V.Max));
        var clock = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!HasInsideControls(onCap, capDomain) || !HasInsideControls(onBlend, blendDomain) ||
            !CurveGapQueries.TryBoundLiftGapInDomain(curve, onBlend, blend, blendDomain, clock, tolerance / 2, token, out _,
                allowPolynomialTaylor: true, usePolynomialPieces: true) ||
            !CurveGapQueries.TryBoundLiftGapInDomain(curve, onCap, cap, capDomain, clock, tolerance / 2, token, out _,
                allowPolynomialTaylor: true, usePolynomialPieces: true))
            return false;
        var contacts = body.ClassifyFaceCurve(end.Id, new CurveOnSurface(cap, onCap, capDomain), tolerance, token).Intervals;
        if (contacts.IsEmpty || contacts[0].Start.Parameter != clock.Min || contacts[^1].End.Parameter != clock.Max)
            return false;
        foreach (var part in contacts)
            if (part.Midpoint.Classification.Location != BrepFacePointLocation.Outside)
                return false;
        result = new(end, vertex, curve, onBlend, onCap, firstClock, secondClock);
        return true;

        bool ReadBoundary(BrepEdgeUse use, bool fixedU, out Point3d near, out Point3d far)
        {
            near = far = default;
            var edge = body.GetEdge(use.Edge);
            if (edge.StartVertex != vertex && edge.EndVertex != vertex || edge.Curve is not (LineSegment3d or BSplineCurve) ||
                BrepCurveGeometry.ReadExactAffineSpline(use.ParameterCurve, edge.Interval) is not { } raw)
                return false;
            var reverse = edge.EndVertex == vertex;
            var points = raw.ControlPoints.ToArray();
            if (reverse)
                Array.Reverse(points);
            near = points[0];
            far = points[^1];
            var fixedAxis = fixedU ? capDomain.U : capDomain.V;
            var active = fixedU ? near.X : near.Y;
            var sign = Math.Sign((fixedU ? far.Y - near.Y : far.X - near.X));
            if (sign == 0)
                return false;
            foreach (var weight in raw.Weights)
                if (!(weight > 0))
                    return false;
            for (var i = 0; i < points.Length; i++)
            {
                if (Math.Abs((fixedU ? points[i].X : points[i].Y) - active) > OpenChartRoundoff(fixedAxis))
                    return false;
                if (i > 0 && sign * (fixedU ? points[i].Y - points[i - 1].Y : points[i].X - points[i - 1].X) < 0)
                    return false;
            }
            return true;
        }

        bool ProveMonotone(Vector3d direction)
        {
            if (profile is not { IsClamped: true, ControlPoints.Length: 2 or 3 })
                return false;
            var points = profile.ControlPoints;
            var sign = Math.Sign(points[^1].OffsetFrom(points[0]).Dot(direction));
            if (sign == 0)
                return false;
            foreach (var weight in profile.Weights)
                if (!(weight > 0))
                    return false;
            for (var i = 1; i < points.Length; i++)
                if (sign * points[i].OffsetFrom(points[i - 1]).Dot(direction) < -roundoff)
                    return false;
            return true;
        }

        double Angle(Point3d point)
        {
            var radial = point.OffsetFrom(center);
            return Math.Atan2(radial.Dot(increasing), radial.Dot(reference));
        }

        (Point3d Point, double U, double X, double Y) Root(double t)
        {
            var point = profile.Evaluate(t);
            var relative = point.OffsetFrom(center);
            var y = relative.Dot(across);
            var x = branch * Math.Sqrt((cylinder.Radius - y) * (cylinder.Radius + y));
            var u = x - relative.Dot(along);
            return (point.Along(along, u), u, x, y);
        }

        (Point2d First, Point2d Second) Read(double t)
        {
            token.ThrowIfCancellationRequested();
            var (point, u, _, _) = Root(t);
            var phi = Angle(point);
            var height = capDomain.U.Min + (point.OffsetFrom(center).Dot(axis) - axialStart) / axialScale;
            var angularRoundoff = roundoff / cylinder.Radius;
            if (!(phi + angularRoundoff >= Math.Min(phiA, phiB) && phi - angularRoundoff <= Math.Max(phiA, phiB)) ||
                !window.U.Contains(height, roundoff) || !blendDomain.U.Contains(u))
                throw new ArithmeticException("The notch rib leaves its original cylinder chart.");
            var low = window.V.Min;
            var high = window.V.Max;
            for (var i = 0; i < 53; i++)
            {
                var middle = double.Lerp(low, high, .5);
                if ((Angle(cap.Evaluate(sampledU, middle)) < phi) == (phiB > phiA))
                    low = middle;
                else
                    high = middle;
            }
            return (new(u, t), new(window.U.Clamp(height), double.Lerp(low, high, .5)));
        }

        (Vector2d First, Vector2d Second) Derivative(double t)
        {
            var (_, uv) = Read(t);
            var (_, _, x, y) = Root(t);
            var (_, tangent) = profile.EvaluateWithDerivative(t);
            var du = -y * tangent.Dot(across) / x - tangent.Dot(along);
            var spatial = tangent.Add(along.Scale(du));
            var (_, _, ring) = cap.EvaluateWithDerivatives(uv.X, uv.Y);
            return (new(du, 1), new(spatial.Dot(axis) / axialScale, spatial.Dot(ring) / ring.LengthSquared));
        }

        bool TryHoldContact(BrepEdgeUse use, Point3d target, out Point3d point, out Point3d uv, out ParameterInterval clock)
        {
            point = uv = default;
            clock = default;
            var edge = body.GetEdge(use.Edge);
            var hits = edge.Curve.SolvePoint(target, new(CurvePointQuery.Intersect, roundoff), edge.Interval);
            if (hits is not [var hit] || hit.Parameters.Length != 0 ||
                !(edge.Interval.Min < hit.Parameters.Min && hit.Parameters.Min < edge.Interval.Max))
                return false;
            var t = hit.Parameters.Min;
            var fromStart = edge.StartVertex == vertex;
            var limit = fromStart ? SplineKnotSide.Right : SplineKnotSide.Left;
            point = edge.Curve.Evaluate(t, limit);
            uv = use.ParameterCurve.Evaluate(t, limit);
            clock = fromStart ? new(t, edge.Interval.Max) : new(edge.Interval.Min, t);
            return uv.IsFinite && uv.Z == 0 && capDomain.Contains(new Point2d(uv.X, uv.Y)) &&
                CurveGapQueries.TryBoundPointDistance(point, target, out var spatial) && spatial <= roundoff &&
                CurveGapQueries.TryBoundPointDistance(point, cap.Evaluate(uv.X, uv.Y), out var lifted) && lifted <= roundoff;
        }

        Point3d BlendEndpoint(Point3d point, double t) => new(point.OffsetFrom(profile.Evaluate(t)).Dot(along), t, 0);

        static bool HasInsideControls(BSplineCurve trim, Bounds2d domain) =>
            trim.Weights.IsEmpty && trim.ControlPoints.ToArray().All(point => domain.Contains(new Point2d(point.X, point.Y)));
    }
}
