// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the tangent continuation and independent End cuts in solidcore/src/blend/fillet_solver/p4.rs
// and blend/fillet_corner/topology/end_smooth.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record CylinderRetryHeldEnd(BrepVertexId Vertex, BrepFaceId PlaneFace, BrepEdgeId TangentRuling,
        BrepEdgeId PocketContinuation, Point3d ContinuationEnd, Vector3d Radial, Plane3d EndPlane);

    internal sealed record PreparedCylinderRetry(BrepEdgeId Guide, BrepFaceId CylinderFace, BrepFaceId PocketFace,
        CylinderRetryHeldEnd Near, CylinderRetryHeldEnd Far, Point3d CenterTransition, CylinderRetryRails Rails);

    internal static PreparedCylinderRetry? TryPrepareCylinderRetry(Brep body, BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken = default) => body.TryPrepareCylinderRetry(selection, tolerance, cancellationToken);
}

public sealed partial class Brep
{
    internal ExactRoundBuilder.PreparedCylinderRetry? TryPrepareCylinderRetry(BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)selection.Edge.Index >= (uint)_edges.Length || !(tolerance > 0 && tolerance <= Tolerance) ||
            !(selection.Radius > 32 * tolerance && double.IsFinite(selection.Radius)) ||
            GetMaterialCensus() != (1, 0) || !IsManifoldSolid)
            return null;
        try
        {
            var edge = GetEdge(selection.Edge);
            if (edge.CurveLabel is not null || edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
                GetRadialEdgeUses(selection.Edge) is not [var first, var second] || first.Face == second.Face)
                return null;
            var (wall, pocket) = GetFace(first.Face).SurfaceLabel is CylinderFaceLabel
                ? (first.Face, second.Face) : (second.Face, first.Face);
            if (GetFace(wall) is not { SurfaceLabel: CylinderFaceLabel cylinder, Loops.Length: 1,
                    DraftedSurface: null, ProceduralBlend: null, ProceduralSweep: null } work ||
                GetFace(pocket) is not { SurfaceLabel: SphereFaceLabel sphere, DraftedSurface: null,
                    ProceduralBlend: null, ProceduralSweep: null } cavity ||
                work.Surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 3, ControlPointCountV: 2 } patch ||
                !(cylinder.Radius - selection.Radius > 32 * tolerance) ||
                !patch.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ||
                !cavity.Surface.LiesOnAnalyticSupport(new SphereSurface3d(sphere.Frame, sphere.Radius)) ||
                !HasPastEndSupportSense(wall, pocket, cylinder, sphere) || !HasPastEndOffsetSense(selection.Edge, wall, pocket))
                return null;

            var proof = tolerance / 8;
            if (ReadRetryHeldEnd(selection.Edge, wall, pocket, start, edge, cylinder, sphere, proof) is not { } a ||
                ReadRetryHeldEnd(selection.Edge, wall, pocket, end, edge, cylinder, sphere, proof) is not { } b ||
                a.PlaneFace == b.PlaneFace || !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;
            var centerDelta = cylinder.Frame.Origin.OffsetFrom(sphere.Frame.Origin);
            var (far, near) = centerDelta.Dot(a.Radial) > centerDelta.Dot(b.Radial) ? (a, b) : (b, a);
            if (!Frame3d.TryCreateFromStep(cylinder.Frame.Origin, far.Radial.Cross(near.Radial), far.Radial, out var frame) ||
                Math.Abs(far.Radial.Dot(near.Radial)) * cylinder.Radius > proof)
                return null;

            var planeFace = GetFace(far.PlaneFace);
            var plane = planeFace.Plane!;
            if (!TryGetFaceNormalAtUv(ReadOutwardFaceUse(far.PlaneFace), planeFace.Surface.ActiveSurfaceBounds.Midpoint, out var normal) ||
                !(normal.Direction.Dot(frame.XAxis) > .5 + 2 * normal.ErrorBound) ||
                !ReadRetrySearchWindows(patch, frame, cylinder.Radius, sphere, near, far, selection.Radius, tolerance, cancellationToken,
                    out var windows))
                return null;

            var offsetSphere = new SphereSurface3d(windows.SphereFrame, sphere.Radius + selection.Radius);
            var offsetCylinder = new CylinderSurface3d(frame, cylinder.Radius - selection.Radius);
            var curved = SurfaceIntersections.IntersectRegularRetrySphereCylinder(offsetSphere, windows.SphereWindow, offsetCylinder,
                windows.CylinderWindow, tolerance);
            var flat = SurfaceIntersections.IntersectSpherePlane(offsetSphere, windows.SphereWindow, windows.Plane,
                windows.PlaneWindow, tolerance);
            if (ExactRoundBuilder.TryBuildCylinderRetryRails(curved, flat, new CylinderSurface3d(frame, cylinder.Radius),
                    new SphereSurface3d(sphere.Frame, sphere.Radius), plane, windows.Plane, windows.PlaneWindow,
                    near.EndPlane, far.EndPlane, windows.Transition, selection.Radius, tolerance, cancellationToken) is not { } rails)
                return null;
            return new(selection.Edge, wall, pocket, near, far, windows.Transition, rails);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private ExactRoundBuilder.CylinderRetryHeldEnd? ReadRetryHeldEnd(BrepEdgeId selected, BrepFaceId wall, BrepFaceId pocket,
        BrepVertexId vertex, BrepEdge guide, CylinderFaceLabel cylinder, SphereFaceLabel sphere, double proof)
    {
        if (!TryReadPastEndTangentRail(wall, selected, vertex, cylinder, proof, out var ruling))
            return null;
        var incident = Enumerable.Range(0, _edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
            GetEdge(id).StartVertex == vertex || GetEdge(id).EndVertex == vertex).ToArray();
        var tangent = incident.Where(id => id != selected && GetRadialEdgeUses(id).ToArray().Any(use => use.Face == wall)).ToArray();
        if (incident.Length != 3 || tangent is not [var rulingId] || GetRadialEdgeUses(rulingId) is not [var a, var b])
            return null;
        var planar = a.Face == wall ? b.Face : a.Face;
        var continuation = incident.Single(id => id != selected && id != rulingId);
        var next = GetEdge(continuation);
        if (GetFace(planar).Plane is not { } plane || next.CurveLabel is not Circle3d circle ||
            GetRadialEdgeUses(continuation) is not [var left, var right] ||
            !((left.Face == pocket && right.Face == planar) || (left.Face == planar && right.Face == pocket)) ||
            (next.StartVertex == vertex ? next.EndVertex : next.StartVertex) is not { } other || other == vertex ||
            !HomogeneousBSplineCurve.MatchesConic(next.Curve, circle.Frame, circle.Radius, circle.Radius))
            return null;

        var frame = cylinder.Frame;
        var radial = (ruling.RadialAxis == 0 ? frame.XAxis : frame.YAxis).Scale(ruling.Sign);
        var circleCenter = circle.Frame.Origin;
        var centerOffset = circleCenter.OffsetFrom(sphere.Frame.Origin);
        var sphereStation = centerOffset.Dot(radial);
        var scale = Math.Max(sphere.Radius, cylinder.Radius);
        if (circle.Frame.ZAxis.Cross(radial).Length * scale > proof ||
            centerOffset.Subtract(radial.Scale(sphereStation)).Length > proof ||
            Math.Abs(Math.Abs(circle.Radius) - Math.Sqrt(Math.Max(0, (sphere.Radius - sphereStation) * (sphere.Radius + sphereStation)))) > proof ||
            Math.Abs(circleCenter.GetSignedProjection(plane.Origin, radial)) > proof ||
            !RetryReadEndJet(guide, vertex, ruling.End, proof, out var planeOrigin, out var guideDirection, out var guideBound) ||
            !RetryReadEndJet(next, vertex, ruling.End, proof, out _, out _, out var circleBound))
            return null;

        var cross = Unit(new RoundedVector3d(radial).Cross(new RoundedVector3d(ruling.End) - new RoundedVector3d(sphere.Frame.Origin)));
        if (cross.Dot(guideBound).High < 0)
            cross *= -1;
        if (!((cross - guideBound).ScaledLength().High * scale <= proof &&
            (guideBound + circleBound).ScaledLength().High * scale <= proof))
            return null;
        return new(vertex, planar, rulingId, continuation, GetVertex(other).Point, radial, new(planeOrigin, guideDirection));
    }

    private static bool RetryReadEndJet(BrepEdge edge, BrepVertexId vertex, Point3d held, double proof, out Point3d position,
        out Vector3d direction, out RoundedVector3d unit)
    {
        position = default;
        direction = default;
        unit = default;
        var atStart = edge.StartVertex == vertex;
        var sign = atStart ? 1 : -1;
        var parameter = atStart ? edge.Interval.Min : edge.Interval.Max;
        var side = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
        if (!SurfaceCertification.TryReadGapCurveJet(edge.Curve, parameter, 1, side, out var proofJet) ||
            !((proofJet.Position - new RoundedVector3d(held)).ScaledLength().High <= proof))
            return false;
        var jet = edge.Curve.EvaluateJet(parameter, side);
        position = jet.Position;
        unit = Unit(proofJet.First * sign);
        return unit.IsFinite && jet.FirstDerivative.Scale(sign).TryNormalizeDirection(out direction);
    }

    private static bool ReadRetrySearchWindows(BSplineSurface patch, Frame3d frame, double cylinderRadius, SphereFaceLabel sphere,
        ExactRoundBuilder.CylinderRetryHeldEnd near, ExactRoundBuilder.CylinderRetryHeldEnd far, double radius, double tolerance,
        CancellationToken cancellationToken, out CylinderRetryWindows windows)
    {
        windows = default;
        var originalCenter = sphere.Frame.Origin;
        var axis = frame.ZAxis;
        var sphereAt = frame.ToLocal(originalCenter);
        var a = -sphereAt.X;
        var b = -sphereAt.Y;
        var wallRadius = cylinderRadius - radius;
        var sphereRadius = sphere.Radius + radius;
        var pad = 16 * tolerance;
        var scale = Math.Max(Math.Max(frame.Origin.MaximumMagnitude, originalCenter.MaximumMagnitude), sphereRadius);
        if (!(a > pad && b < -pad && sphereRadius > radius && double.IsFinite(sphereRadius) &&
            CertifiedGeometry.Gamma(64) * scale <= tolerance / 16))
            return false;
        var boundCenter = new RoundedVector3d(originalCenter);
        var boundFrame = new RoundedVector3d(frame.Origin);
        var xAxis = new RoundedVector3d(frame.XAxis);
        var yAxis = new RoundedVector3d(frame.YAxis);
        var zAxis = new RoundedVector3d(axis);
        foreach (var control in patch.ControlPoints)
        {
            var point = new RoundedVector3d(control);
            if (!((point - boundCenter).Dot(zAxis).Low > pad && (point - boundFrame).Dot(xAxis).Low >= -tolerance &&
                (point - boundFrame).Dot(yAxis).Low >= -tolerance))
                return false;
        }
        // The physical branch stays on the cylinder-facing side of the sphere's axial plane.
        // On the quarter the transverse squared distance strictly decreases, so the endpoint heights enclose it.
        var wallHeight = RetryAxialHeight(sphereRadius, a + wallRadius, b);
        var nearHeight = RetryAxialHeight(sphereRadius, a, b + wallRadius);
        if (!(wallHeight.Low > pad && nearHeight.Low > wallHeight.High))
            return false;
        var h0 = sphereAt.Z + new ParameterInterval(wallHeight.Low, wallHeight.High).Midpoint;
        var transition = frame.ToWorld(new Point3d(wallRadius, 0, h0));
        var plane = new PlanarSurface3d(transition, frame.YAxis.Scale(-1), axis.Scale(-1));
        var flatLimit = far.ContinuationEnd.OffsetFrom(far.EndPlane.Origin).Dot(plane.AxisU);
        var across = Math.Min(wallRadius / 2, flatLimit);
        if (!(across > pad) || !FindRetryFarWidth(out across, out var farHeight) ||
            !RetryEndSide(Center(wallRadius, 0, wallHeight), near.EndPlane, frame, cylinderRadius, wallRadius, originalCenter,
                sphere.Radius / sphereRadius, curved: true, positive: true, pad) ||
            !RetryEndSide(Center(0, wallRadius, nearHeight), near.EndPlane, frame, cylinderRadius, wallRadius, originalCenter,
                sphere.Radius / sphereRadius, curved: true, positive: false, pad))
            return false;

        var lowHeight = Math.Min(wallHeight.Low, farHeight.Low);
        var highHeight = Math.Max(wallHeight.High, nearHeight.High);
        // Sphere X = -cylinder Y, sphere Y = -cylinder Z and sphere Z = cylinder X.
        // The common sphere window covers both centre branches before clipping to the End planes.
        var longitude = new RoundedInterval(-b - wallRadius - pad, -b + across + pad) / new RoundedInterval(lowHeight, highHeight);
        var latitude = new RoundedInterval(a - pad, a + wallRadius + pad) / sphereRadius;
        var anglePad = pad / sphereRadius;
        if (!longitude.IsFinite || !(latitude.Low > -1 && latitude.High < 1) ||
            !Frame3d.TryCreateFromStep(originalCenter, frame.XAxis, frame.YAxis.Scale(-1), out var sphereFrame))
            return false;
        var sphereWindow = new Bounds2d(-Math.PI / 2 + Math.Atan(longitude.Low) - anglePad, Math.Asin(latitude.Low) - anglePad,
            -Math.PI / 2 + Math.Atan(longitude.High) + anglePad, Math.Asin(latitude.High) + anglePad);
        var cylinderWindow = new Bounds2d(0, sphereAt.Z + wallHeight.Low - pad, Math.PI / 2, sphereAt.Z + nearHeight.High + pad);
        var planeWindow = new Bounds2d(0, -pad, across, wallHeight.High - farHeight.Low + pad);
        windows = new(sphereFrame, sphereWindow, cylinderWindow, plane, planeWindow, transition);
        return true;

        RoundedVector3d Center(double farCoordinate, double nearCoordinate, RoundedInterval height) =>
            boundFrame + xAxis * farCoordinate + yAxis * nearCoordinate + zAxis * ((RoundedInterval)sphereAt.Z + height);

        bool FindRetryFarWidth(out double width, out RoundedInterval height)
        {
            width = Math.Min(wallRadius / 2, flatLimit);
            height = default;
            var factor = sphere.Radius / sphereRadius;
            if (!RetryEndSide(Center(wallRadius, 0, wallHeight), far.EndPlane, frame, cylinderRadius, wallRadius,
                    originalCenter, factor, curved: false, positive: true, pad))
                return false;
            for (var i = 0; i < 8; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                height = RetryAxialHeight(sphereRadius, a + wallRadius, b - width);
                if (!(height.Low > pad))
                    return false;
                if (RetryEndSide(Center(wallRadius, -width, height), far.EndPlane, frame, cylinderRadius, wallRadius,
                        originalCenter, factor, curved: false, positive: false, pad))
                    return true;
                var next = Math.Min(flatLimit, 2 * width);
                if (!(next > width))
                    return false;
                width = next;
            }
            return false;
        }
    }

    private static RoundedInterval RetryAxialHeight(double radius, double x, double y) =>
        Root(((RoundedInterval)radius).Square() - ((RoundedInterval)x).Square() - ((RoundedInterval)y).Square());

    private static bool RetryEndSide(RoundedVector3d center, Plane3d plane, Frame3d frame, double radius, double offsetRadius,
        Point3d sphereCenter, double sphereFactor, bool curved, bool positive, double margin)
    {
        var axis = new RoundedVector3d(frame.ZAxis);
        var local = center - new RoundedVector3d(frame.Origin);
        var wall = curved ? center + (local - axis * local.Dot(axis)) * (radius / offsetRadius - 1) :
            center + new RoundedVector3d(frame.XAxis) * (radius - offsetRadius);
        var pocket = new RoundedVector3d(sphereCenter) + (center - new RoundedVector3d(sphereCenter)) * sphereFactor;
        var position = new RoundedVector3d(plane.Origin);
        var normal = new RoundedVector3d(plane.Normal) * (positive ? 1 : -1);
        return (center - position).Dot(normal).Low > margin && (wall - position).Dot(normal).Low > margin &&
            (pocket - position).Dot(normal).Low > margin;
    }

    private readonly record struct CylinderRetryWindows(Frame3d SphereFrame, Bounds2d SphereWindow, Bounds2d CylinderWindow,
        PlanarSurface3d Plane, Bounds2d PlaneWindow, Point3d Transition);
}
