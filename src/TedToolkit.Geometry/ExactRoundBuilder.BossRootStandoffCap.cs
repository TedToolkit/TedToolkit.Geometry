// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the analytic end plane and tolerated cylinder seam of SolidCore #20421.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record BossRootStandoffCap(PlanarTaperFace Face, PlanarSurface3d Plane, double PlaneFormDebit,
        BossRootStandoffGenerator Generator);

    private sealed record BossRootStandoffGenerator(BrepEdgeId Edge, BrepVertexId NearVertex, BrepVertexId FarVertex,
        ICurve3d Carrier, ICurve3d CapTrim, ParameterInterval Clock, double NearParameter, Point3d NearPoint, Point3d FarPoint,
        Interval SignedStandoff, double CapLiftBound, double Allowance)
    {
        internal bool UsesNominalRoundoff { get; init; }

        internal bool FitsExtension(BrepEdgeId edge, Point3d contact, double tolerance)
        {
            if (edge != Edge || !(double.IsFinite(tolerance) && tolerance > 0))
                return false;
            var near = new RoundedVector3d(NearPoint);
            var direction = near - new RoundedVector3d(FarPoint);
            var length = direction.ScaledLength();
            if (!length.IsFinite || !(length.Low > 0))
                return false;
            var shift = new RoundedVector3d(contact) - near;
            var unit = direction / length;
            // Extend the actual cylinder generator from its own end, which stands off the cap.
            return shift.Dot(unit).Low > tolerance && shift.Cross(unit).ScaledLength().High <= tolerance / 2;
        }
    }

    private static bool TryReadBossRootStandoffCap(Brep body, BrepFaceUse side, BrepFaceId wall, CylinderFaceLabel cylinder,
        OpenCapSite site, BrepVertexId outer, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out BossRootStandoffCap? cap)
    {
        cap = null;
        if (side.Face != site.Id || side.Face == wall || !(double.IsFinite(tolerance) && tolerance > 0 &&
               double.IsFinite(body.Tolerance) && body.Tolerance > tolerance && cylinder.Radius > 0) ||
            body.GetFace(wall).SurfaceLabel is not CylinderFaceLabel heldCylinder || heldCylinder != cylinder)
            return false;
        var face = body.GetFace(site.Id);
        if (face is not { Plane: { } plane, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                DraftedSurface: null, ScrewSweepDefinition: null, MassAttribute: null, Loops.Length: 1 } ||
            face.Loops[0] != site.Loop || face.ModeledDomain is not { } domain ||
            !AffineSurfaceChart.TryCreate(face.Surface, out var chart))
            return false;
        var form = face.NurbsForm;
        if (form is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 } ||
            !form.Weights.IsEmpty || form.ActiveSurfaceBounds != domain || chart.U != domain.U || chart.V != domain.V ||
            !form.KnotsU.SequenceEqual(new[] { domain.U.Min, domain.U.Min, domain.U.Max, domain.U.Max }) ||
            !form.KnotsV.SequenceEqual(new[] { domain.V.Min, domain.V.Min, domain.V.Max, domain.V.Max }))
            return false;
        var formDebit = Brep.BoundEdgeTrimPlaneForm(plane, form);
        if (!(formDebit <= tolerance / 8))
            return false;

        var seam = body.GetEdge(site.First);
        if (seam.StartVertex is not { } a || seam.EndVertex is not { } b || a == b || a != outer && b != outer ||
            !TryReadStandoffUnitLine(seam, tolerance / 8, cancellationToken, out var first, out var last, out _) ||
            body.GetRadialEdgeUses(site.First) is not [var left, var right] || left.IsUpper == right.IsUpper ||
            !((left.Face == wall && right.Face == site.Id) || (left.Face == site.Id && right.Face == wall)))
            return false;
        var nearParameter = a == outer ? 0d : 1d;
        var far = a == outer ? b : a;
        var nearPoint = a == outer ? first : last;
        var farPoint = a == outer ? last : first;
        var capLimit = Limit(body.Tolerance, face.Tolerance);
        var seamAllowance = Limit(Limit(Limit(capLimit, seam.Tolerance), body.GetVertex(outer).Tolerance), body.GetVertex(far).Tolerance);
        if (!(seam.Tolerance > tolerance && body.GetVertex(far).Tolerance > tolerance && seamAllowance > tolerance))
            return false;

        var planeOrigin = new RoundedVector3d(plane.Origin);
        var uAxis = new RoundedVector3d(plane.AxisU);
        var vAxis = new RoundedVector3d(plane.AxisV);
        var normal = uAxis.Cross(vAxis);
        var normalLength = normal.ScaledLength();
        var cylinderAxis = new RoundedVector3d(cylinder.Frame.ZAxis);
        var cylinderOrigin = new RoundedVector3d(cylinder.Frame.Origin);
        var axisLengthSquared = cylinderAxis.LengthSquared();
        if (!normalLength.IsFinite || !(normalLength.Low > 0) || !axisLengthSquared.IsFinite || !(axisLengthSquared.Low > 0))
            return false;
        normal /= normalLength;
        var radialA = Radial(first);
        var radialB = Radial(last);
        if (radialA.Dot(normal).High < 0)
            normal *= (Interval)(-1);
        var radialTarget = normal * cylinder.Radius;
        if (!((radialA - radialTarget).ScaledLength().High <= tolerance / 8 &&
              (radialB - radialTarget).ScaledLength().High <= tolerance / 8))
            return false;
        var firstGap = (new RoundedVector3d(first) - planeOrigin).Dot(normal);
        var lastGap = (new RoundedVector3d(last) - planeOrigin).Dot(normal);
        var standoff = firstGap.Hull(lastGap);
        var cornerScale = Math.Max(plane.Origin.MaximumMagnitude, Math.Max(first.MaximumMagnitude, last.MaximumMagnitude));
        var outside = !CoincidenceTolerance.IsWithinContact(-standoff.High, 0, cornerScale);
        // A nominal inward contact may exceed the body scalar by the rounding of its two
        // independently computed surfaces. Require that the held generator already carries
        // this measured separation and that both of its vertices have explicit contact zones.
        var nominalReach = CoincidenceTolerance.GetReach(seamAllowance, 0, cornerScale, 0);
        var usesNominalRoundoff = !outside && seamAllowance == body.Tolerance &&
            standoff.Low > 0 && standoff.Magnitude > seamAllowance && standoff.Magnitude <= seam.Tolerance &&
            standoff.Magnitude <= nominalReach && body.GetVertex(outer).Tolerance > seamAllowance &&
            body.GetVertex(far).Tolerance > seamAllowance;
        var allowance = usesNominalRoundoff ? nominalReach : seamAllowance;
        if (CoincidenceTolerance.IsWithinContact(standoff.Low, 0, cornerScale) && !outside ||
            !(standoff.Magnitude <= allowance &&
              firstGap.TightSubtract(lastGap).Magnitude <= tolerance / 8))
            return false;

        var loop = body.GetLoop(site.Loop);
        if (loop.TrimCount != 4 || loop.Edges.Length != 4)
            return false;
        var uses = loop.Edges.ToArray();
        var corners = new Point3d[uses.Length];
        var parametric = new Point2d[uses.Length];
        var mask = SurfaceBoundarySides.None;
        BrepVertexId? firstVertex = null, nextVertex = null;
        Point2d? nextUv = null;
        ICurve3d? generatorTrim = null;
        var generatorLift = 0d;
        var resolvedFarCorner = false;
        for (var i = 0; i < uses.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var use = uses[i];
            var edge = body.GetEdge(use.Edge);
            if (!TryReadStandoffUnitLine(edge, tolerance / 8, cancellationToken, out var spatialA, out var spatialB, out var sourceDebit) ||
                edge.StartVertex is not { } vertexA || edge.EndVertex is not { } vertexB || vertexA == vertexB ||
                !TryReadStandoffUnitUv(use.ParameterCurve, out var uvA, out var uvB) ||
                ReadStandoffRectangleSide(domain, uvA, uvB) is not { } rectangleSide || (mask & rectangleSide) != 0)
                return false;
            mask |= rectangleSide;
            var liftedA = Lift(uvA);
            var liftedB = Lift(uvB);
            var lift = Math.Max((new RoundedVector3d(spatialA) - liftedA).ScaledLength().High,
                (new RoundedVector3d(spatialB) - liftedB).ScaledLength().High);
            var bound = ((Interval)lift).TightAdd(sourceDebit).TightAdd(formDebit).High;
            var edgeAllowance = Limit(capLimit, edge.Tolerance);
            var isGenerator = use.Edge == site.First;
            if (isGenerator)
            {
                if (!(bound <= allowance))
                    return false;
                generatorLift = bound;
                generatorTrim = use.ParameterCurve;
            }
            else if (!(bound <= Math.Min(tolerance, edgeAllowance)))
                return false;

            if (!CheckEndpoint(vertexA, liftedA, spatialA, edgeAllowance, isGenerator) ||
                !CheckEndpoint(vertexB, liftedB, spatialB, edgeAllowance, isGenerator))
                return false;
            var beginVertex = use.IsReversed ? vertexB : vertexA;
            var beginUv = use.IsReversed ? uvB : uvA;
            if (i != 0 && (beginVertex != nextVertex || beginUv != nextUv))
                return false;
            firstVertex ??= beginVertex;
            nextVertex = use.IsReversed ? vertexA : vertexB;
            nextUv = use.IsReversed ? uvA : uvB;
            parametric[i] = beginUv;
            corners[i] = plane.Evaluate(beginUv.X, beginUv.Y);
        }
        if (nextVertex != firstVertex || nextUv != parametric[0] || !resolvedFarCorner || generatorTrim is null)
            return false;
        var turnAX = ((Interval)parametric[1].X).TightSubtract(parametric[0].X);
        var turnAY = ((Interval)parametric[1].Y).TightSubtract(parametric[0].Y);
        var turnBX = ((Interval)parametric[2].X).TightSubtract(parametric[1].X);
        var turnBY = ((Interval)parametric[2].Y).TightSubtract(parametric[1].Y);
        if (!(turnAX.TightMultiply(turnBY).TightSubtract(turnAY.TightMultiply(turnBX)).Low > 0))
            return false;

        var inward = chart.Frame.ZAxis.Scale(side.IsReversed ? -1 : 1);
        var prepared = new PlanarTaperFace(site.Id, site.Loop, chart, inward, uses, corners);
        cap = new(prepared, plane, formDebit, new(site.First, outer, far, seam.Curve, generatorTrim, seam.Interval,
            nearParameter, nearPoint, farPoint, standoff, generatorLift, allowance)
                { UsesNominalRoundoff = usesNominalRoundoff });
        return true;

        RoundedVector3d Radial(Point3d point)
        {
            var relative = new RoundedVector3d(point) - cylinderOrigin;
            return relative - cylinderAxis * relative.Dot(cylinderAxis).TightDivide(axisLengthSquared);
        }

        RoundedVector3d Lift(Point2d uv) => planeOrigin + uAxis * uv.X + vAxis * uv.Y;

        bool CheckEndpoint(BrepVertexId id, RoundedVector3d lifted, Point3d spatial, double edgeAllowance, bool isGenerator)
        {
            var vertex = body.GetVertex(id);
            if (vertex.MassAttribute is not null)
                return false;
            var vertexLimit = Limit(edgeAllowance, vertex.Tolerance);
            var held = new RoundedVector3d(vertex.Point);
            var budget = id == far ? vertexLimit : Math.Min(tolerance, vertexLimit);
            var capDelta = held - lifted;
            var carrierDelta = held - new RoundedVector3d(spatial);
            var capGap = capDelta.ScaledLength();
            var carrierGap = carrierDelta.ScaledLength();
            if (id == far)
                resolvedFarCorner |= !CoincidenceTolerance.IsWithinContact(capGap.Low, 0, cornerScale);
            if (id == outer || id == far)
            {
                // The generator owns both original vertices. Adjacent cap lines may have
                // the same certified signed offset while retaining their in-plane corner.
                var sharedZone = usesNominalRoundoff && edgeAllowance >= seamAllowance
                    ? Limit(allowance, vertex.Tolerance) : Math.Min(seamAllowance, vertexLimit);
                var shared = MatchesStandoffCorner(capDelta, sharedZone) &&
                    (isGenerator ? carrierGap.High <= tolerance : MatchesStandoffCorner(carrierDelta, sharedZone));
                if (outside || shared)
                    return shared;
            }
            // The selected corner is on the cap but it still shares the tolerated cylinder generator.
            var carrierBudget = id == outer && isGenerator ? seamAllowance : budget;
            return capGap.High <= budget && carrierGap.High <= carrierBudget;
        }

        bool MatchesStandoffCorner(RoundedVector3d displacement, double zone)
        {
            var distance = displacement.Dot(normal);
            return (outside ? distance.High < 0 : distance.Low > 0) &&
                distance.TightSubtract(standoff).Magnitude <= tolerance / 8 &&
                displacement.ScaledLength().High <= zone &&
                (displacement - normal * distance).ScaledLength().High <= tolerance / 8;
        }

        static double Limit(double known, double explicitBand) => explicitBand > 0 ? Math.Min(known, explicitBand) : known;
    }

    private static bool TryReadStandoffUnitLine(BrepEdge edge, double tolerance, CancellationToken cancellationToken,
        out Point3d first, out Point3d last, out double sourceDebit)
    {
        first = last = default;
        sourceDebit = 0;
        if (edge.Interval is not { Min: 0, Max: 1 } || edge.CurveLabel is not null || edge.MassAttribute is not null)
            return false;
        if (edge.Curve is LineSegment3d segment)
            (first, last) = (segment.Start, segment.End);
        else if (edge.Curve is BSplineCurve { Degree: 1, Weights.IsEmpty: true } line &&
            line.ControlPoints is [var a, var b] && line.Knots is [0, 0, 1, 1])
            (first, last) = (a, b);
        else if (edge.Curve is BSplineCurve { Degree: <= 12, ControlPoints.Length: <= 128 } spline)
        {
            first = spline.Evaluate(0);
            last = spline.Evaluate(1);
            if (first == last || !CurveGapQueries.TryProveSplineCorrespondence(spline,
                    new LineSegment3d(first, last).ToBSplineCurve(), edge.Interval, tolerance, cancellationToken, out sourceDebit))
                return false;
        }
        else
            return false;
        return first.IsFinite && last.IsFinite && first != last;
    }

    private static bool TryReadStandoffUnitUv(ICurve3d curve, out Point2d first, out Point2d last)
    {
        first = last = default;
        if (curve is not { DomainStart: 0, DomainEnd: 1 })
            return false;
        if (curve is BoundedUvCurve bounded)
            curve = bounded.Source;
        if (curve is LineSegment3d { Start.Z: 0, End.Z: 0 } line)
            (first, last) = (new(line.Start.X, line.Start.Y), new(line.End.X, line.End.Y));
        else if (curve is BSplineCurve2d { Degree: 1 } planar && planar.ControlPoints is [var a, var b] && planar.Knots is [0, 0, 1, 1])
            (first, last) = (a, b);
        else if (curve is BSplineCurve { Degree: 1, Weights.IsEmpty: true } spatial && spatial.Knots is [0, 0, 1, 1] &&
            spatial.ControlPoints is [{ Z: 0 } p, { Z: 0 } q])
            (first, last) = (new(p.X, p.Y), new(q.X, q.Y));
        else
            return false;
        return first != last;
    }

    private static SurfaceBoundarySides? ReadStandoffRectangleSide(Bounds2d domain, Point2d first, Point2d last)
    {
        if (first.X == last.X && Math.Min(first.Y, last.Y) == domain.Min.Y && Math.Max(first.Y, last.Y) == domain.Max.Y)
            return first.X == domain.Min.X ? SurfaceBoundarySides.MinimumU : first.X == domain.Max.X ? SurfaceBoundarySides.MaximumU : null;
        if (first.Y == last.Y && Math.Min(first.X, last.X) == domain.Min.X && Math.Max(first.X, last.X) == domain.Max.X)
            return first.Y == domain.Min.Y ? SurfaceBoundarySides.MinimumV : first.Y == domain.Max.Y ? SurfaceBoundarySides.MaximumV : null;
        return null;
    }
}
