// Retains the original cap and wall support clocks while sewing the two chamfer mitres.

using System.Diagnostics.CodeAnalysis;
using Mitre = TedToolkit.Geometry.ExactRoundBuilder.UprightChamferMitre;
using Mitres = TedToolkit.Geometry.ExactRoundBuilder.UprightChamferMitres;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record UprightChamferContactRail(BSplineCurve Curve, ParameterInterval Interval,
        ICurve3d RetainedTrim, BSplineCurve2d ChamferTrim, double RetainedLift, double StoredChamferLift, double ChamferLift)
    {
        internal BrepEdge CreateEdge(BrepVertexId first, BrepVertexId last, double tolerance) =>
            new(Curve, Interval, first, last) { Tolerance = tolerance };

        internal ChamferWallRail AsWall(BrepEdgeId id, BrepVertexId first, BrepVertexId last, double tolerance) =>
            new(id, CreateEdge(first, last, tolerance), (BSplineCurve2d)RetainedTrim);
    }

    internal sealed record UprightChamferRetainedCap(BrepLoopId Loop, BrepFaceUse Outward,
        UprightChamferContactRail Exterior, UprightChamferContactRail Notch, bool ExteriorFirst, bool ExteriorReversed)
    {
        internal BrepLoop CreateLoop(BrepEdgeId exterior, BrepEdgeId notch)
        {
            BrepTrim a = new(exterior, null, ExteriorReversed, Exterior.RetainedTrim);
            BrepTrim b = new(notch, null, !ExteriorReversed, Notch.RetainedTrim);
            return new(ExteriorFirst ? [a, b] : [b, a]);
        }
    }

    internal sealed record UprightChamferRetainedRails(UprightChamferRetainedCap Cap,
        UprightChamferContactRail ExteriorWall, UprightChamferContactRail NotchWall);

    internal bool TryPrepareUprightChamferRails(ChamferRetainedWalls walls, ProceduralBlendSurface3d exteriorForm,
        ProceduralBlendSurface3d notchForm, Mitres mitres, double tolerance,
        [NotNullWhen(true)] out UprightChamferRetainedRails? result, CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!ReferenceEquals(walls.Stock, this) || !ReferenceEquals(walls.Guide.Body, this) ||
            !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;

        try
        {
            var capId = walls.Guide.Cap;
            var cap = GetFace(capId);
            if (cap.Plane is not { } plane || cap.Loops is not [var capLoopId] ||
                GetLoop(capLoopId) is not { TrimCount: 2, Vertex: null } capLoop ||
                !TryReadChamferNotchOwners(walls.Guide.Exterior, capId, out var exteriorCap, out var exteriorWall) ||
                !TryReadChamferNotchOwners(walls.Guide.Notch, capId, out var notchCap, out var notchWall) ||
                exteriorCap.LoopIndex != 0 || notchCap.LoopIndex != 0 || exteriorCap.TrimIndex == notchCap.TrimIndex ||
                exteriorWall.Face != walls.Exterior || notchWall.Face != walls.Guide.Wall ||
                !IsHeldForm(exteriorForm, GetEdge(walls.Guide.Exterior), plane) || !IsHeldForm(notchForm, GetEdge(walls.Guide.Notch), plane) ||
                !ReadMitre(mitres.First, walls.First) || !ReadMitre(mitres.Last, walls.Last))
                return false;

            var firstX = mitres.First.Curve.Evaluate(0);
            var lastX = mitres.Last.Curve.Evaluate(0);
            var firstUv = plane.GetParameters(firstX);
            var lastUv = plane.GetParameters(lastX);
            var capDomain = cap.ModeledDomain ?? cap.NurbsForm.ActiveSurfaceBounds;
            var capRoom = ReadWindowStockZone(tolerance, cap.Tolerance) / 4;
            var previousExterior = capLoop.GetTrim(exteriorCap.TrimIndex);
            var previousNotch = capLoop.GetTrim(notchCap.TrimIndex);
            if (previousExterior.Edge != walls.Guide.Exterior || previousNotch.Edge != walls.Guide.Notch ||
                StartOfBandTrim(previousExterior) != EndOfBandTrim(previousNotch) ||
                EndOfBandTrim(previousExterior) != StartOfBandTrim(previousNotch) ||
                previousExterior.IsReversed == previousNotch.IsReversed ||
                !TryReadCapRail(exteriorForm, mitres.First.ExteriorTrim, mitres.Last.ExteriorTrim, out var exteriorCapRail) ||
                !TryReadCapRail(notchForm, mitres.First.NotchTrim, mitres.Last.NotchTrim, out var notchCapRail) ||
                !TryReadWallRail(exteriorForm, walls.Exterior, walls.Guide.Exterior, walls.First.Exterior, walls.Last.Exterior,
                    mitres.First.ExteriorTrim, mitres.Last.ExteriorTrim, out var exteriorWallRail) ||
                !TryReadWallRail(notchForm, walls.Guide.Wall, walls.Guide.Notch, walls.First.Notch, walls.Last.Notch,
                    mitres.First.NotchTrim, mitres.Last.NotchTrim, out var notchWallRail))
                return false;

            var preparedCap = new UprightChamferRetainedCap(capLoopId, ReadOutwardFaceUse(capId), exteriorCapRail,
                notchCapRail, exteriorCap.TrimIndex == 0, previousExterior.IsReversed);
            var provisional = preparedCap.CreateLoop(default, default);
            var precision = FaceUvRegion.ReadResolution(capDomain);
            var winding = GetFaceLoopUvOrientation(capId, capLoopId, cancellationToken);
            if (winding is not (BrepLoopOrientation.Clockwise or BrepLoopOrientation.Counterclockwise) ||
                ReadLoopOrientation(provisional, precision, cancellationToken, requireConnected: true, out _) != winding ||
                !OnlyMeetAtMitreEnds((BSplineCurve)exteriorCapRail.RetainedTrim, (BSplineCurve)notchCapRail.RetainedTrim,
                    precision, cancellationToken))
                return false;
            result = new(preparedCap, exteriorWallRail, notchWallRail);
            return true;

            bool TryReadCapRail(ProceduralBlendSurface3d form, BSplineCurve2d first, BSplineCurve2d last,
                [NotNullWhen(true)] out UprightChamferContactRail? rail)
            {
                rail = null;
                cancellationToken.ThrowIfCancellationRequested();
                var low = first.Evaluate(0);
                var high = last.Evaluate(0);
                if (low.Y != 0 || high.Y != 0 || !(form.Domain.U.Min < low.X && low.X < high.X && high.X < form.Domain.U.Max))
                    return false;
                var range = new ParameterInterval(low.X, high.X);
                var stored = form.NurbsForm.CreateIsoCurveAtV(0);
                var active = stored.Extract(range);
                if (!active.IsClamped || !firstX.IsFinite || !lastX.IsFinite)
                    return false;
                var spaceControls = active.ControlPoints.ToArray();
                spaceControls[0] = firstX;
                spaceControls[^1] = lastX;
                var spatial = BSplineCurve.FromControlNet(active.Degree, spaceControls, active.Knots, active.Weights);

                // The plane and the spatial curve share weights and knots, so the maximum
                // enclosed control residual proves the complete cap lift, including both pinned ends.
                var controls = new Point3d[spatial.ControlPoints.Length];
                var lift = 0d;
                var origin = new RoundedVector3d(plane.Origin);
                var axisU = new RoundedVector3d(plane.AxisU);
                var axisV = new RoundedVector3d(plane.AxisV);
                foreach (var weight in spatial.Weights)
                    if (!(weight > 0 && double.IsFinite(weight)))
                        return false;
                for (var i = 0; i < controls.Length; i++)
                {
                    var point = spatial.ControlPoints[i];
                    var uv = i == 0 ? firstUv : i == controls.Length - 1 ? lastUv : plane.GetParameters(point);
                    if (!capDomain.Contains(uv))
                        return false;
                    controls[i] = new(uv.X, uv.Y, 0);
                    var onPlane = origin + axisU * uv.X + axisV * uv.Y;
                    lift = Math.Max(lift, (onPlane - new RoundedVector3d(point)).ScaledLength().High);
                }
                if (!(lift <= capRoom) || !ReadFormLift(spatial, stored, form, range, out var formLift, out var total))
                    return false;
                var pcurve = BSplineCurve.FromControlNet(spatial.Degree, controls, spatial.Knots, spatial.Weights);
                var trace = new CurveOnSurface(cap.Surface, pcurve, capDomain);
                var membership = ClassifyFaceCurve(capId, trace, tolerance, cancellationToken);
                if (membership.Intervals.IsEmpty || !membership.IsolatedContacts.IsEmpty)
                    return false;
                foreach (var part in membership.Intervals)
                    if (part.Start.Classification.Location != BrepFacePointLocation.Interior ||
                        part.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                        part.End.Classification.Location != BrepFacePointLocation.Interior)
                        return false;
                rail = new(spatial, range, pcurve, ReadLinearTrim(range, low, high), lift, formLift, total);
                return true;
            }

            bool TryReadWallRail(ProceduralBlendSurface3d form, BrepFaceId wallId, BrepEdgeId guideId,
                ChamferRetainedWallUse firstUse, ChamferRetainedWallUse lastUse, BSplineCurve2d first, BSplineCurve2d last,
                [NotNullWhen(true)] out UprightChamferContactRail? rail)
            {
                rail = null;
                cancellationToken.ThrowIfCancellationRequested();
                var low = first.Evaluate(1, SplineKnotSide.Left);
                var high = last.Evaluate(1, SplineKnotSide.Left);
                var range = form.Domain.U;
                var stockGuide = GetEdge(guideId);
                var wall = GetFace(wallId);
                var domain = wall.ModeledDomain ?? wall.NurbsForm.ActiveSurfaceBounds;
                if (low != new Point2d(range.Min, 1) || high != new Point2d(range.Max, 1) ||
                    firstUse.Source.Face != wallId || lastUse.Source.Face != wallId ||
                    !TryReadChamferNotchOwners(guideId, capId, out _, out var owner) || owner.Face != wallId)
                    return false;
                var firstContact = firstUse.Contact;
                var lastContact = lastUse.Contact;
                var precision = FaceUvRegion.ReadResolution(domain);
                var oldTrim = GetLoop(wall.Loops[owner.LoopIndex]).GetTrim(owner.TrimIndex).ParameterCurve;
                var oldV = oldTrim.Evaluate(stockGuide.Interval.Midpoint).Y;
                var v = oldV > firstContact.Y ? Math.Max(firstContact.Y, lastContact.Y) : Math.Min(firstContact.Y, lastContact.Y);
                if (!(firstContact.X < lastContact.X) || !domain.Contains(new(firstContact.X, v)) ||
                    !domain.Contains(new(lastContact.X, v)) || Math.Abs(oldV - v) <= precision ||
                    Math.Abs(firstContact.Y - lastContact.Y) > precision / 8)
                    return false;
                var onWall = ReadLinearTrim(range, new(firstContact.X, v), new(lastContact.X, v));
                var wallRange = new ParameterInterval(firstContact.X, lastContact.X);
                var spatial = wall.NurbsForm.CreateIsoCurveAtV(v).Extract(wallRange).Reparameterize(range);
                var stored = form.NurbsForm.CreateIsoCurveAtV(1);
                var room = ReadWindowStockZone(tolerance, wall.Tolerance, stockGuide.Tolerance) / 4;
                if (!Meets(spatial.Evaluate(range.Min), walls.First.Vertex.Point) ||
                    !Meets(spatial.Evaluate(range.Max, SplineKnotSide.Left), walls.Last.Vertex.Point) ||
                    !CurveGapQueries.TryBoundLiftGapInDomain(spatial, onWall, wall.NurbsForm, domain, range, room,
                        cancellationToken, out var lift, allowPolynomialTaylor: true, usePolynomialPieces: true) || !(lift <= room) ||
                    !ReadFormLift(spatial, stored, form, range, out var formLift, out var total))
                    return false;
                rail = new(spatial, range, onWall, ReadLinearTrim(range, low, high), lift, formLift, total);
                return true;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        bool ReadFormLift(BSplineCurve curve, BSplineCurve stored, ProceduralBlendSurface3d form, ParameterInterval range,
            out double lift, out double total)
        {
            lift = total = double.PositiveInfinity;
            var room = ((RoundedInterval)tolerance).TightSubtract(form.FormDeviationBound).Low;
            if (!(room > 0) || !CurveGapQueries.TryProveSplineCorrespondence(curve, stored, range, room, cancellationToken, out lift))
                return false;
            total = ((RoundedInterval)lift).TightAdd(form.FormDeviationBound).High;
            return total <= tolerance;
        }

        bool Meets(Point3d actual, Point3d expected) =>
            CurveGapQueries.TryBoundPointDistance(actual, expected, out var gap) && gap <= tolerance / 8;

        bool IsHeldForm(ProceduralBlendSurface3d form, BrepEdge guide, PlanarSurface3d cap) =>
            form.HasVerifiedSplineForm && form.ParameterMap == ProceduralBlendParameterMap.Identity && !form.HasSectionContinuation &&
            form.FormDeviationBound >= 0 && form.FormDeviationBound < tolerance &&
            form.Domain.U == guide.Interval && form.Domain.V == new ParameterInterval(0, 1) &&
            form.Definition is ChamferSurface3d definition && ReferenceEquals(definition.Leader, guide.Curve) &&
            ReferenceEquals(definition.First.Surface, cap);

        static bool ReadMitre(Mitre mitre, ChamferRetainedMouth mouth) =>
            mitre.Curve.DomainStart == 0 && mitre.Curve.DomainEnd == 1 &&
            mitre.ExteriorTrim.DomainStart == 0 && mitre.ExteriorTrim.DomainEnd == 1 &&
            mitre.NotchTrim.DomainStart == 0 && mitre.NotchTrim.DomainEnd == 1 &&
            mitre.Curve.Evaluate(1, SplineKnotSide.Left) == mouth.Vertex.Point &&
            mitre.ExteriorCapRoot.Contains(mitre.ExteriorTrim.Evaluate(0).X) &&
            mitre.NotchCapRoot.Contains(mitre.NotchTrim.Evaluate(0).X);

        static BSplineCurve2d ReadLinearTrim(ParameterInterval range, Point2d first, Point2d last) =>
            new(1, [first, last], [range.Min, range.Min, range.Max, range.Max]);
    }

    private static bool OnlyMeetAtMitreEnds(BSplineCurve exterior, BSplineCurve notch, double precision,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!WindowIntersectionClear(exterior.IntersectSelf(precision)) || !WindowIntersectionClear(notch.IntersectSelf(precision)))
            return false;
        var contacts = exterior.IntersectCurve(notch, precision);
        if (contacts.LinearOverlaps.Length != 0 || contacts.CurvedOverlaps.Length != 0)
            return false;
        return contacts.Points.All(hit =>
            AtEnd(exterior, hit.FirstParameter, hit.FirstPoint, low: true) && AtEnd(notch, hit.SecondParameter, hit.SecondPoint, low: true) ||
            AtEnd(exterior, hit.FirstParameter, hit.FirstPoint, low: false) && AtEnd(notch, hit.SecondParameter, hit.SecondPoint, low: false));

        bool AtEnd(BSplineCurve curve, double parameter, Point3d point, bool low)
        {
            var end = low ? curve.DomainStart : curve.DomainEnd;
            var (actual, rate) = curve.EvaluateWithDerivative(end, low ? SplineKnotSide.Right : SplineKnotSide.Left);
            return CurveGapQueries.TryBoundPointDistance(actual, point, out var gap) && gap <= precision * 4 &&
                rate.TryGetLengthAndDirection(out var speed, out _) && Math.Abs(parameter - end) * speed <= precision * 4;
        }
    }
}
