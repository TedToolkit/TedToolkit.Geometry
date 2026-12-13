// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the held-section and whole-lift proof in blend/blend_corner/section_mitre.rs for the two-piece conical turn.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record ConicalNotchTurnTrace(BSplineCurve Curve, BSplineCurve2d FirstTrim, BSplineCurve2d SecondTrim,
        double FirstLift, double SecondLift);

    internal sealed record ConicalNotchTurn(ConicalNotchTurnTrace BetweenRounds, ConicalNotchTurnTrace BetweenConeAndNotchRound,
        ConicalNotchTurnSideEnd HeldSide);

    internal sealed record PreparedConicalNotchTurns(BSplineSurface ConeRound, BSplineSurface NotchRound,
        ConicalNotchTurn First, ConicalNotchTurn Second, BSplineSurface LowerConeSupport, Bounds2d LowerConeDomain);

    private readonly record struct ConicalTurnStation(Point3d Point, Point2d First, Point2d Second);

    private sealed record ConicalTurnRound(Frame3d Frame, BSplineCurve SharpRow, BSplineCurve Meridian, BSplineSurface Form,
        double MajorRadius, double CenterZ, double CapV, double WallV, double WallZ, Point3d CapContact)
    {
        public Point2d? Drop(Point3d point, double? across)
        {
            if (ReadConicalTurnRay(SharpRow, Frame, point) is not { } u)
                return null;
            if (across is { } known)
                return new(u, known);
            var plane = new Plane3d(new(0, 0, point.Z), new(0, 0, 1));
            var hits = Meridian.IntersectPlane(plane, coplanarTolerance: 1e-13).Where(hit => !hit.IsRange).ToArray();
            return hits is [var hit] ? new(u, hit.Parameters.Min) : null;
        }
    }

    internal static bool TryPrepareConicalNotchTurns(Brep body, BrepFaceId cap, BrepFaceId cone, BrepFaceId notch,
        BrepEdgeId coneGuide, BrepEdgeId notchMiddle, BrepEdgeId firstSide, BrepEdgeId secondSide, double radius, double tolerance,
        [NotNullWhen(true)] out PreparedConicalNotchTurns? result, CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        var budget = Math.Min(tolerance, body.Tolerance / 16);
        var capFace = body.GetFace(cap);
        if (!(budget > 0 && double.IsFinite(budget) && radius > 32 * budget && double.IsFinite(radius)) ||
            !HaveConicalTurnMouthSides(body, cone, notch, coneGuide, firstSide, secondSide) ||
            capFace.Plane is not { } plane ||
            body.GetFace(cone).SurfaceLabel is not ConeFaceLabel { HalfAngleRadians: not 0 } tapered ||
            body.GetFace(notch).SurfaceLabel is not CylinderFaceLabel cylinder ||
            !IsConicalTurnVertical(tapered.Frame.ZAxis) || !IsConicalTurnVertical(cylinder.Frame.ZAxis))
            return false;
        try
        {
            if (ReadConicalTurnRound(body, cone, cap, coneGuide, tapered.Frame, radius, budget) is not { } coneRound ||
                ReadConicalTurnRound(body, notch, cap, notchMiddle, cylinder.Frame, radius, budget) is not { } notchRound ||
                !TryBoundConicalTurnCap(capFace, plane, coneRound, notchRound, budget / 64, out var capNormal, out var capDebit))
                return false;
            var coneFace = body.GetFace(cone).Surface;
            var coneBounds = coneFace.ActiveSurfaceBounds;
            if (coneFace is not { DegreeV: 1, ControlPointCountV: 2 } || !HasAxialClock(coneFace))
                return false;

            var centerZ = coneRound.CenterZ;
            var coneRailZ = coneRound.WallZ;
            var capZ = plane.Origin.Z;
            var stationAgreement = Math.Min(budget / 8, 1e-11 * (1 + Math.Abs(capZ)));
            if (!(centerZ < coneRailZ && coneRailZ < capZ) ||
                Math.Abs(notchRound.CenterZ - centerZ) > stationAgreement ||
                Math.Abs(notchRound.WallZ - centerZ) > stationAgreement || Math.Abs(capZ - centerZ - radius) > stationAgreement)
                return false;
            var axisOffset = ConicalTurnHorizontal(cylinder.Frame.Origin, tapered.Frame.Origin);
            if (!axisOffset.TryGetLengthAndDirection(out var separation, out var along))
                return false;
            var left = new Vector3d(-along.Y, along.X, 0);

            var majorCone = coneRound.MajorRadius;
            var majorNotch = notchRound.MajorRadius;
            var atConeRail = SectionRadius(coneRailZ);
            var heldConeAtP = ConeRadius(coneRailZ);
            var heldConeAtS = ConeRadius(centerZ);
            var notchAtP = majorNotch - atConeRail;
            var notchAtS = majorNotch - radius;
            // These strict radius inequalities hold over the entire two height intervals.
            var rankSlack = Math.Max(stationAgreement, CertifiedGeometry.Gamma(64) * (majorCone + majorNotch + separation));
            if (!(atConeRail > rankSlack && atConeRail < radius &&
                majorCone + majorNotch - separation > rankSlack &&
                separation - Math.Max(Math.Abs(majorCone - majorNotch), Math.Abs(majorCone - majorNotch + 2 * radius)) > rankSlack &&
                Math.Min(heldConeAtP, heldConeAtS) + notchAtS - separation > rankSlack &&
                separation - Math.Max(Math.Abs(Math.Max(heldConeAtP, heldConeAtS) - notchAtS),
                    Math.Abs(notchAtP - Math.Min(heldConeAtP, heldConeAtS))) > rankSlack &&
                notchAtS > rankSlack) ||
                Math.Abs(majorCone + atConeRail - heldConeAtP) > stationAgreement ||
                Math.Abs(notchAtS - cylinder.Radius) > stationAgreement ||
                Math.Abs(-(coneRailZ - centerZ) / atConeRail - Math.Tan(tapered.HalfAngleRadians) * tapered.Frame.ZAxis.Z) > 1e-10)
                return false;
            if (BuildTurn(-1) is not { } first || BuildTurn(1) is not { } second ||
                first.HeldSide.Edge == second.HeldSide.Edge)
                return false;
            result = new(coneRound.Form, notchRound.Form, first, second, coneFace, coneBounds);
            return true;

            ConicalNotchTurn? BuildTurn(double branch)
            {
                var x = Meet(capZ, majorCone, majorNotch, branch);
                var debit = Math.Max(capDebit, BoundConicalTurnCapHeight(plane.Origin, capNormal, x));
                if (!(debit <= budget / 64))
                    return null;
                var fitBudget = ((RoundedInterval)budget).TightSubtract(debit).Low;
                var p = Meet(coneRailZ, majorCone + atConeRail, notchAtP, branch);
                var s = Meet(centerZ, heldConeAtS, notchAtS, branch);
                var firstFits = TryProveConicalNotchTurnSideEnd(body, cone, notch, firstSide, s, out var firstEnd);
                var secondFits = TryProveConicalNotchTurnSideEnd(body, cone, notch, secondSide, s, out var secondEnd);
                if (firstFits == secondFits)
                    return null;
                var firstU = body.GetEdge(coneGuide).Interval;
                if (!TryFitConicalTurnTrace(UpperStation, coneRound.Form, notchRound.Form, firstU, fitBudget,
                        cancellationToken, out var upper) ||
                    !TryFitConicalTurnTrace(LowerStation, coneFace, notchRound.Form, coneBounds.U, fitBudget,
                        cancellationToken, out var lower))
                    return null;
                return new(upper, lower, firstFits ? firstEnd : secondEnd);

                ConicalTurnStation? UpperStation(double parameter)
                {
                    // Offset radius is regular at the cap tangency, unlike height.
                    var offset = parameter * atConeRail;
                    var point = parameter == 0 ? x : parameter == 1 ? p :
                        Meet(centerZ + Math.Sqrt(radius * radius - offset * offset),
                            majorCone + offset, majorNotch - offset, branch);
                    if (coneRound.Drop(point, parameter == 0 ? coneRound.CapV : parameter == 1 ? coneRound.WallV : null) is not { } onCone ||
                        notchRound.Drop(point, parameter == 0 ? notchRound.CapV : null) is not { } onNotch)
                        return null;
                    return new(point, onCone, onNotch);
                }

                ConicalTurnStation? LowerStation(double parameter)
                {
                    var z = double.Lerp(coneRailZ, centerZ, parameter);
                    var point = parameter == 0 ? p : parameter == 1 ? s :
                        Meet(z, ConeRadius(z), majorNotch - SectionRadius(z), branch);
                    if (ReadConicalTurnRay(coneRound.SharpRow, tapered.Frame, point) is not { } u ||
                        notchRound.Drop(point, parameter == 1 ? notchRound.WallV : null) is not { } onNotch)
                        return null;
                    var firstZ = coneFace.Evaluate(u, coneBounds.V.Min).Z;
                    var lastZ = coneFace.Evaluate(u, coneBounds.V.Max).Z;
                    if (firstZ == lastZ)
                        return null;
                    var v = coneBounds.V.Evaluate((z - firstZ) / (lastZ - firstZ));
                    return new(point, new(u, v), onNotch);
                }
            }

            double SectionRadius(double z) => Math.Sqrt(Math.Max(0, radius * radius - (z - centerZ) * (z - centerZ)));
            double ConeRadius(double z) => Math.FusedMultiplyAdd(Math.Tan(tapered.HalfAngleRadians),
                (z - tapered.Frame.Origin.Z) * tapered.Frame.ZAxis.Z, tapered.RadiusAtOrigin);

            Point3d Meet(double z, double firstRadius, double secondRadius, double branch)
            {
                var distance = (firstRadius * firstRadius - secondRadius * secondRadius + separation * separation) / (2 * separation);
                var lateral = Math.Sqrt(firstRadius * firstRadius - distance * distance);
                return new Point3d(tapered.Frame.Origin.X, tapered.Frame.Origin.Y, z)
                    .Along(along, distance).Along(left, branch * lateral);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryFitConicalTurnTrace(Func<double, ConicalTurnStation?> sample, BSplineSurface first, BSplineSurface second,
        ParameterInterval firstU, double budget, CancellationToken token, [NotNullWhen(true)] out ConicalNotchTurnTrace? result)
    {
        result = null;
        if (sample(0) is not { } initial || sample(1) is not { } last)
            return false;
        var a = new Bounds2d(firstU, first.ActiveSurfaceBounds.V);
        var b = second.ActiveSurfaceBounds;
        List<double> knots = [0];
        List<Point3d> points = [initial.Point];
        List<Point2d> firstTrim = [initial.First];
        List<Point2d> secondTrim = [initial.Second];
        var firstLift = 0d;
        var secondLift = 0d;
        if (!Fit(0, 1, initial, last, depth: 0))
            return false;
        var storage = SurfaceIntersections.ClampedKnots(knots, 3);
        result = new(new(3, points.ToArray(), storage), new(3, firstTrim.ToArray(), storage), new(3, secondTrim.ToArray(), storage),
            firstLift, secondLift);
        return true;

        bool Fit(double from, double to, ConicalTurnStation start, ConicalTurnStation end, int depth)
        {
            token.ThrowIfCancellationRequested();
            var width = to - from;
            if (sample(from + width / 3) is not { } p || sample(to - width / 3) is not { } q)
                return false;
            var xyz = Controls(start.Point, p.Point, q.Point, end.Point);
            var uvA = ToUvControls(start.First, p.First, q.First, end.First);
            var uvB = ToUvControls(start.Second, p.Second, q.Second, end.Second);
            var range = new ParameterInterval(from, to);
            double[] piece = [from, from, from, from, to, to, to, to];
            if (uvA.All(point => a.Contains(point)) && uvB.All(point => b.Contains(point)) &&
                TryBound(new(3, xyz, piece), new(3, uvA, piece), first, a, range, out var gapA) &&
                TryBound(new(3, xyz, piece), new(3, uvB, piece), second, b, range, out var gapB))
            {
                knots.Add(to);
                points.AddRange(xyz.AsSpan(1));
                firstTrim.AddRange(uvA.AsSpan(1));
                secondTrim.AddRange(uvB.AsSpan(1));
                firstLift = Math.Max(firstLift, gapA);
                secondLift = Math.Max(secondLift, gapB);
                return true;
            }
            var mid = double.Lerp(from, to, .5);
            return depth < 8 && sample(mid) is { } middle &&
                Fit(from, mid, start, middle, depth + 1) && Fit(mid, to, middle, end, depth + 1);
        }

        bool TryBound(BSplineCurve curve, BSplineCurve2d trim, BSplineSurface surface, Bounds2d bounds,
            ParameterInterval range, out double gap) => CurveGapQueries.TryBoundLiftGapInDomain(curve, trim, surface, bounds,
                range, budget, token, out gap, usePolynomialPieces: true) && gap <= budget;

        static Point3d[] Controls(Point3d start, Point3d third, Point3d twoThirds, Point3d end) =>
        [
            start,
            start.Along(third.OffsetFrom(start), 3).Along(twoThirds.OffsetFrom(start), -1.5).Along(end.OffsetFrom(start), 1d / 3),
            end.Along(twoThirds.OffsetFrom(end), 3).Along(third.OffsetFrom(end), -1.5).Along(start.OffsetFrom(end), 1d / 3),
            end,
        ];

        static Point2d[] ToUvControls(Point2d start, Point2d third, Point2d twoThirds, Point2d end) =>
            Array.ConvertAll(Controls(new(start.X, start.Y, 0), new(third.X, third.Y, 0),
                new(twoThirds.X, twoThirds.Y, 0), new(end.X, end.Y, 0)), point => new Point2d(point.X, point.Y));
    }

    private static ConicalTurnRound? ReadConicalTurnRound(Brep body, BrepFaceId wall, BrepFaceId cap,
        BrepEdgeId guide, Frame3d frame, double radius, double tolerance)
    {
        var edge = body.GetEdge(guide);
        var radial = body.GetRadialEdgeUses(guide);
        if (radial is not [var a, var b] || (a.Face, b.Face) != (wall, cap) && (a.Face, b.Face) != (cap, wall))
            return null;
        var owner = a.Face == wall ? a : b;
        var face = body.GetFace(wall);
        var trim = body.GetLoop(face.Loops[owner.LoopIndex]).GetTrim(owner.TrimIndex).ParameterCurve;
        var form = face.NurbsForm;
        if (!edge.Interval.HasSameBounds(trim.DomainStart, trim.DomainEnd) ||
            form is not { DegreeU: 2, DegreeV: 1, ControlPointCountV: 2 } || !HasAxialClock(form))
            return null;
        var centerClock = edge.Interval.Midpoint;
        var uv = trim.Evaluate(centerClock);
        var rawU = edge.Interval;
        var registered = new LineSegment3d(new(rawU.Min, uv.Y, 0), new(rawU.Max, uv.Y, 0))
            .ToBSplineCurve().Reparameterize(rawU);
        var chartSlack = CertifiedGeometry.Gamma(32) * Math.Max(1, form.ActiveSurfaceBounds.MaximumMagnitude);
        if (!rawU.IsContainedBy(form.ActiveSurfaceBounds.U) || !form.ActiveSurfaceBounds.V.Contains(uv.Y) ||
            BrepCurveGeometry.ReadExactAffineSpline(trim, rawU) is not { } heldTrim ||
            !rawU.HasSameBounds(heldTrim.DomainStart, heldTrim.DomainEnd) ||
            !heldTrim.FitsAlignedCurve(registered, chartSlack))
            return null;
        var row = form.CreateIsoCurveAtV(uv.Y);
        var first = row.Evaluate(centerClock);
        if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, rawU) is not { } heldGuide ||
            !heldGuide.FitsAlignedCurve(row.Extract(rawU), tolerance / 8) ||
            !body.TryTraceRollingBallSpine(guide, radius, out var spine, tolerance / 4) ||
            !spine.TryEvaluate(centerClock, out var section))
            return null;
        var radialAtCenter = ConicalTurnHorizontal(section.Center, frame.Origin);
        var major = radialAtCenter.Length;
        var sharpRadius = ConicalTurnHorizontal(first, frame.Origin).Length;
        var sharpCenter = frame.Translate(new(0, 0, first.Z - frame.Origin.Z));
        if (!(major > radius && sharpRadius > 0) ||
            ConicSectionForm.FromSpline(new Circle3d(sharpCenter, sharpRadius), row) is not { Angles.Length: var turn } ||
            turn < Math.Tau - CertifiedGeometry.Gamma(128) * Math.Tau)
            return null;

        var direction = radialAtCenter.Divide(major);
        var from = section.FirstContact.OffsetFrom(section.Center).Divide(radius);
        var to = section.SecondContact.OffsetFrom(section.Center).Divide(radius);
        var weight = Math.Sqrt((1 + from.Dot(to)) / 2);
        if (!(weight > 0 && weight < 1))
            return null;
        var middle = section.Center.Along(from.Add(to), radius / (2 * weight * weight));
        var controls = new[] { section.FirstContact, middle, section.SecondContact }.Select(point =>
            new Point3d(ConicalTurnHorizontal(point, frame.Origin).Dot(direction), 0, point.Z)).ToArray();
        double[] sectionKnots = [0, 0, 0, 1, 1, 1];
        double[] sectionWeights = [1, weight, 1];
        var meridian = new BSplineCurve(2, controls, sectionKnots, sectionWeights);
        var points = new Point3d[row.ControlPoints.Length * controls.Length];
        var weights = new double[points.Length];
        for (var i = 0; i < row.ControlPoints.Length; i++)
        {
            var vector = ConicalTurnHorizontal(row.ControlPoints[i], frame.Origin).Divide(sharpRadius);
            for (var j = 0; j < controls.Length; j++)
            {
                points[3 * i + j] = new Point3d(frame.Origin.X, frame.Origin.Y, controls[j].Z).Along(vector, controls[j].X);
                weights[3 * i + j] = (row.Weights.IsEmpty ? 1 : row.Weights[i]) * sectionWeights[j];
            }
        }
        var round = new BSplineSurface(row.Degree, 2, points, row.Knots, sectionKnots, weights);
        var torus = new ToroidalSurface3d(frame.Translate(new(0, 0, section.Center.Z - frame.Origin.Z)), major, radius);
        var capV = spine.FirstFace == cap ? 0d : 1d;
        var wallV = 1 - capV;
        var capPoint = controls[(int)(2 * capV)];
        var wallPoint = controls[(int)(2 * wallV)];
        var wallRadius = face.SurfaceLabel switch
        {
            ConeFaceLabel taper => Math.FusedMultiplyAdd(Math.Tan(taper.HalfAngleRadians),
                (wallPoint.Z - taper.Frame.Origin.Z) * taper.Frame.ZAxis.Z, taper.RadiusAtOrigin),
            CylinderFaceLabel cylinder => cylinder.Radius,
            _ => double.NaN,
        };
        var contactSlack = tolerance / 8;
        if (body.GetFace(cap).Plane is not { } plane ||
            !(wallRadius > 0 && Math.Abs(section.Center.Z + radius - plane.Origin.Z) <= contactSlack &&
                Math.Abs(capPoint.Z - plane.Origin.Z) <= contactSlack && Math.Abs(capPoint.X - major) <= contactSlack &&
                Math.Abs(wallPoint.X - wallRadius) <= contactSlack) ||
            !round.LiesOnAnalyticSupport(torus) ||
            !ProvesRoundRail(capV, plane.Origin.Z, major) || !ProvesRoundRail(wallV, wallPoint.Z, wallRadius))
            return null;
        var capContact = capV == 0 ? section.FirstContact : section.SecondContact;
        return new(frame, row, meridian, round, major, section.Center.Z, capV, wallV, wallPoint.Z, capContact);

        bool ProvesRoundRail(double v, double z, double expectedRadius)
        {
            var railFrame = frame.Translate(new(0, 0, z - frame.Origin.Z));
            return ConicSectionForm.FromSpline(new Circle3d(railFrame, expectedRadius), round.CreateIsoCurveAtV(v))
                is { Angles.Length: var sweep } && sweep >= Math.Tau - CertifiedGeometry.Gamma(128) * Math.Tau;
        }
    }

    private static bool TryBoundConicalTurnCap(BrepFace cap, PlanarSurface3d plane, ConicalTurnRound coneRound,
        ConicalTurnRound notchRound, double limit, out RoundedVector3d normal, out double debit)
    {
        normal = new RoundedVector3d(plane.AxisU).Cross(new RoundedVector3d(plane.AxisV));
        debit = double.PositiveInfinity;
        var domain = cap.ModeledDomain ?? cap.Surface.ActiveSurfaceBounds;
        if (!domain.IsBounded || !(domain.Width > 0 && domain.Height > 0) || !normal.IsFinite ||
            (normal.Z.Low <= 0 && normal.Z.High >= 0))
            return false;

        // Charge the height change over the entire authored cap chart and the new cap-contact rails.
        var heightRange = new RoundedInterval(domain.U.Min, domain.U.Max).TightMultiply(plane.AxisU.Z)
            .TightAdd(new RoundedInterval(domain.V.Min, domain.V.Max).TightMultiply(plane.AxisV.Z));
        debit = Math.Max(heightRange.Magnitude, Math.Max(BoundRail(coneRound, normal), BoundRail(notchRound, normal)));
        return debit <= limit;

        double BoundRail(ConicalTurnRound round, RoundedVector3d enclosedNormal)
        {
            var bound = BoundConicalTurnCapHeight(plane.Origin, enclosedNormal, round.CapContact);
            // Positive rational weights keep the plane's affine height residual inside the control hull.
            foreach (var point in round.Form.CreateIsoCurveAtV(round.CapV).ControlPoints)
                bound = Math.Max(bound, BoundConicalTurnCapHeight(plane.Origin, enclosedNormal, point));
            return bound;
        }
    }

    private static double BoundConicalTurnCapHeight(Point3d origin, RoundedVector3d normal, Point3d point)
    {
        var delta = new RoundedVector3d(point) - new RoundedVector3d(origin);
        var horizontal = normal.X.TightMultiply(delta.X).TightAdd(normal.Y.TightMultiply(delta.Y));
        return delta.Z.TightAdd(horizontal.TightDivide(normal.Z)).Magnitude;
    }

    private static bool HaveConicalTurnMouthSides(Brep body, BrepFaceId cone, BrepFaceId notch, BrepEdgeId coneGuide,
        BrepEdgeId firstSide, BrepEdgeId secondSide)
    {
        var guide = body.GetEdge(coneGuide);
        if (firstSide == secondSide || guide.StartVertex is not { } start || guide.EndVertex is not { } end || start == end)
            return false;
        var first = ReadMouth(firstSide);
        var second = ReadMouth(secondSide);
        return (first, second) == (start, end) || (first, second) == (end, start);

        BrepVertexId? ReadMouth(BrepEdgeId id)
        {
            var side = body.GetEdge(id);
            var uses = body.GetRadialEdgeUses(id);
            if (uses is not [var a, var b] || (a.Face, b.Face) != (cone, notch) && (a.Face, b.Face) != (notch, cone))
                return null;
            var atStart = side.StartVertex == start || side.EndVertex == start;
            var atEnd = side.StartVertex == end || side.EndVertex == end;
            return atStart == atEnd ? null : atStart ? start : end;
        }
    }

    private static bool HasAxialClock(BSplineSurface form)
    {
        if (form.Weights.IsEmpty)
            return true;
        for (var i = 0; i < form.Weights.Length; i += 2)
            if (form.Weights[i] != form.Weights[i + 1])
                return false;
        return true;
    }

    private static double? ReadConicalTurnRay(BSplineCurve row, Frame3d frame, Point3d point)
    {
        var radial = ConicalTurnHorizontal(point, frame.Origin);
        var cut = new Plane3d(frame.Origin, frame.ZAxis.Cross(radial));
        var hits = row.IntersectPlane(cut, coplanarTolerance: 1e-13).Where(hit => !hit.IsRange &&
            ConicalTurnHorizontal(hit.Point, frame.Origin).Dot(radial) > 0).Select(hit => hit.Parameters.Min).ToArray();
        if (hits is [var hit])
            return hit;
        var seamSlack = CertifiedGeometry.Gamma(32) * Math.Max(1, Math.Max(Math.Abs(row.DomainStart), Math.Abs(row.DomainEnd)));
        return hits.Length == 2 && hits.Any(u => Math.Abs(u - row.DomainStart) <= seamSlack) &&
            hits.Any(u => Math.Abs(u - row.DomainEnd) <= seamSlack) ? row.DomainStart : null;
    }

    private static bool IsConicalTurnVertical(Vector3d axis) => axis.X == 0 && axis.Y == 0 && Math.Abs(axis.Z) == 1;

    private static Vector3d ConicalTurnHorizontal(Point3d point, Point3d origin) => new(point.X - origin.X, point.Y - origin.Y, 0);
}
