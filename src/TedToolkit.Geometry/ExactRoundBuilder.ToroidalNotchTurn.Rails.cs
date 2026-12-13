// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record ToroidalNotchRail(BSplineCurve Curve, ParameterInterval Clock, ICurve3d RetainedTrim,
        BSplineCurve2d RoundTrim, bool StartsAtFirst, double RetainedLift, double RoundLift);

    internal sealed record ToroidalNotchRoundMeridian(BSplineCurve Curve, ParameterInterval Clock, BSplineCurve2d LowTrim,
        BSplineCurve2d HighTrim, double LowLift, double HighLift);

    internal sealed record ToroidalNotchRails(ToroidalNotchRail OuterCap, ToroidalNotchRail NotchCap,
        ToroidalNotchRail OuterWall, ToroidalNotchRail NotchWall, ToroidalNotchRail InnerCap,
        ToroidalNotchRail InnerWall, ToroidalNotchRoundMeridian InnerMeridian);

    private static bool TryBuildToroidalNotchRails(Brep body, BrepFaceId cap, BrepFaceId torus, BrepFaceId notch,
        BSplineSurface outerRound, BSplineSurface notchRound, BSplineSurface innerRound, ToroidalNotchTurn first,
        ToroidalNotchTurn second, ToroidalNotchRims rims, double torusWallHeight, double room, CancellationToken token,
        [NotNullWhen(true)] out ToroidalNotchRails? result)
    {
        result = null;
        var capOwner = body.GetFace(cap);
        var plane = capOwner.Plane!;
        var capForm = capOwner.Surface;
        var capDomain = capOwner.ModeledDomain ?? capForm.ActiveSurfaceBounds;
        var innerDomain = innerRound.ActiveSurfaceBounds;
        var innerU = innerDomain.U;
        var innerV = innerDomain.V;
        var capJoint = innerRound.CreateIsoCurveAtV(innerV.Min).Evaluate(innerU.Min);
        var wallJoint = innerRound.CreateIsoCurveAtV(innerV.Max).Evaluate(innerU.Min);
        var a = first.BetweenRounds;
        var b = second.BetweenRounds;
        var c = first.BetweenRoundAndWall;
        var d = second.BetweenRoundAndWall;
        var firstX = a.Curve.Evaluate(0);
        var secondX = b.Curve.Evaluate(0);
        var firstP = End(a.Curve);
        var secondP = End(b.Curve);
        if (!BuildCap(outerRound, a.FirstTrim.Evaluate(0), b.FirstTrim.Evaluate(0), firstX, secondX,
                torus, rims.Outer, closed: false, out var outerCap) ||
            !BuildCap(notchRound, a.SecondTrim.Evaluate(0), b.SecondTrim.Evaluate(0), firstX, secondX,
                notch, rims.Notch, closed: false, out var notchCap) ||
            !BuildWall(torus, outerRound, EndUv(c.FirstTrim), EndUv(d.FirstTrim), first.HeldSide.Point, second.HeldSide.Point,
                rims.Outer, torusWallHeight, closed: false, out var outerWall) ||
            !BuildWall(notch, notchRound, EndUv(a.SecondTrim), EndUv(b.SecondTrim), firstP, secondP,
                rims.Notch, firstP.Z, closed: false, out var notchWall) ||
            !BuildCap(innerRound, new(innerU.Min, innerV.Min), new(innerU.Max, innerV.Min),
                capJoint, capJoint, torus, [], closed: true, out var innerCap) ||
            !BuildWall(torus, innerRound, new(innerU.Min, innerV.Max), new(innerU.Max, innerV.Max),
                wallJoint, wallJoint, [], torusWallHeight, closed: true, out var innerWall) ||
            !BuildInnerMeridian(out var meridian))
            return false;
        result = new(outerCap, notchCap, outerWall, notchWall, innerCap, innerWall, meridian);
        return true;

        bool BuildCap(BSplineSurface round, Point2d from, Point2d to, Point3d firstPoint, Point3d secondPoint,
            BrepFaceId wall, BrepEdgeId[] guides, bool closed, [NotNullWhen(true)] out ToroidalNotchRail? rail)
        {
            rail = null;
            token.ThrowIfCancellationRequested();
            if (!TryReadCurve(round, from, to, firstPoint, secondPoint, wall, guides, closed, out var span, out var carrier))
                return false;

            var controls = new Point3d[carrier.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var uv = plane.GetParameters(carrier.ControlPoints[i]);
                if (!capDomain.Contains(uv))
                    return false;
                controls[i] = new(uv.X, uv.Y, 0);
            }
            var capTrim = BSplineCurve.FromControlNet(carrier.Degree, controls, carrier.Knots, carrier.Weights);
            var roundTrim = AcrossU(span, from.Y);
            if (!ProveLift(carrier, capTrim, capForm, capDomain, span, out var onCap) ||
                !ProveLift(carrier, roundTrim, round, round.ActiveSurfaceBounds, span, out var onRound))
                return false;

            var membership = body.ClassifyFaceCurve(cap, new CurveOnSurface(capForm, capTrim, capDomain), room, token);
            if (membership.Intervals.IsEmpty || !membership.IsolatedContacts.IsEmpty)
                return false;
            var through = span.Min;
            foreach (var interval in membership.Intervals)
            {
                if (interval.Start.Parameter != through ||
                    interval.Start.Classification.Location != BrepFacePointLocation.Interior ||
                    interval.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                    interval.End.Classification.Location != BrepFacePointLocation.Interior)
                    return false;
                through = interval.End.Parameter;
            }
            if (through != span.Max)
                return false;
            rail = new(carrier, span, capTrim, roundTrim, from.X < to.X, onCap, onRound);
            return true;
        }

        bool BuildWall(BrepFaceId wall, BSplineSurface round, Point2d from, Point2d to, Point3d firstPoint,
            Point3d secondPoint, BrepEdgeId[] guides, double height, bool closed,
            [NotNullWhen(true)] out ToroidalNotchRail? rail)
        {
            rail = null;
            token.ThrowIfCancellationRequested();
            if (!TryReadCurve(round, from, to, firstPoint, secondPoint, wall, guides, closed, out var span, out var carrier))
                return false;
            var owner = body.GetFace(wall);
            var support = owner.NurbsForm;
            var domain = owner.ModeledDomain ?? support.ActiveSurfaceBounds;
            if (!span.IsContainedBy(domain.U))
                return false;

            var middle = span.Midpoint;
            var expected = carrier.Evaluate(middle);
            var meridian = support.CreateIsoCurveAtU(middle);
            var section = new Plane3d(new(0, 0, height), new(0, 0, 1));
            // A torus has two possible contacts at this height. The represented rail selects the one that
            // touches this round, and the entire stored clock is then proved on the selected source iso.
            var contacts = meridian.IntersectPlane(section, coplanarTolerance: Math.Min(1e-12, room / 1024))
                .Where(hit => !hit.IsRange && domain.V.Min < hit.Parameters.Min && hit.Parameters.Min < domain.V.Max)
                .Where(hit => CurveGapQueries.TryBoundPointDistance(hit.Point, expected, out var gap) && gap <= room / 8)
                .ToArray();
            if (contacts is not [var contact])
                return false;
            var v = contact.Parameters.Min;
            var wallTrim = AcrossU(span, v);
            var roundTrim = AcrossU(span, from.Y);
            if (!CurveGapQueries.TryProveSplineCorrespondence(carrier, support.CreateIsoCurveAtV(v), span, room,
                    token, out var aligned) || aligned > room ||
                !ProveLift(carrier, wallTrim, support, domain, span, out var onWall) ||
                !ProveLift(carrier, roundTrim, round, round.ActiveSurfaceBounds, span, out var onRound))
                return false;
            rail = new(carrier, span, wallTrim, roundTrim, from.X < to.X, onWall, onRound);
            return true;
        }

        bool TryReadCurve(BSplineSurface round, Point2d from, Point2d to, Point3d firstPoint, Point3d secondPoint,
            BrepFaceId wall, BrepEdgeId[] guides, bool closed, out ParameterInterval span,
            [NotNullWhen(true)] out BSplineCurve? curve)
        {
            span = new(from.X, to.X);
            curve = null;
            var chart = round.ActiveSurfaceBounds;
            if (from.Y != to.Y || from.Y != chart.V.Min && from.Y != chart.V.Max ||
                (closed ? span != chart.U : !(chart.U.Min < span.Min && span.Min < span.Max && span.Max < chart.U.Max)))
                return false;
            var section = round.CreateIsoCurveAtV(from.Y).Extract(span);
            var clock = span;
            if (!BoundEnd(section, from.X, firstPoint) || !BoundEnd(section, to.X, secondPoint) ||
                !closed && !guides.Any(id => HasInteriorGuide(id, wall, clock)))
                return false;
            curve = section;
            return true;
        }

        bool HasInteriorGuide(BrepEdgeId id, BrepFaceId wall, ParameterInterval span)
        {
            if (body.GetRadialEdgeUses(id) is not [var a, var b] || a.Face != wall && b.Face != wall)
                return false;
            var use = a.Face == wall ? a : b;
            var owner = body.GetFace(wall);
            var trim = body.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            var clock = body.GetEdge(id).Interval;
            if (!clock.HasSameBounds(trim.DomainStart, trim.DomainEnd))
                return false;
            var u = trim.Evaluate(clock.Midpoint).X;
            return span.Min < u && u < span.Max;
        }

        bool BuildInnerMeridian([NotNullWhen(true)] out ToroidalNotchRoundMeridian? meridian)
        {
            meridian = null;
            var low = innerRound.CreateIsoCurveAtU(innerU.Min);
            var high = innerRound.CreateIsoCurveAtU(innerU.Max);
            var lowTrim = AcrossV(innerV, innerU.Min);
            var highTrim = AcrossV(innerV, innerU.Max);
            if (!BoundEnd(low, innerV.Min, capJoint) || !BoundEnd(low, innerV.Max, wallJoint) ||
                !CurveGapQueries.TryProveSplineCorrespondence(low, high, innerV, room, token, out var opposed) || opposed > room ||
                !ProveLift(low, lowTrim, innerRound, innerDomain, innerV, out var lowLift) ||
                !ProveLift(low, highTrim, innerRound, innerDomain, innerV, out var highLift))
                return false;
            meridian = new(low, innerV, lowTrim, highTrim, lowLift, highLift);
            return true;
        }

        bool BoundEnd(BSplineCurve curve, double parameter, Point3d point) =>
            curve.TryBoundDistanceToPoint(new(parameter), point, out var gap) && gap <= room / 8;

        bool ProveLift(BSplineCurve curve, ICurve3d trim, BSplineSurface support, Bounds2d bounds,
            ParameterInterval span, out double gap) =>
            CurveGapQueries.TryBoundLiftGapInDomain(curve, trim, support, bounds, span, room, token, out gap,
                usePolynomialPieces: true) && gap <= room;

        static Point3d End(BSplineCurve curve) => curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
        static Point2d EndUv(BSplineCurve2d curve) => curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
        static BSplineCurve2d AcrossU(ParameterInterval span, double v) =>
            new(1, [new(span.Min, v), new(span.Max, v)], [span.Min, span.Min, span.Max, span.Max]);
        static BSplineCurve2d AcrossV(ParameterInterval span, double u) =>
            new(1, [new(u, span.Min), new(u, span.Max)], [span.Min, span.Min, span.Max, span.Max]);
    }
}