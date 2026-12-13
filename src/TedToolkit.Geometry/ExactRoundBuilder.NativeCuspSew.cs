// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded End/Join/RunsOut operands of the ordered fillet merge.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryPrepareNativeCuspSew(Brep lead, Brep.MixedCuspRolloverPlan plan,
        NativeCuspRegularRound regular, BSplineSurface rawRound, BSplineSurface continuedCliff,
        NativeCuspRegularEnd far, RebuiltRoundRails rails, BSplineSurface transition,
        double radius, double regularFit, double transitionFit, CancellationToken cancellationToken,
        [NotNullWhen(true)] out NativeCuspSewGeometry? geometry)
    {
        geometry = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!(regularFit > 0 && transitionFit > 0 && radius > Math.Max(regularFit, transitionFit) && double.IsFinite(radius)) ||
            plan.CliffEnds is not [var cliffVertex] ||
            !TryPrepareNativeCuspRegularSew(lead, regular, rawRound, continuedCliff, far, transition, radius, regularFit,
                cancellationToken, out var boundaries) ||
            !TryPrepareCuspLine(regular.RoofRim, cliffVertex, regular.CliffRoof, regular.Roof, regular.Cliff,
                extended: false, out var roof) ||
            !TryPrepareCuspLine(regular.BossRuling, cliffVertex, regular.CliffBoss, regular.Boss, regular.Cliff,
                extended: true, out var ruling) ||
            !TryPrepareCuspJoinRim(out var join))
            return false;

        var edge = lead.GetEdge(plan.ConvexEndArc);
        var cusp = edge.StartVertex == plan.Joint ? edge.EndVertex : edge.EndVertex == plan.Joint ? edge.StartVertex : null;
        if (cusp is not { } runOut)
            return false;
        var end = lead.GetVertex(runOut).Point;
        var first = rails.FirstRail;
        var second = rails.SecondRail;
        if (!StartsAt(first, regular.JoinBoss) && !EndsAt(first, regular.JoinBoss))
            (first, second) = (second, first);
        var skin = transition.ActiveSurfaceBounds;
        var oldLead = lead.GetFace(plan.ConvexRoundFace);
        if (NativeCuspLeadSewChart.FromLead(oldLead) is not { } publishedLead ||
            !TryPrepareOtherCuspLeadRail(oldLead, publishedLead.Source, out var retainedLeadRail) ||
            !TryPrepareTransitionRail(first, regular.JoinBoss, lead.GetFace(regular.Boss).Surface, skin.U.Min,
                projectedInFace: true, out var bossRail) ||
            !TryPrepareTransitionRail(second, regular.JoinRoof, publishedLead.Carrier, skin.U.Max,
                projectedInFace: false, out var leadRail))
            return false;

        geometry = new(boundaries.Cliff, boundaries.Round, new BrepFace(transition, []),
            Vertex(regular.CliffRoof, regularFit), Vertex(regular.CliffBoss, regularFit),
            Vertex(regular.JoinRoof, leadRail.Edge.Tolerance), Vertex(regular.JoinBoss, bossRail.Edge.Tolerance),
            roof, ruling, join, boundaries.RoofRail, boundaries.BossRail, boundaries.FarSection, boundaries.JoinSection,
            bossRail, leadRail) { PublishedLead = publishedLead, OuterLeadRail = retainedLeadRail };
        return true;

        BrepVertex Vertex(Point3d point, double zone) => new(point) { Tolerance = Math.Max(regularFit, zone) };

        bool StartsAt(BSplineCurve curve, Point3d contact) =>
            curve.Evaluate(curve.DomainStart).OffsetFrom(contact).Length < transitionFit;

        bool EndsAt(BSplineCurve curve, Point3d contact) =>
            curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left).OffsetFrom(contact).Length < transitionFit;

        bool TryPrepareTransitionRail(BSplineCurve curve, Point3d contact, BSplineSurface surface, double u, bool projectedInFace,
            [NotNullWhen(true)] out NativeCuspSewBoundary? sewn)
        {
            sewn = null;
            if (EndsAt(curve, contact) && StartsAt(curve, end))
                curve = curve.Reverse();
            if (!StartsAt(curve, contact) || !EndsAt(curve, end))
                return false;
            var clock = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            if (clock != skin.V)
                return false;
            var section = new BSplineCurve(1, [new(u, skin.V.Min, 0), new(u, skin.V.Max, 0)],
                [clock.Min, clock.Min, clock.Max, clock.Max]);
            var skinBoundary = transition.CreateIsoCurveAtU(u);
            // Skinning changes the subdivision of the shared clock. Compare
            // the two representatives on every common Bézier interval.
            var breaks = curve.Knots.ToArray().Concat(skinBoundary.Knots.ToArray()).Distinct().Order().ToArray();
            for (var i = 1; i < breaks.Length; i++)
            {
                var span = new ParameterInterval(breaks[i - 1], breaks[i]);
                if (!curve.TryBoundCorrespondenceGap(span, skinBoundary, span, out var gap,
                        cancellationToken: cancellationToken) || gap > transitionFit)
                    return false;
            }
            if (!surface.TryRedropNativeBlendBoundary(curve, clock, transitionFit, cancellationToken, out var drop))
                return false;
            var ownerTrim = drop.Trace.ParameterCurve;
            var zone = ReadNativeCuspTransitionRailZone(curve, clock, surface, drop, transitionFit, lead.Tolerance,
                projectedInFace, cancellationToken);
            // The owner occurrence and the skin occurrence keep the same
            // spatial representative even when the owner's UV fit changes.
            sewn = new(new BrepEdge(curve, clock, null, null) { Tolerance = zone }, section, ownerTrim);
            return true;
        }

        bool TryPrepareOtherCuspLeadRail(BrepFace owner, Bounds2d chart, out (BrepEdgeId, NativeCuspSewBoundary) result)
        {
            result = default;
            if (owner.Loops is not [var loop])
                return false;
            var found = false;
            foreach (var use in lead.GetLoop(loop).Edges)
            {
                if (use.Edge == regular.JoinRim || use.Edge == plan.ConvexEndArc)
                    continue;
                var original = lead.GetEdge(use.Edge);
                var clock = original.Interval;
                if (!ReadAffine(use.ParameterCurve, clock, out var uv) || uv.Start.Y != chart.V.Min || uv.End.Y != chart.V.Min ||
                    Math.Abs(uv.End.X - uv.Start.X) != chart.Width)
                    continue;
                if (found || lead.GetRadialEdgeUses(use.Edge) is not [var first, var second])
                    return false;
                var other = first.Face == plan.ConvexRoundFace ? second.Face : first.Face;
                var a = owner.Surface.Evaluate(uv.Start.X, uv.Start.Y);
                var b = owner.Surface.Evaluate(uv.End.X, uv.End.Y);
                var span = b.OffsetFrom(a);
                var basis = new LineSegment3d(a.Along(span, -.5), b.Along(span, .5));
                var held = new ParameterInterval(.25, .75);
                if (!TryReadLineTrim(use.Edge, plan.ConvexRoundFace, clock, clock, out var ownTrim, held) ||
                    !TryReadLineTrim(use.Edge, other, clock, clock, out var otherTrim, held))
                    return false;
                var line = (original with { Curve = Linear(a, b, held), Interval = held }).WithNativeCarrier(true, basis);
                result = (use.Edge, new(line, ownTrim, otherTrim));
                found = true;
            }
            return found;
        }

        bool TryPrepareCuspLine(BrepEdgeId id, BrepVertexId at, Point3d contact, BrepFaceId firstFace, BrepFaceId secondFace,
            bool extended, [NotNullWhen(true)] out NativeCuspSewBoundary? sewn)
        {
            sewn = null;
            var original = lead.GetEdge(id);
            var clock = original.Interval;
            var fromStart = original.StartVertex == at;
            if (!fromStart && original.EndVertex != at || original.CurveLabel is not null ||
                !ReadAffine(original.Curve, clock, out var basis))
                return false;
            if (original.NativeLineBasis is { } native)
                basis = native;
            var basisClock = original.NativeLineBasis is null ? clock : new ParameterInterval(0, 1);
            var direction = basis.End.OffsetFrom(basis.Start);
            var fraction = contact.OffsetFrom(basis.Start).Dot(direction) / direction.LengthSquared;
            var t = basisClock.Evaluate(fraction);
            var delta = fromStart ? t - clock.Min : clock.Max - t;
            var range = fromStart ? new ParameterInterval(t, clock.Max) : new ParameterInterval(clock.Min, t);
            if (!(range.Length > 0 && double.IsFinite(range.Length)) || (fromStart ? t >= clock.Max : t <= clock.Min) ||
                (extended ? delta >= 0 : delta <= 0) ||
                PointOn(basis, basisClock, t).OffsetFrom(contact).Length > regularFit ||
                !TryReadLineTrim(id, firstFace, clock, range, out var firstTrim) ||
                !TryReadLineTrim(id, secondFace, clock, range, out var secondTrim))
                return false;
            var curve = Linear(PointOn(basis, basisClock, range.Min), PointOn(basis, basisClock, range.Max), range);
            var kept = (original with { Curve = curve, Interval = range })
                .WithNativeCarrier(original.IsNativeBareLine, original.NativeLineBasis);
            sewn = new(kept, firstTrim, secondTrim);
            return true;
        }

        // cylinder_fillet_geom_parts_of extends both ordinary End stations by
        // the solver's default half-span before it creates the line rails on
        // the cone's unit axial clock. Shrinking the face keeps the line clock.
        bool TryPrepareCuspJoinRim([NotNullWhen(true)] out NativeCuspSewBoundary? sewn)
        {
            sewn = null;
            var id = regular.JoinRim;
            var original = lead.GetEdge(id);
            if (original.NativeLineBasis is not null)
                return TryPrepareCuspLine(id, plan.Joint, regular.JoinRoof, regular.Roof, plan.ConvexRoundFace,
                    extended: false, out sewn);
            var clock = original.Interval;
            var fromStart = original.StartVertex == plan.Joint;
            if ((!fromStart && original.EndVertex != plan.Joint) || !ReadAffine(original.Curve, clock, out var trimmed))
                return false;
            var owner = lead.GetFace(plan.ConvexRoundFace);
            var surface = owner.Surface;
            if (surface is not { DegreeU: 1, ControlPointCountU: 2 } || owner.SurfaceLabel is not CylinderFaceLabel ||
                !TryReadLineTrim(id, plan.ConvexRoundFace, clock, clock, out var trim))
                return false;
            var domain = surface.ActiveSurfaceBounds;
            var uv0 = trim.ControlPoints[0];
            var uv1 = trim.ControlPoints[^1];
            if (uv0.Y != uv1.Y || uv0.Y != domain.V.Min && uv0.Y != domain.V.Max || uv0.X == uv1.X)
                return false;
            var forward = uv0.X < uv1.X;
            var start = surface.Evaluate(forward ? domain.U.Min : domain.U.Max, uv0.Y);
            var end = surface.Evaluate(forward ? domain.U.Max : domain.U.Min, uv0.Y);
            var span = end.OffsetFrom(start);
            var basis = new LineSegment3d(start.Along(span, -.5), end.Along(span, .5));
            var natural = new ParameterInterval(0, 1);
            var a = ClockAt(basis, trimmed.Start);
            var b = ClockAt(basis, trimmed.End);
            var cut = ClockAt(basis, regular.JoinRoof);
            var retained = fromStart ? new ParameterInterval(cut, b) : new ParameterInterval(a, cut);
            var p = clock.Evaluate(ClockAt(trimmed, regular.JoinRoof));
            var piece = fromStart ? new ParameterInterval(p, clock.Max) : new ParameterInterval(clock.Min, p);
            if (!(a < cut && cut < b && clock.Min < p && p < clock.Max) ||
                PointOn(basis, natural, cut).OffsetFrom(regular.JoinRoof).Length > regularFit ||
                !TryReadLineTrim(id, regular.Roof, clock, piece, out var roof, retained) ||
                !TryReadLineTrim(id, plan.ConvexRoundFace, clock, piece, out var round, retained))
                return false;
            var curve = Linear(PointOn(basis, natural, retained.Min), PointOn(basis, natural, retained.Max), retained);
            var kept = (original with { Curve = curve, Interval = retained }).WithNativeCarrier(true, basis);
            sewn = new(kept, roof, round);
            return true;

            static double ClockAt(LineSegment3d line, Point3d point)
            {
                var span = line.End.OffsetFrom(line.Start);
                return point.OffsetFrom(line.Start).Dot(span) / span.LengthSquared;
            }
        }

        bool TryReadLineTrim(BrepEdgeId id, BrepFaceId face, ParameterInterval clock, ParameterInterval range,
            [NotNullWhen(true)] out BSplineCurve? curve, ParameterInterval? publishedClock = null)
        {
            curve = null;
            foreach (var use in lead.GetRadialEdgeUses(id))
            {
                if (use.Face != face)
                    continue;
                var loop = lead.GetFace(face).Loops[use.LoopIndex];
                var original = lead.GetLoop(loop).GetTrim(use.TrimIndex).ParameterCurve;
                if (!ReadAffine(original, clock, out var line))
                    return false;
                curve = Linear(PointOn(line, clock, range.Min), PointOn(line, clock, range.Max), publishedClock ?? range);
                return true;
            }
            return false;
        }

        static bool ReadAffine(ICurve3d source, ParameterInterval clock, out LineSegment3d line)
        {
            line = default;
            var form = BrepCurveGeometry.ReadExactAffineSpline(source, clock);
            if (form is not { Degree: 1, ControlPoints: [var first, var last] } || first == last ||
                !(form.Weights.IsEmpty || form.Weights is [var a, var b] && a == b && a > 0))
                return false;
            line = new(first, last);
            return true;
        }

        static Point3d PointOn(LineSegment3d line, ParameterInterval clock, double t)
        {
            var fraction = (t - clock.Min) / clock.Length;
            var d = line.End.OffsetFrom(line.Start);
            return new(Math.FusedMultiplyAdd(fraction, d.X, line.Start.X),
                Math.FusedMultiplyAdd(fraction, d.Y, line.Start.Y), Math.FusedMultiplyAdd(fraction, d.Z, line.Start.Z));
        }

        static BSplineCurve Linear(Point3d first, Point3d last, ParameterInterval range) =>
            new(1, [first, last], [range.Min, range.Min, range.Max, range.Max]);
    }
}
