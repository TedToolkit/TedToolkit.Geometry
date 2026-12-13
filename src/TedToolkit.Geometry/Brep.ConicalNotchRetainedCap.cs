// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the planar cap between the two rail contacts of the SolidCore #23648 Turn.

using System.Diagnostics.CodeAnalysis;
using PreparedTurns = TedToolkit.Geometry.ExactRoundBuilder.PreparedConicalNotchTurns;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record ConicalNotchCapRail(BSplineCurve Curve, ParameterInterval Interval, BSplineCurve CapTrim,
        BSplineCurve2d RoundTrim, int LowStation, bool CapTrimReversed, double CapLift, double RoundLift)
    {
        internal int CapStartStation => CapTrimReversed ? 1 - LowStation : LowStation;

        internal BrepEdge CreateEdge(BrepVertexId firstX, BrepVertexId secondX, double tolerance) =>
            new(Curve, Interval, LowStation == 0 ? firstX : secondX, LowStation == 0 ? secondX : firstX) { Tolerance = tolerance };

        internal BrepTrim OnCap(BrepEdgeId edge) => new(edge, null, CapTrimReversed, CapTrim);
    }

    internal sealed record ConicalNotchRetainedCap(BrepLoopId Loop, BrepFaceUse Outward, ConicalNotchCapRail ConeRail,
        ConicalNotchCapRail NotchRail, BrepEdgeId[] NotchGuidesInCapOrder, BrepVertexId[] InternalNotchVertices)
    {
        internal BrepLoop CreateLoop(BrepEdgeId coneRail, BrepEdgeId notchRail) =>
            new BrepLoop([ConeRail.OnCap(coneRail), NotchRail.OnCap(notchRail)]);
    }

    private readonly record struct ConicalNotchCapGuide(BrepEdgeId Id, BrepVertexId Low, BrepVertexId High,
        ParameterInterval Interval, bool CapReversed)
    {
        public BrepVertexId Start => CapReversed ? High : Low;
        public BrepVertexId End => CapReversed ? Low : High;
    }

    internal bool TryPrepareConicalNotchRetainedCap(BrepFaceId cap, BrepFaceId cone, BrepFaceId notch,
        BrepEdgeId coneGuide, ReadOnlySpan<BrepEdgeId> notchGuides, PreparedTurns turns, double tolerance,
        [NotNullWhen(true)] out ConicalNotchRetainedCap? result, CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        var budget = Math.Min(tolerance, Tolerance / 16);
        if (!(budget > 0 && double.IsFinite(budget)) || notchGuides.Length < 1 ||
            notchGuides.IndexOf(coneGuide) >= 0 || cap == cone || cap == notch || cone == notch ||
            GetFace(cap) is not { Plane: { } plane, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null } owner ||
            owner.Loops.IsEmpty)
            return false;

        try
        {
            var outer = owner.Loops[0];
            var source = GetLoop(outer);
            if (source.Vertex.HasValue || source.TrimCount - 1 != notchGuides.Length)
                return false;
            var coneSlot = -1;
            for (var i = 0; i < source.TrimCount; i++)
            {
                if (source.GetTrim(i).Edge != coneGuide)
                    continue;
                if (coneSlot >= 0)
                    return false;
                coneSlot = i;
            }
            if (coneSlot < 0 || ReadGuide(coneSlot, cone) is not { } coneSource)
                return false;

            var chain = new ConicalNotchCapGuide[notchGuides.Length];
            var internalVertices = new BrepVertexId[chain.Length - 1];
            var seen = new HashSet<BrepEdgeId>();
            var head = coneSource.End;
            for (var i = 0; i < chain.Length; i++)
            {
                var slot = (coneSlot + 1 + i) % source.TrimCount;
                if (ReadGuide(slot, notch) is not { } guide || !notchGuides.Contains(guide.Id) || !seen.Add(guide.Id) || guide.Start != head)
                    return false;
                if (i > 0)
                {
                    var prior = chain[i - 1];
                    if (guide.CapReversed != prior.CapReversed ||
                        (guide.CapReversed ? guide.Interval.Max != prior.Interval.Min : guide.Interval.Min != prior.Interval.Max) ||
                        !IsDisposableJoin(head, prior.Id, guide.Id) || internalVertices.AsSpan(0, i - 1).Contains(head))
                        return false;
                    internalVertices[i - 1] = head;
                }
                chain[i] = guide;
                head = guide.End;
            }
            if (head != coneSource.Start)
                return false;

            var firstMouth = ReadMouth(turns.First.HeldSide.Edge);
            var secondMouth = ReadMouth(turns.Second.HeldSide.Edge);
            if (firstMouth is not { } first || secondMouth is not { } second || first == second)
                return false;
            var firstTrace = turns.First.BetweenRounds;
            var secondTrace = turns.Second.BetweenRounds;
            var firstX = firstTrace.Curve.Evaluate(firstTrace.Curve.DomainStart);
            var secondX = secondTrace.Curve.Evaluate(secondTrace.Curve.DomainStart);
            if (!(firstX.OffsetFrom(secondX).Length > 4 * budget))
                return false;

            var domain = owner.ModeledDomain ?? owner.NurbsForm.ActiveSurfaceBounds;
            var capUvFirst = plane.GetParameters(firstX);
            var capUvSecond = plane.GetParameters(secondX);
            var notchBackward = chain[0].CapReversed;
            var notchLow = notchBackward ? chain[^1].Low : chain[0].Low;
            var notchClock = notchBackward ? new ParameterInterval(chain[^1].Interval.Min, chain[0].Interval.Max) :
                new ParameterInterval(chain[0].Interval.Min, chain[^1].Interval.Max);
            if (ReadRail(turns.ConeRound, firstTrace.FirstTrim, secondTrace.FirstTrim, coneSource.Low,
                    coneSource.CapReversed) is not { } coneRail ||
                ReadRail(turns.NotchRound, firstTrace.SecondTrim, secondTrace.SecondTrim, notchLow, notchBackward) is not { } notchRail ||
                !(coneSource.Interval.Min < coneRail.Interval.Min && coneRail.Interval.Max < coneSource.Interval.Max &&
                    notchClock.Min < notchRail.Interval.Min && notchRail.Interval.Max < notchClock.Max) ||
                coneRail.CapStartStation == notchRail.CapStartStation)
                return false;

            var provisional = new BrepLoop([new BrepTrim(null, null, coneRail.CapTrimReversed, coneRail.CapTrim),
                new BrepTrim(null, null, notchRail.CapTrimReversed, notchRail.CapTrim)]);
            var precision = FaceUvRegion.ReadResolution(domain);
            var winding = GetFaceLoopUvOrientation(cap, outer, cancellationToken);
            if (winding == BrepLoopOrientation.Undetermined ||
                ReadLoopOrientation(provisional, precision, cancellationToken, requireConnected: true, out _) != winding ||
                !OnlyMeetAtCommonEnds(coneRail, notchRail, precision))
                return false;

            foreach (var loop in owner.Loops[1..])
            {
                if (ReadLoopNestingSample(owner, GetLoop(loop), cancellationToken) is not { } sample ||
                    ClassifyLoopUv(owner, provisional, sample, budget).Location != BrepLoopUvLocation.Inside)
                    return false;
            }

            result = new(outer, ReadOutwardFaceUse(cap), coneRail, notchRail, Array.ConvertAll(chain, item => item.Id), internalVertices);
            return true;

            ConicalNotchCapGuide? ReadGuide(int slot, BrepFaceId wall)
            {
                var capTrim = source.GetTrim(slot);
                if (capTrim.Edge is not { } id || GetEdge(id) is not { StartVertex: { } low, EndVertex: { } high, MassAttribute: null } edge ||
                    low == high || GetRadialEdgeUses(id) is not [var a, var b] ||
                    (a.Face, b.Face) != (cap, wall) && (a.Face, b.Face) != (wall, cap) ||
                    GetOutwardSeamFaceUses(id) is not { } sides)
                    return null;
                var capUse = a.Face == cap ? a : b;
                var wallUse = a.Face == wall ? a : b;
                var wallFace = GetFace(wall);
                var wallTrim = GetLoop(wallFace.Loops[wallUse.LoopIndex]).GetTrim(wallUse.TrimIndex);
                var range = edge.Interval;
                if (!(range.Length > 0 && range.IsBounded) || capUse.LoopIndex != 0 || capUse.TrimIndex != slot ||
                    capUse.IsUpper != capTrim.IsReversed || wallUse.IsUpper != wallTrim.IsReversed || wallTrim.Edge != id ||
                    (a.IsUpper ^ (a.Face == sides.First.Face ? sides.First.IsReversed : sides.Second.IsReversed)) ==
                    (b.IsUpper ^ (b.Face == sides.First.Face ? sides.First.IsReversed : sides.Second.IsReversed)) ||
                    !range.HasSameBounds(capTrim.ParameterCurve.DomainStart, capTrim.ParameterCurve.DomainEnd) ||
                    !range.HasSameBounds(wallTrim.ParameterCurve.DomainStart, wallTrim.ParameterCurve.DomainEnd) ||
                    BrepCurveGeometry.ReadExactAffineSpline(wallTrim.ParameterCurve, range) is not { } raw)
                    return null;
                var chart = wallFace.ModeledDomain ?? wallFace.NurbsForm.ActiveSurfaceBounds;
                var v = raw.Evaluate(range.Midpoint).Y;
                var guide = new LineSegment3d(new(range.Min, v, 0), new(range.Max, v, 0)).ToBSplineCurve().Reparameterize(range);
                var slack = CertifiedGeometry.Gamma(32) * Math.Max(1, chart.MaximumMagnitude);
                if (!range.IsContainedBy(chart.U) || !chart.V.Contains(v) || !raw.FitsAlignedCurve(guide, slack))
                    return null;
                return new(id, low, high, range, capTrim.IsReversed);
            }

            BrepVertexId? ReadMouth(BrepEdgeId side)
            {
                if (!HasWindowRadialPair(side, cone, notch))
                    return null;
                var edge = GetEdge(side);
                var atLow = edge.StartVertex == coneSource.Low || edge.EndVertex == coneSource.Low;
                var atHigh = edge.StartVertex == coneSource.High || edge.EndVertex == coneSource.High;
                return atLow == atHigh ? null : atLow ? coneSource.Low : coneSource.High;
            }

            bool IsDisposableJoin(BrepVertexId vertex, BrepEdgeId before, BrepEdgeId after)
            {
                if (vertex == coneSource.Low || vertex == coneSource.High || GetVertex(vertex).MassAttribute.HasValue)
                    return false;
                for (var i = 0; i < _edges.Length; i++)
                {
                    if (i != before.Index && i != after.Index && (_edges[i].StartVertex == vertex || _edges[i].EndVertex == vertex))
                        return false;
                }
                return !_loops.Any(loop => loop.Vertex == vertex);
            }

            ConicalNotchCapRail? ReadRail(BSplineSurface round, BSplineCurve2d firstTrim, BSplineCurve2d secondTrim,
                BrepVertexId sourceLow, bool capReversed)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = firstTrim.Evaluate(firstTrim.DomainStart);
                var b = secondTrim.Evaluate(secondTrim.DomainStart);
                var roundDomain = round.ActiveSurfaceBounds;
                var firstLow = a.X < b.X;
                var low = firstLow ? a.X : b.X;
                var high = firstLow ? b.X : a.X;
                var range = new ParameterInterval(low, high);
                if (a.Y != b.Y || (a.Y != roundDomain.V.Min && a.Y != roundDomain.V.Max) ||
                    !(roundDomain.U.Min < low && low < high && high < roundDomain.U.Max) ||
                    (firstLow ? first : second) != sourceLow)
                    return null;
                var spatial = round.CreateIsoCurveAtV(a.Y).Extract(range);
                if (!spatial.IsClamped || !spatial.TryBoundDistanceToPoint(new(low, low), firstLow ? firstX : secondX, out var enter) ||
                    !spatial.TryBoundDistanceToPoint(new(high, high), firstLow ? secondX : firstX, out var leave) ||
                    Math.Max(enter, leave) > budget / 8)
                    return null;

                var capControls = new Point3d[spatial.ControlPoints.Length];
                for (var i = 0; i < capControls.Length; i++)
                {
                    var uv = i == 0 ? (firstLow ? capUvFirst : capUvSecond) : i == capControls.Length - 1 ?
                        (firstLow ? capUvSecond : capUvFirst) : plane.GetParameters(spatial.ControlPoints[i]);
                    if (!domain.Contains(uv))
                        return null;
                    capControls[i] = new(uv.X, uv.Y, 0);
                }
                var uvOnCap = BSplineCurve.FromControlNet(spatial.Degree, capControls, spatial.Knots, spatial.Weights);
                var uvOnRound = new BSplineCurve2d(1, [new(low, a.Y), new(high, a.Y)], [low, low, high, high]);
                if (!CurveGapQueries.TryBoundLiftGapInDomain(spatial, uvOnCap, owner.NurbsForm, domain, range, budget / 8,
                        cancellationToken, out var capLift, usePolynomialPieces: true) ||
                    !CurveGapQueries.TryBoundLiftGapInDomain(spatial, uvOnRound, round, roundDomain, range, budget / 8,
                        cancellationToken, out var roundLift, usePolynomialPieces: true))
                    return null;

                var trace = new CurveOnSurface(owner.Surface, uvOnCap, domain);
                var membership = ClassifyFaceCurve(cap, trace, budget, cancellationToken);
                if (membership.Intervals.IsEmpty || !membership.IsolatedContacts.IsEmpty)
                    return null;
                foreach (var part in membership.Intervals)
                    if (part.Start.Classification.Location != BrepFacePointLocation.Interior ||
                        part.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                        part.End.Classification.Location != BrepFacePointLocation.Interior)
                        return null;
                return new(spatial, range, uvOnCap, uvOnRound, firstLow ? 0 : 1, capReversed, capLift, roundLift);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool OnlyMeetAtCommonEnds(ConicalNotchCapRail cone, ConicalNotchCapRail notch, double precision)
    {
        if (!WindowIntersectionClear(cone.CapTrim.IntersectSelf(precision)) || !WindowIntersectionClear(notch.CapTrim.IntersectSelf(precision)))
            return false;
        var contacts = cone.CapTrim.IntersectCurve(notch.CapTrim, precision);
        if (contacts.LinearOverlaps.Length != 0 || contacts.CurvedOverlaps.Length != 0)
            return false;
        var sameOrder = cone.LowStation == notch.LowStation;
        foreach (var point in contacts.Points)
            if (!(Matches(cone.CapTrim, point.FirstParameter, point.FirstPoint, true) &&
                  Matches(notch.CapTrim, point.SecondParameter, point.SecondPoint, sameOrder)) &&
                !(Matches(cone.CapTrim, point.FirstParameter, point.FirstPoint, false) &&
                  Matches(notch.CapTrim, point.SecondParameter, point.SecondPoint, !sameOrder)))
                return false;
        return true;

        bool Matches(BSplineCurve trim, double parameter, Point3d point, bool low)
        {
            var t = low ? trim.DomainStart : trim.DomainEnd;
            var (end, derivative) = trim.EvaluateWithDerivative(t, low ? SplineKnotSide.Right : SplineKnotSide.Left);
            return end.OffsetFrom(point).Length <= 4 * precision && Math.Abs(t - parameter) * derivative.Length <= 4 * precision;
        }
    }
}
