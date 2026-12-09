// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the whole-run existing-edge proof in topology/proto_topology/p2.rs and geom/tools.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using GapCurveJet = TedToolkit.Geometry.SurfaceCertification.GapCurveJet;

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    internal static bool IsUniqueSectionLiftEdge(Brep body, IReadOnlyCollection<BrepFaceId> descendants, BrepEdgeId edge,
        BrepVertexId start, BrepVertexId end)
    {
        if (start == end || !HasEnds(edge))
            return false;
        var radial = body.GetRadialEdgeUses(edge);
        if (radial.Length != 2 || radial[0].Face == radial[1].Face ||
            !descendants.Contains(radial[0].Face) || !descendants.Contains(radial[1].Face) ||
            !ReferenceEquals(body.GetFace(radial[0].Face).Surface, body.GetFace(radial[1].Face).Surface))
            return false;
        foreach (var face in descendants)
            foreach (var other in body.GetFaceEdgeIds(face))
                if (other != edge && HasEnds(other))
                    return false;
        return true;

        bool HasEnds(BrepEdgeId id)
        {
            var candidate = body.GetEdge(id);
            return candidate.StartVertex == start && candidate.EndVertex == end ||
                candidate.StartVertex == end && candidate.EndVertex == start;
        }
    }

    internal static double GetSectionLiftReuseLimit(double definitionTolerance, double faceTolerance, double bodyTolerance,
        double edgeTolerance)
    {
        var effectiveFaceTolerance = faceTolerance > 0 ? faceTolerance : bodyTolerance;
        // The native query uses the face's tolerance and caps what the existing edge contributes.
        var query = Math.Min(Math.Max(definitionTolerance, effectiveFaceTolerance), Math.Max(definitionTolerance, bodyTolerance));
        return query + Math.Min(edgeTolerance, bodyTolerance);
    }

    internal static bool CanReuseSectionLift(BSplineCurve guide, ParameterInterval guideRange, ICurve3d incomingTrim,
        BSplineSurface incomingSupport, CurveOnSurface retained, ParameterInterval retainedRange, bool reversed,
        (BrepVertex Start, BrepVertex End) anchors, double tolerance, double limit, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance >= 0 && double.IsFinite(tolerance) && limit > 0 && double.IsFinite(limit)) ||
            !retained.IsPlainSectionLift ||
            !IsBoundedContinuous(guide, guideRange) || !IsBoundedContinuous(retained.ParameterCurve, retainedRange) ||
            !PositionIsContinuous(retained.Surface.KnotsU, retained.Surface.DegreeU) ||
            !PositionIsContinuous(retained.Surface.KnotsV, retained.Surface.DegreeV))
            return false;

        var left = new SectionLiftRange(guideRange.Min, guideRange.Max);
        var right = reversed ? new SectionLiftRange(retainedRange.Max, retainedRange.Min) :
            new SectionLiftRange(retainedRange.Min, retainedRange.Max);
        var uvHull = ReadUvHull(retained.ParameterCurve);
        if (!TryReadSite(0, out var first) || !TryReadSite(1, out var last) ||
            !MeetsAnchor(first.Head, anchors.Start) || !MeetsAnchor(last.Head, anchors.End))
            return false;

        // The incoming spatial fit must still follow the original authored trim on its own support.
        var liftLimit = Math.Min(tolerance, limit / 8);
        if (!guide.TryBoundLiftGap(incomingTrim, incomingSupport, out var lift, guideRange,
                resolution: Math.Min(1e-9, liftLimit / 16), sufficientBound: liftLimit, cancellationToken: cancellationToken) ||
            !(lift <= liftLimit))
            return false;
        var room = ((Interval)limit).TightSubtract(lift).Low;
        var chord = last.Head - first.Head;
        var axis = chord.X.Magnitude >= Math.Max(chord.Y.Magnitude, chord.Z.Magnitude) ? 0 :
            chord.Y.Magnitude >= chord.Z.Magnitude ? 1 : 2;
        var direction = Coordinate(chord, axis);
        if (direction.Low <= 0 && direction.High >= 0)
            return false;
        var increases = direction.Low > 0;

        // A common abstract fraction pairs both entire original ranges. Neither spline is refitted.
        const int maximumPieces = 4096;
        var pieces = 1;
        var pending = new Stack<(SectionLiftSite From, SectionLiftSite To)>();
        pending.Push((first, last));
        while (pending.TryPop(out var pair))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (from, to) = pair;
            if (from.Distance.Low > room || to.Distance.Low > room)
                return false;
            if (ProvesPair(from, to, order: 2) || ProvesPair(from, to, order: 1))
                continue;
            var fraction = (from.Fraction + to.Fraction) * .5;
            if (pieces >= maximumPieces || fraction <= from.Fraction || fraction >= to.Fraction ||
                !TryReadSite(fraction, out var middle))
                return false;
            pieces++;
            pending.Push((middle, to));
            pending.Push((from, middle));
        }
        return true;

        bool MeetsAnchor(RoundedVector3d endpoint, BrepVertex anchor)
        {
            var reach = Math.Max(tolerance, anchor.Tolerance);
            return double.IsFinite(reach) && (endpoint - new RoundedVector3d(anchor.Point)).ScaledLength().High <= reach;
        }

        bool TryReadSite(double fraction, out SectionLiftSite site)
        {
            site = default;
            var t = left.At(fraction);
            var s = right.At(fraction);
            if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(guide, t, 0, out var a) ||
                !TryReadLiftJet(retained, uvHull, s, 0, out var b))
                return false;
            var distance = (a.Position - b.Position).ScaledLength();
            site = new(fraction, t, s, a.Position, distance);
            return distance.IsFinite;
        }

        bool ProvesPair(SectionLiftSite from, SectionLiftSite to, int order)
        {
            if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(guide, from.Guide.Hull(to.Guide), order, out var a) ||
                !TryReadLiftJet(retained, uvHull, from.Retained.Hull(to.Retained), order, out var b))
                return false;
            var firstA = a.First * left.Rate;
            var firstB = b.First * right.Rate;
            if (!ProvesDirection(Coordinate(firstA, axis)) || !ProvesDirection(Coordinate(firstB, axis)))
                return false;

            var width = ((Interval)to.Fraction).TightSubtract(from.Fraction);
            if (order == 2)
            {
                // The residual's endpoints and the h²/8 interpolation remainder enclose the full cell.
                var second = a.Second * left.Rate.Square() - b.Second * right.Rate.Square();
                var error = (Interval)second.ScaledLength().High * width.Square() * .125;
                return ((Interval)Math.Max(from.Distance.High, to.Distance.High) + error).High <= room;
            }

            // A continuous knot crease or chart clamp can still use the Lipschitz bound of the residual.
            var speed = (firstA - firstB).ScaledLength().High;
            return (((Interval)from.Distance.High + to.Distance.High + (Interval)speed * width) * .5).High <= room;
        }

        bool ProvesDirection(Interval speed) => increases ? speed.Low > 0 : speed.High < 0;
    }

    private static bool TryReadLiftJet(CurveOnSurface curve, Bounds2d hull, Interval range, int order, out GapCurveJet result)
    {
        result = default;
        if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(curve.ParameterCurve, range, order, out var uv))
            return false;
        var domain = curve.SurfaceDomain;
        if (!TryClampAxis(domain.U, Intersect(uv.Position.X, hull.U), uv.First.X, uv.Second.X, order, out var u, out var du, out var ddu) ||
            !TryClampAxis(domain.V, Intersect(uv.Position.Y, hull.V), uv.First.Y, uv.Second.Y, order, out var v, out var dv, out var ddv) ||
            !SurfaceCertification.TryReadGapSurfaceJet(curve.Surface, u, v, order, out var sheet, useDifferenceNets: true))
            return false;
        var first = order == 0 ? default : sheet.U * du + sheet.V * dv;
        var second = order != 2 ? default : sheet.UU * du.Square() + sheet.UV * (2 * du * dv) +
            sheet.VV * dv.Square() + sheet.U * ddu + sheet.V * ddv;
        result = new(sheet.Position, first, second);
        return first.IsFinite && second.IsFinite;
    }

    private static Bounds2d ReadUvHull(BSplineCurve curve)
    {
        var result = Bounds2d.Empty;
        foreach (var control in curve.ControlPoints)
            result = result.Include(new(control.X, control.Y));
        return result;
    }

    private static Interval Intersect(Interval axis, ParameterInterval bounds) =>
        new(Math.Max(axis.Low, bounds.Min), Math.Min(axis.High, bounds.Max));

    private static bool TryClampAxis(ParameterInterval domain, Interval position, Interval derivative, Interval acceleration,
        int order, out Interval parameter, out Interval rate, out Interval second)
    {
        parameter = new(domain.Clamp(position.Low), domain.Clamp(position.High));
        rate = derivative;
        second = acceleration;
        if (!position.IsFinite)
            return false;
        if (order == 0 || position.Low >= domain.Min && position.High <= domain.Max)
            return true;
        if (position.High <= domain.Min || position.Low >= domain.Max)
        {
            rate = second = default;
            return true;
        }

        rate = derivative.Hull(default);
        return order == 1;
    }

    private static bool IsBoundedContinuous(BSplineCurve curve, ParameterInterval range)
    {
        if (!curve.IsClamped || !(range.Length > 0 && double.IsFinite(range.Length) &&
            curve.DomainStart <= range.Min && range.Max <= curve.DomainEnd) ||
            !PositionIsContinuous(curve.Knots, curve.Degree))
            return false;
        foreach (var weight in curve.Weights)
            if (!(weight > 0))
                return false;
        return true;
    }

    private static bool PositionIsContinuous(ReadOnlySpan<double> knots, int degree)
    {
        var low = knots[degree];
        var high = knots[^(degree + 1)];
        var run = 1;
        for (var i = degree + 1; i < knots.Length - degree - 1; i++)
        {
            run = knots[i] == knots[i - 1] ? run + 1 : 1;
            if (run > degree && low < knots[i] && knots[i] < high)
                return false;
        }
        return true;
    }

    private static Interval Coordinate(RoundedVector3d value, int axis) => axis switch
    {
        0 => value.X,
        1 => value.Y,
        _ => value.Z,
    };

    private readonly record struct SectionLiftRange(double Start, double End)
    {
        internal Interval Rate => ((Interval)End).TightSubtract(Start);

        internal Interval At(double fraction)
        {
            var station = Interval.InterpolateConvex(Start, End, fraction);
            return new(Math.Max(station.Low, Math.Min(Start, End)), Math.Min(station.High, Math.Max(Start, End)));
        }
    }

    private readonly record struct SectionLiftSite(double Fraction, Interval Guide, Interval Retained, RoundedVector3d Head,
        Interval Distance);
}

public sealed partial class CurveOnSurface
{
    internal bool IsPlainSectionLift => !_useStoredUv && !_continueEndSpans && _crossings is null;
}
