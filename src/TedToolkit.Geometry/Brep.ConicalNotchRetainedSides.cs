using System.Diagnostics.CodeAnalysis;
using SideEnd = TedToolkit.Geometry.ExactRoundBuilder.ConicalNotchTurnSideEnd;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record ConicalNotchRetainedSide(BrepEdgeId Source, BrepEdge Parent, BrepVertexId Mouth,
        BrepVertexId Remote, bool MouthAtStart, ParameterInterval Interval, BrepTrim ConeTrim, BrepTrim NotchTrim,
        double ConeLift, double NotchLift)
    {
        internal BrepEdge EdgeAt(BrepVertexId station) => (Parent with
        {
            Interval = Interval,
            StartVertex = MouthAtStart ? station : Remote,
            EndVertex = MouthAtStart ? Remote : station,
        }).WithNativeCarrier(Parent.IsNativeBareLine, Parent.NativeLineBasis);
    }

    internal bool TryPrepareConicalNotchRetainedSide(BrepFaceId cap, BrepFaceId cone, BrepFaceId notch,
        SideEnd cut, [NotNullWhen(true)] out ConicalNotchRetainedSide? retained,
        CancellationToken cancellationToken = default)
    {
        retained = null;
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)cap.Index >= (uint)_faces.Length || (uint)cone.Index >= (uint)_faces.Length ||
            (uint)notch.Index >= (uint)_faces.Length || (uint)cut.Edge.Index >= (uint)_edges.Length ||
            GetFace(cap) is not { Plane: not null, Loops.Length: 1 } || cone == notch || cap == cone || cap == notch ||
            GetEdge(cut.Edge) is not { StartVertex: { } start, EndVertex: { } end } parent || start == end ||
            !(parent.Interval.Min < cut.Parameter && cut.Parameter < parent.Interval.Max))
            return false;

        try
        {
            var atStart = IsMouth(start);
            var atEnd = IsMouth(end);
            if (atStart == atEnd || GetVertex(atStart ? start : end).MassAttribute.HasValue ||
                !ExactRoundBuilder.TryProveConicalNotchTurnSideEnd(this, cone, notch, cut.Edge, cut.Point, out var verified) ||
                verified.Parameter != cut.Parameter)
                return false;

            var outward = GetOutwardSeamFaceUses(cut.Edge);
            var uses = GetRadialEdgeUses(cut.Edge);
            if (outward is null || uses is not [var a, var b] ||
                (a.Face, b.Face) != (cone, notch) && (a.Face, b.Face) != (notch, cone))
                return false;
            var coneUse = a.Face == cone ? a : b;
            var notchUse = a.Face == notch ? a : b;
            var mouth = atStart ? start : end;
            var remote = atStart ? end : start;
            if (!HasAdjacentMouthRim(coneUse) || !HasAdjacentMouthRim(notchUse))
                return false;
            var range = atStart ? new ParameterInterval(cut.Parameter, parent.Interval.Max) :
                new(parent.Interval.Min, cut.Parameter);
            var within = Math.Min(Tolerance, parent.Tolerance > 0 ? parent.Tolerance : Tolerance);
            if (!TryReadTrim(coneUse, out var coneTrim, out var coneLift) ||
                !TryReadTrim(notchUse, out var notchTrim, out var notchLift))
                return false;

            retained = new(cut.Edge, parent, mouth, remote, atStart, range, coneTrim, notchTrim, coneLift, notchLift);
            return true;

            bool HasAdjacentMouthRim(BrepEdgeUseReference use)
            {
                var loop = GetLoop(GetFace(use.Face).Loops[use.LoopIndex]);
                var side = loop.GetTrim(use.TrimIndex);
                if (side.Edge != cut.Edge || loop.TrimCount < 2)
                    return false;
                var leavesMouth = atStart != side.IsReversed;
                var adjacent = (use.TrimIndex + (leavesMouth ? loop.TrimCount - 1 : 1)) % loop.TrimCount;
                var rim = loop.GetTrim(adjacent);
                if (rim.Edge is not { } id || !HasWindowRadialPair(id, cap, use.Face))
                    return false;
                var edge = GetEdge(id);
                return (leavesMouth != rim.IsReversed ? edge.EndVertex : edge.StartVertex) == mouth;
            }

            bool TryReadTrim(BrepEdgeUseReference use, out BrepTrim trimmed, out double bound)
            {
                trimmed = default;
                bound = 0;
                var owner = GetFace(use.Face);
                var trim = GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (trim.Edge != cut.Edge || !parent.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    return false;
                var raw = trim.ParameterCurve;
                while (raw is BoundedUvCurve bounded)
                    raw = bounded.Source;
                var form = owner.NurbsForm;
                var domain = owner.ModeledDomain ?? form.ActiveSurfaceBounds;
                if (Fits(raw, out bound))
                {
                    if (!PreservesCut(raw))
                        return false;
                    trimmed = trim with { ParameterCurve = new BoundedUvCurve(raw, range) };
                    return true;
                }

                // A held remote seam endpoint can lie just outside its chart due to roundoff.
                // Keep the new cut endpoint and prove both the UV change and the complete spatial lift.
                if (use.Face != cone || BrepCurveGeometry.ReadExactAffineSpline(raw, range) is not { IsClamped: true } active)
                    return false;
                var points = active.ControlPoints.ToArray();
                var roundoff = CertifiedGeometry.Gamma(16) * Math.Max(1, domain.MaximumMagnitude);
                var remoteControl = atStart ? points.Length - 1 : 0;
                var changed = false;
                for (var i = 0; i < points.Length; i++)
                {
                    var point = points[i];
                    var u = domain.U.Clamp(point.X);
                    var v = domain.V.Clamp(point.Y);
                    if (u == point.X && v == point.Y)
                        continue;
                    if (i != remoteControl || Math.Max(Math.Abs(u - point.X), Math.Abs(v - point.Y)) > roundoff)
                        return false;
                    points[i] = new(u, v, point.Z);
                    changed = true;
                }
                if (!changed)
                    return false;
                var canonical = BSplineCurve.FromControlNet(active.Degree, points, active.Knots, active.Weights);
                var remoteVertex = GetVertex(remote);
                var remoteParameter = atStart ? range.Max : range.Min;
                var remoteSide = atStart ? SplineKnotSide.Left : SplineKnotSide.Right;
                if (!CurveGapQueries.TryProveSplineCorrespondence(active, canonical, range, roundoff, cancellationToken, out var uvGap) ||
                    uvGap > roundoff || !Fits(canonical, out bound) || !PreservesCut(canonical) ||
                    !FitsVertex(canonical, remoteVertex.Point, remoteParameter, remoteSide, remoteVertex.Tolerance / 2))
                    return false;
                trimmed = trim with { ParameterCurve = canonical };
                return true;

                bool Fits(ICurve3d uv, out double lift) =>
                    CurveGapQueries.TryBoundLiftGapInDomain(parent.Curve, uv, form, domain, range, within,
                        cancellationToken, out lift, allowPolynomialTaylor: true) && lift <= within;

                bool PreservesCut(ICurve3d uv) => FitsVertex(uv, cut.Point, cut.Parameter,
                    atStart ? SplineKnotSide.Right : SplineKnotSide.Left, within / 2);

                bool FitsVertex(ICurve3d uv, Point3d vertex, double parameter, SplineKnotSide side, double room)
                {
                    var point = new BSplineCurve(1, [vertex, vertex], [range.Min, range.Min, range.Max, range.Max]);
                    return point.TryBoundLiftGapAt(uv, owner.Surface, parameter, out var gap, side) && gap.Max <= room;
                }
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        bool IsMouth(BrepVertexId vertex)
        {
            var capUses = GetFaceEdgeIds(cap).Where(id => GetEdge(id) is var edge &&
                (edge.StartVertex == vertex || edge.EndVertex == vertex)).ToArray();
            return capUses.Length == 2 && capUses.Any(id => HasWindowRadialPair(id, cap, cone)) &&
                capUses.Any(id => HasWindowRadialPair(id, cap, notch));
        }
    }
}
