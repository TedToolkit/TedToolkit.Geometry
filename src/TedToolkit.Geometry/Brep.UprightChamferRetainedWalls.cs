// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Prepares the unchanged wall support and shortened mouth rulings for the two section mitres in #19691.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record ChamferRetainedWallUse(BrepEdgeUseReference Source, BrepTrim Trim, Point2d Contact, double LiftBound);

    internal sealed record ChamferRetainedMouth(BrepEdgeId Ruling, BrepVertexId Mouth, BrepVertexId Remote,
        BrepVertex Vertex, BrepEdge Edge, double Parameter, ChamferRetainedWallUse Exterior, ChamferRetainedWallUse Notch);

    internal sealed record ChamferRetainedWalls(Brep Stock, PreparedChamferNotchGuide Guide, BrepFaceId Exterior,
        BrepLoopId ExteriorLoop, BrepLoopId NotchLoop, ChamferRetainedMouth First, ChamferRetainedMouth Last);

    internal sealed record ChamferWallRail(BrepEdgeId Id, BrepEdge Edge, BSplineCurve2d Parameters);

    internal sealed record ChamferRetainedWallLoops(BrepLoop Exterior, BrepLoop Notch);

    // No changed B-rep is published here. The cap and both chamfer faces must
    // supply their own certified rails before the resulting boundary can close.
    internal bool TryPrepareChamferRetainedWalls(PreparedChamferNotchGuide guide, double setback, double tolerance,
        [NotNullWhen(true)] out ChamferRetainedWalls? walls, CancellationToken cancellationToken = default)
    {
        walls = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!ReferenceEquals(guide.Body, this) || !(setback > 32 * tolerance && tolerance > 0 && double.IsFinite(setback)) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) || guide.FirstMouth == guide.LastMouth ||
            guide.Exterior == guide.Notch)
            return false;

        try
        {
            var cap = GetFace(guide.Cap);
            var exteriorGuide = GetEdge(guide.Exterior);
            var notchGuide = GetEdge(guide.Notch);
            if (cap.Plane is not { } plane || cap.Loops is not [var capLoop] || GetLoop(capLoop).TrimCount != 2 ||
                exteriorGuide.StartVertex != guide.FirstMouth || exteriorGuide.EndVertex != guide.LastMouth ||
                notchGuide.StartVertex != guide.FirstMouth || notchGuide.EndVertex != guide.LastMouth ||
                !TryReadChamferNotchOwners(guide.Exterior, guide.Cap, out var capExterior, out var exteriorUse) ||
                !TryReadChamferNotchOwners(guide.Notch, guide.Cap, out var capNotch, out var notchUse) ||
                capExterior.LoopIndex != 0 || capNotch.LoopIndex != 0 || capExterior.TrimIndex == capNotch.TrimIndex ||
                exteriorUse.Face == notchUse.Face || notchUse.Face != guide.Wall ||
                exteriorUse.LoopIndex != 0 || notchUse.LoopIndex != 0 ||
                GetFace(exteriorUse.Face) is not { Loops: [var exteriorLoop], Plane: null, ProceduralBlend: null,
                    NurbsForm: { DegreeV: 1 } } ||
                GetFace(guide.Wall) is not { Loops: [var notchLoop], Plane: null, ProceduralBlend: null,
                    NurbsForm: { DegreeV: 1 } } ||
                !TryReadRadialFaceSides(guide.Cap, exteriorUse.Face, out _, out _, requireMaterial: true))
                return false;

            // The setback plane is measured inward from the cap's outward boundary use.
            var outwardCap = ReadOutwardFaceUse(guide.Cap);
            if (!TryGetEdgeUseFaceFrame(capExterior, exteriorGuide.Interval.Midpoint, outwardCap, out var capFrame))
                return false;
            var axis = capFrame.Normal.Direction;
            if (!TryReadMouth(guide.FirstMouth, exteriorUse.Face, axis, plane.Origin, out var first) ||
                !TryReadMouth(guide.LastMouth, exteriorUse.Face, axis, plane.Origin, out var last) ||
                first.Ruling == last.Ruling || first.Remote == last.Remote ||
                !HasRetainedChamferGuideAdjacency(exteriorUse.Face, guide.Exterior, first.Exterior.Source, last.Exterior.Source) ||
                !HasRetainedChamferGuideAdjacency(guide.Wall, guide.Notch, first.Notch.Source, last.Notch.Source))
                return false;

            walls = new(this, guide, exteriorUse.Face, exteriorLoop, notchLoop, first, last);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        bool TryReadMouth(BrepVertexId mouth, BrepFaceId exterior, Vector3d axis, Point3d capOrigin,
            [NotNullWhen(true)] out ChamferRetainedMouth? section)
        {
            section = null;
            var vertex = GetVertex(mouth);
            if (vertex.MassAttribute.HasValue ||
                _loops.Any(loop => Enumerable.Range(0, loop.TrimCount).Any(i => loop.GetTrim(i).SingularVertex == mouth)))
                return false;
            BrepEdgeId? selected = null;
            var incident = 0;
            for (var i = 0; i < _edges.Length; i++)
            {
                var edge = _edges[i];
                if (edge.StartVertex != mouth && edge.EndVertex != mouth)
                    continue;
                incident++;
                var id = new BrepEdgeId(i);
                if (id == guide.Exterior || id == guide.Notch)
                    continue;
                if (selected is not null)
                    return false;
                selected = id;
            }
            if (incident != 3 || selected is not { } ruling || !TryReadChamferNotchOwners(ruling, exterior, out var outer, out var inner) ||
                inner.Face != guide.Wall || outer.LoopIndex != 0 || inner.LoopIndex != 0)
                return false;

            var source = GetEdge(ruling);
            var fromMouth = source.StartVertex == mouth;
            if (source.StartVertex is not { } start || source.EndVertex is not { } end || start == end ||
                source.CurveLabel is not null || source.MassAttribute.HasValue ||
                source.Curve is not BSplineCurve form)
                return false;

            var remoteId = fromMouth ? end : start;
            var mouthParameter = fromMouth ? source.Interval.Min : source.Interval.Max;
            var remoteParameter = fromMouth ? source.Interval.Max : source.Interval.Min;
            var mouthPoint = source.Curve.Evaluate(mouthParameter, fromMouth ? SplineKnotSide.Right : SplineKnotSide.Left);
            var remotePoint = source.Curve.Evaluate(remoteParameter, fromMouth ? SplineKnotSide.Left : SplineKnotSide.Right);
            var budget = ReadWindowStockZone(tolerance, source.Tolerance, GetFace(exterior).Tolerance, GetFace(guide.Wall).Tolerance);
            if (!CurveGapQueries.TryBoundPointDistance(mouthPoint, vertex.Point, out var topGap) || topGap > budget / 64 ||
                !CurveGapQueries.TryBoundPointDistance(remotePoint, GetVertex(remoteId).Point, out var bottomGap) || bottomGap > budget / 64 ||
                !TryReadChamferRetainedAxialRoot(form, source.Interval, fromMouth, capOrigin, axis, setback,
                    budget, cancellationToken, out var parameter, out var point))
                return false;
            var retained = new ParameterInterval(remoteParameter, parameter);
            var shortened = (source with { Interval = retained }).WithNativeCarrier(source.IsNativeBareLine, source.NativeLineBasis);
            if (!TryClipUse(outer, ruling, source, retained, parameter, budget, out var a) ||
                !TryClipUse(inner, ruling, source, retained, parameter, budget, out var b))
                return false;
            section = new(ruling, mouth, remoteId, vertex with { Point = point }, shortened, parameter, a, b);
            return true;
        }

        bool TryClipUse(BrepEdgeUseReference use, BrepEdgeId ruling, BrepEdge edge, ParameterInterval range,
            double cut, double budget, [NotNullWhen(true)] out ChamferRetainedWallUse? result)
        {
            result = null;
            cancellationToken.ThrowIfCancellationRequested();
            var face = GetFace(use.Face);
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.Edge != ruling || trim.ParameterCurve.DomainStart > edge.Interval.Min ||
                trim.ParameterCurve.DomainEnd < edge.Interval.Max)
                return false;
            var basis = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
            if (!TryReadChamferWallUv(basis, range, out var witness) || witness.Degree < 1 ||
                !HasChamferWallPositiveWeights(witness))
                return false;
            var pcurve = new BoundedUvCurve(basis, range);
            var contact = pcurve.Evaluate(cut, cut == range.Min ? SplineKnotSide.Right : SplineKnotSide.Left);
            var domain = face.ModeledDomain ?? face.NurbsForm.ActiveSurfaceBounds;
            var certifiedRoom = budget / 4;
            if (!CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, basis, face.NurbsForm, domain, range,
                    certifiedRoom, cancellationToken, out var gap, allowPolynomialTaylor: true, usePolynomialPieces: true) ||
                !(gap <= certifiedRoom) || !domain.Contains(contact))
                return false;
            result = new(use, trim with { ParameterCurve = pcurve }, contact, gap);
            return true;
        }
    }

    // Replaces only the wall-top occurrences once the caller supplies the
    // actual certified rails. The two clipped rulings keep their old slots.
    internal bool TryReadChamferRetainedWallLoops(ChamferRetainedWalls stock, ChamferWallRail exterior,
        ChamferWallRail notch, double tolerance, [NotNullWhen(true)] out ChamferRetainedWallLoops? loops,
        CancellationToken cancellationToken = default)
    {
        loops = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!ReferenceEquals(stock.Stock, this) || !(tolerance > 0 && double.IsFinite(tolerance)) ||
            exterior.Id == notch.Id || exterior.Id.Index < Edges.Length || notch.Id.Index < Edges.Length)
            return false;
        try
        {
            if (!ReadLoop(stock.Exterior, stock.ExteriorLoop, stock.Guide.Exterior, exterior, stock.First.Exterior,
                    stock.Last.Exterior, out var outer) ||
                !ReadLoop(stock.Guide.Wall, stock.NotchLoop, stock.Guide.Notch, notch, stock.First.Notch, stock.Last.Notch, out var inner))
                return false;
            loops = new(outer, inner);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        bool ReadLoop(BrepFaceId owner, BrepLoopId loopId, BrepEdgeId guideId, ChamferWallRail rail,
            ChamferRetainedWallUse first, ChamferRetainedWallUse last, [NotNullWhen(true)] out BrepLoop? edited)
        {
            edited = null;
            var face = GetFace(owner);
            var domain = face.ModeledDomain ?? face.NurbsForm.ActiveSurfaceBounds;
            var precision = FaceUvRegion.ReadResolution(domain);
            var loop = GetLoop(loopId);
            var edge = rail.Edge;
            var range = edge.Interval;
            var forwards = edge.StartVertex == stock.First.Mouth && edge.EndVertex == stock.Last.Mouth;
            var backwards = edge.StartVertex == stock.Last.Mouth && edge.EndVertex == stock.First.Mouth;
            if (forwards == backwards || !(range.Length > 0) || !range.IsBounded ||
                !range.HasSameBounds(rail.Parameters.DomainStart, rail.Parameters.DomainEnd) ||
                !Meets(edge.Curve.Evaluate(range.Min), (forwards ? stock.First : stock.Last).Vertex.Point) ||
                !Meets(edge.Curve.Evaluate(range.Max, SplineKnotSide.Left), (forwards ? stock.Last : stock.First).Vertex.Point))
                return false;

            var low = rail.Parameters.Evaluate(range.Min);
            var high = rail.Parameters.Evaluate(range.Max, SplineKnotSide.Left);
            if (!CloseUv(low, forwards ? first.Contact : last.Contact) || !CloseUv(high, forwards ? last.Contact : first.Contact) ||
                low.X == high.X || low.Y != high.Y)
                return false;
            var increasing = high.X > low.X;
            var previous = rail.Parameters.ControlPoints[0].X;
            foreach (var control in rail.Parameters.ControlPoints)
            {
                if (control.Y != low.Y || !domain.Contains(control) ||
                    (increasing ? control.X < previous : control.X > previous))
                    return false;
                previous = control.X;
            }

            var certifiedRoom = ReadWindowStockZone(tolerance, edge.Tolerance, face.Tolerance) / 4;
            if (!CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, rail.Parameters, face.NurbsForm, domain, range,
                    certifiedRoom, cancellationToken, out var railGap, allowPolynomialTaylor: true, usePolynomialPieces: true) ||
                !(railGap <= certifiedRoom))
                return false;

            var trims = new BrepTrim[loop.TrimCount];
            for (var i = 0; i < trims.Length; i++)
                trims[i] = loop.GetTrim(i);
            var guideSlot = Array.FindIndex(trims, trim => trim.Edge == guideId);
            if (guideSlot < 0 || trims.Count(trim => trim.Edge == guideId) != 1)
                return false;
            var guideTrim = trims[guideSlot];
            var guide = GetEdge(guideId);
            if (!TryReadChamferWallUv(guideTrim.ParameterCurve, guide.Interval, out var previousGuide) ||
                !HasChamferWallPositiveWeights(previousGuide))
                return false;
            var discardedAbove = previousGuide.ControlPoints[0].Y > low.Y;
            foreach (var control in previousGuide.ControlPoints)
            {
                var height = discardedAbove ? (RoundedInterval)control.Y - low.Y : (RoundedInterval)low.Y - control.Y;
                if (!(height.Low > precision))
                    return false;
            }

            for (var i = 0; i < trims.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (i == guideSlot)
                    continue;
                var a = i == first.Source.TrimIndex;
                var b = i == last.Source.TrimIndex;
                if (a || b)
                {
                    var use = a ? first : last;
                    var mouth = a ? stock.First : stock.Last;
                    if (!TryReadChamferWallUv(use.Trim.ParameterCurve, mouth.Edge.Interval, out var side) ||
                        !ClearsRail(side, atMouth: true, mouth.Parameter == mouth.Edge.Interval.Min))
                        return false;
                    trims[i] = use.Trim;
                }
                else if (trims[i].Edge is not { } lower || !TryReadChamferWallUv(trims[i].ParameterCurve, GetEdge(lower).Interval, out var uv) ||
                    !ClearsRail(uv, atMouth: false, atStart: false))
                    return false;
            }

            // Preserve the original traversal even when a new rail's own
            // clock runs opposite to the replaced guide's clock.
            var directedStart = guideTrim.IsReversed ? guide.EndVertex : guide.StartVertex;
            trims[guideSlot] = guideTrim with { Edge = rail.Id, IsReversed = edge.EndVertex == directedStart, ParameterCurve = rail.Parameters };
            edited = new(trims, loop.Vertex);
            return true;

            bool Meets(Point3d actual, Point3d expected) =>
                CurveGapQueries.TryBoundPointDistance(actual, expected, out var gap) && gap <= tolerance / 8;

            bool CloseUv(Point2d actual, Point2d expected) =>
                Math.Abs(actual.X - expected.X) <= precision / 8 && Math.Abs(actual.Y - expected.Y) <= precision / 8;

            bool ClearsRail(BSplineCurve curve, bool atMouth, bool atStart)
            {
                if (!HasChamferWallPositiveWeights(curve) || atMouth && !IsClampedChamferRuling(curve))
                    return false;
                for (var i = 0; i < curve.ControlPoints.Length; i++)
                {
                    var point = curve.ControlPoints[i];
                    if (atMouth && i == (atStart ? 0 : curve.ControlPoints.Length - 1))
                    {
                        if (Math.Abs(point.Y - low.Y) > precision / 8 ||
                            (discardedAbove ? point.Y > low.Y : point.Y < low.Y))
                            return false;
                        continue;
                    }
                    var clearance = discardedAbove ? (RoundedInterval)low.Y - point.Y : (RoundedInterval)point.Y - low.Y;
                    if (!(clearance.Low > precision))
                        return false;
                }
                return true;
            }
        }
    }

    private bool HasRetainedChamferGuideAdjacency(BrepFaceId face, BrepEdgeId guide, BrepEdgeUseReference first,
        BrepEdgeUseReference last)
    {
        var loop = GetLoop(GetFace(face).Loops[0]);
        var count = loop.TrimCount;
        for (var i = 0; i < count; i++)
        {
            if (loop.GetTrim(i).Edge != guide)
                continue;
            var previous = (i + count - 1) % count;
            var next = (i + 1) % count;
            return first.TrimIndex == previous && last.TrimIndex == next || last.TrimIndex == previous && first.TrimIndex == next;
        }
        return false;
    }

    // The source remains the rational ruling and keeps its own parameter:
    // the axial projection need not be affine in the stored clock.
    internal static bool TryReadChamferRetainedAxialRoot(BSplineCurve source, ParameterInterval clock, bool mouthAtStart,
        Point3d capOrigin, Vector3d axis, double setback, double tolerance, CancellationToken cancellationToken,
        out double parameter, out Point3d point)
    {
        parameter = default;
        point = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && setback > tolerance && double.IsFinite(setback)) || !capOrigin.IsFinite ||
            !axis.TryNormalizeDirection(out var normal) || !clock.IsBounded || !(clock.Length > 0) ||
            !clock.HasSameBounds(source.DomainStart, source.DomainEnd) ||
            source.ControlPoints.Length != source.Degree + 1 || !IsClampedChamferRuling(source) ||
            !HasChamferWallPositiveWeights(source))
            return false;

        var controls = source.ControlPoints;
        var direction = new RoundedVector3d(normal);
        var remote = new RoundedVector3d(controls[mouthAtStart ? controls.Length - 1 : 0]);
        var top = new RoundedVector3d(controls[mouthAtStart ? 0 : controls.Length - 1]);
        var origin = new RoundedVector3d(capOrigin);
        var above = (top - origin).Dot(direction);
        var below = (remote - origin).Dot(direction) + setback;
        var lateralRoom = tolerance / 64;
        if (!(above.Magnitude <= lateralRoom && (above + setback).Low > 0 && below.High < -8 * tolerance))
            return false;

        var sign = mouthAtStart ? -1 : 1;
        var previous = new RoundedVector3d(controls[0]);
        foreach (var control in controls)
        {
            var current = new RoundedVector3d(control);
            if (!((current - remote).Cross(direction).ScaledLength().High <= lateralRoom))
                return false;
        }
        for (var i = 1; i < controls.Length; i++)
        {
            var current = new RoundedVector3d(controls[i]);
            if (!((current - previous).Dot(direction).TightMultiply(sign).Low > 0))
                return false;
            previous = current;
        }
        // Positive weights and strictly ordered scalar Bezier controls give
        // a strictly monotone rational height. The endpoint signs prove a
        // unique cut on the original curve.
        var plane = new Plane3d(capOrigin.Along(normal, -setback), normal);
        if (source.IntersectPlane(plane, clock) is not [var hit] || hit.IsRange ||
            !(clock.Min < hit.Parameters.Min && hit.Parameters.Min < clock.Max))
            return false;
        var candidate = source.Evaluate(hit.Parameters.Min, hit.Side);
        var residual = (new RoundedVector3d(candidate) - origin).Dot(direction) + setback;
        if (!candidate.IsFinite || !(residual.Magnitude <= lateralRoom))
            return false;
        parameter = hit.Parameters.Min;
        point = candidate;
        return true;
    }

    private static bool IsClampedChamferRuling(BSplineCurve curve)
    {
        if (curve.Degree < 1)
            return false;
        for (var i = 0; i <= curve.Degree; i++)
            if (curve.Knots[i] != curve.DomainStart || curve.Knots[curve.Knots.Length - i - 1] != curve.DomainEnd)
                return false;
        return true;
    }

    private static bool HasChamferWallPositiveWeights(BSplineCurve curve)
    {
        foreach (var weight in curve.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        return true;
    }
    private static bool TryReadChamferWallUv(ICurve3d source, ParameterInterval range,
        [NotNullWhen(true)] out BSplineCurve? spline)
    {
        spline = BrepCurveGeometry.ReadExactAffineSpline(source, range);
        return spline is not null && range.HasSameBounds(spline.DomainStart, spline.DomainEnd);
    }
}