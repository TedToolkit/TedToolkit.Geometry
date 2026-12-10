// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the support selection and section ends of blend/blend_corner/section_mitre.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record PreparedUprightWindowRim(BrepFaceId Front, BrepLoopId Hole, BrepFaceId Rear,
        UprightWindowBand First, UprightWindowBand Second, UprightWindowJoin A, UprightWindowJoin B);

    internal sealed record UprightWindowBand(BrepEdgeId Guide, BrepFaceId Wall, BrepEdgeId RearRim,
        ProceduralBlendSurface3d Form, ParameterInterval OriginalU, bool PlaneIsFirst);

    internal sealed record UprightWindowJoin(BrepVertexId SourceCorner, BrepEdgeId Ruling, double RulingParameter,
        Point3d HeldWallPoint, UprightSectionMitre Mitre);

    internal static bool TryPrepareUprightWindowRimMitres(Brep stock, ReadOnlySpan<BrepEdgeRound> picks, double tolerance,
        [NotNullWhen(true)] out PreparedUprightWindowRim? prepared, CancellationToken cancellationToken = default)
    {
        prepared = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (picks.Length != 2 || picks[0].Edge == picks[1].Edge || !(tolerance > 0 && double.IsFinite(tolerance)) ||
            picks[0].Radius != picks[1].Radius || !(picks[0].Radius > 32 * tolerance && double.IsFinite(picks[0].Radius)) ||
            !stock.IsManifoldSolid || stock.GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var radius = picks[0].Radius;
            if (!TryReadWindowGuide(stock, picks[0].Edge, out var a) || !TryReadWindowGuide(stock, picks[1].Edge, out var b) ||
                a.Front.Face != b.Front.Face || a.Front.LoopIndex != 1 || b.Front.LoopIndex != 1 || a.Wall == b.Wall ||
                !BothCorners(a, b))
                return false;
            var front = stock.GetFace(a.Front.Face);
            if (front.Loops.Length != 2 || stock.GetLoop(front.Loops[1]).Edges is not [_, _] ||
                stock.GetFace(a.Wall).Loops is not [var loopA] || stock.GetFace(b.Wall).Loops is not [var loopB] ||
                !stock.TryReadRadialFaceSides(a.Front.Face, a.Wall, out var materialCap, out _, requireMaterial: true) ||
                !stock.TryGetEdgeUseFaceFrame(a.Front, a.Edge.Interval.Midpoint, materialCap, out var capFrame))
                return false;
            var axis = capFrame.Normal.Direction;
            if (!TryReadWindowRuling(stock, a, b, a.Start, axis, radius, tolerance, out var first) ||
                !TryReadWindowRuling(stock, a, b, a.End, axis, radius, tolerance, out var second) ||
                first.Edge == second.Edge ||
                !TryReadWindowRearRim(stock, loopA, a, first.Edge, second.Edge, out var rearA, out var capA) ||
                !TryReadWindowRearRim(stock, loopB, b, first.Edge, second.Edge, out var rearB, out var capB) ||
                capA != capB || capA == a.Front.Face || rearA == rearB ||
                !stock.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !stock.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ||
                !stock.TryBoundEdgeTrimGap(a.Id, tolerance, out _, cancellationToken) ||
                !stock.TryBoundEdgeTrimGap(b.Id, tolerance, out _, cancellationToken))
                return false;

            if (!TryReadWindowDefinition(stock, a, axis, radius, tolerance, out var defA) ||
                !TryReadWindowDefinition(stock, b, axis, radius, tolerance, out var defB))
                return false;

            var tangentAtA = TryReadUprightTangentStation(stock, defA, defB, first, axis, radius, tolerance, out var tangentA);
            var tangentAtB = TryReadUprightTangentStation(stock, defA, defB, second, axis, radius, tolerance, out var tangentB);
            if (tangentAtA != tangentAtB)
                return false;
            WindowEnd endA = default, endB = default;
            var fullA = defA.Definition;
            var fullB = defB.Definition;
            if (!tangentAtA)
            {
                if (!TryReadWindowEnd(defA, defB, first, axis, tolerance, out endA) ||
                    !TryReadWindowEnd(defA, defB, second, axis, tolerance, out endB) || endA.Continue == endB.Continue)
                    return false;
                var extended = endA.Continue ? endA : endB;
                if (!TryContinueWindowBand(defA, extended.A, tolerance, out fullA) ||
                    !TryContinueWindowBand(defB, extended.B, tolerance, out fullB))
                    return false;
            }

            cancellationToken.ThrowIfCancellationRequested();
            if (!fullA.TryCreateSplineForm(tolerance / 8, out var formA) ||
                !fullB.TryCreateSplineForm(tolerance / 8, out var formB))
                return false;
            var bandA = new UprightWindowBand(a.Id, a.Wall, rearA, formA, defA.Definition.Domain.U, defA.PlaneIsFirst);
            var bandB = new UprightWindowBand(b.Id, b.Wall, rearB, formB, defB.Definition.Domain.U, defB.PlaneIsFirst);
            UprightWindowJoin? joinA, joinB;
            if (tangentAtA
                ? !TryBuildUprightTangentJoin(bandA, bandB, first, tangentA, tolerance, cancellationToken, out joinA) ||
                  !TryBuildUprightTangentJoin(bandA, bandB, second, tangentB, tolerance, cancellationToken, out joinB)
                : !TryFitWindowJoin(bandA, bandB, endA, first, tolerance, cancellationToken, out joinA) ||
                  !TryFitWindowJoin(bandA, bandB, endB, second, tolerance, cancellationToken, out joinB))
                return false;

            prepared = new(a.Front.Face, front.Loops[1], capA, bandA, bandB, joinA, joinB);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool BothCorners(WindowGuide a, WindowGuide b) =>
        a.Start == b.Start && a.End == b.End || a.Start == b.End && a.End == b.Start;

    private readonly record struct WindowGuide(BrepEdgeId Id, BrepEdge Edge, BrepEdgeUseReference Front,
        BrepFaceId Wall, BrepVertexId Start, BrepVertexId End);
    private readonly record struct WindowRuling(BrepVertexId Corner, BrepEdgeId Edge, double Parameter, Point3d Point);

    private static bool TryReadWindowGuide(Brep stock, BrepEdgeId id, out WindowGuide guide)
    {
        guide = default;
        if ((uint)id.Index >= (uint)stock.Edges.Length ||
            stock.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face ||
            stock.GetEdge(id) is not { StartVertex: { } start, EndVertex: { } end, CurveLabel: null, MassAttribute: null } edge ||
            start == end || edge.Curve is not BSplineCurve { Degree: >= 3 and <= 6, ControlPoints.Length: <= 64 } curve ||
            !ValidWindowWeights(curve) || !edge.Interval.HasSameBounds(curve.DomainStart, curve.DomainEnd))
            return false;

        var planeA = stock.GetFace(a.Face).Plane is not null;
        var planeB = stock.GetFace(b.Face).Plane is not null;
        if (planeA == planeB)
            return false;
        var (front, wall) = planeA ? (a, b) : (b, a);
        if (stock.GetFace(front.Face) is not { ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null } ||
            stock.GetFace(wall.Face) is not { SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null })
            return false;
        guide = new(id, edge, front, wall.Face, start, end);
        return true;
    }

    private static bool TryReadWindowRuling(Brep stock, WindowGuide a, WindowGuide b, BrepVertexId front,
        Vector3d inward, double radius, double tolerance, out WindowRuling ruling)
    {
        ruling = default;
        var origin = stock.GetVertex(front).Point;
        var found = false;
        foreach (var id in stock.GetFaceEdgeIds(a.Wall))
        {
            var edge = stock.GetEdge(id);
            if (stock.GetRadialEdgeUses(id) is not [var i, var j] ||
                !(i.Face == a.Wall && j.Face == b.Wall || i.Face == b.Wall && j.Face == a.Wall) ||
                edge.StartVertex is not { } start || edge.EndVertex is not { } end || (start == front) == (end == front))
                continue;
            if (found || edge.CurveLabel is not null || edge.MassAttribute is not null ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                    { Degree: 1, ControlPoints.Length: 2 } curve ||
                !ValidWindowWeights(curve) || !curve.Weights.IsEmpty && curve.Weights[0] != curve.Weights[1])
                return false;
            var remote = stock.GetVertex(start == front ? end : start).Point;
            var delta = remote.OffsetFrom(origin);
            if (!(delta.Dot(inward) > radius + 8 * tolerance) || delta.Cross(inward).Length > tolerance / 64)
                return false;
            var intended = origin.Along(inward, radius);
            var hits = BrepCurveGeometry.SolvePoint(edge, intended, new(CurvePointQuery.Intersect, tolerance / 64, SingleResult: true));
            if (hits is not [var hit] || hit.IsRange || !(edge.Interval.Min < hit.Parameters.Min && hit.Parameters.Min < edge.Interval.Max))
                return false;
            var parameter = hit.Parameters.Min;
            var point = edge.Curve.Evaluate(parameter);
            if (point.OffsetFrom(intended).Length > tolerance / 64)
                return false;
            ruling = new(front, id, parameter, point);
            found = true;
        }
        return found;
    }

    private static bool TryReadWindowRearRim(Brep stock, BrepLoopId loop, WindowGuide side, BrepEdgeId first, BrepEdgeId second,
        out BrepEdgeId rim, out BrepFaceId rear)
    {
        rim = default;
        rear = default;
        var boundary = stock.GetLoop(loop);
        if (boundary.TrimCount != 4 || boundary.Edges.Length != 4)
            return false;
        var ids = boundary.Edges.ToArray().Select(use => use.Edge).ToArray();
        if (ids.Distinct().Count() != 4 || !ids.Contains(side.Id) || !ids.Contains(first) || !ids.Contains(second))
            return false;
        rim = ids.Single(id => id != side.Id && id != first && id != second);
        if (stock.GetRadialEdgeUses(rim) is not [var a, var b] || (a.Face == side.Wall) == (b.Face == side.Wall))
            return false;
        rear = a.Face == side.Wall ? b.Face : a.Face;
        return stock.GetFace(rear) is { Plane: not null, Loops.Length: 2 };
    }

    private static bool ValidWindowWeights(BSplineCurve curve)
    {
        foreach (var weight in curve.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        return true;
    }
}
