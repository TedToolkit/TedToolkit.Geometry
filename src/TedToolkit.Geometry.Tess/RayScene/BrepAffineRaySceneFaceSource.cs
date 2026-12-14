// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts native plane preparation and one-span trim qualification in solidcore-tess/src/ray/face.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

internal sealed partial class BrepAffineRaySceneFaceSource : IBrepRaySceneFaceSource
{
    private const int MaximumTrimEdges = 4096;
    private const int MaximumTrimDepth = 24;

    public BrepRayFaceStatus ReadBounds(BrepRecord record, BrepFaceId face, ref ulong work, out BrepRaySceneBounds bounds)
    {
        bounds = default;
        var status = ReadChart(record, face, ref work, out var chart);
        if (status == BrepRayFaceStatus.Refused)
            return ReadTensorBounds(record, face, ref work, out bounds);
        if (status != BrepRayFaceStatus.Qualified)
            return status;
        var (a, b, c, d) = chart.Corners();
        var hull = a.Hull(b).Hull(c).Hull(d);
        bounds = new(hull.X.Scene, hull.Y.Scene, hull.Z.Scene);
        return bounds.IsFiniteOrdered ? BrepRayFaceStatus.Qualified : BrepRayFaceStatus.Refused;
    }

    public BrepRayFaceStatus Prepare(BrepRecord record, BrepFaceId face, ref ulong work, out IBrepPreparedRaySceneFace? prepared)
    {
        prepared = null;
        var status = ReadChart(record, face, ref work, out var chart);
        if (status != BrepRayFaceStatus.Qualified)
            return status;
        var entry = record.Faces[face.Index];
        if (entry.Loops.IsDefaultOrEmpty || entry.Loops.Length > MaximumTrimEdges || record.Loops.IsDefault ||
            record.Edges.IsDefault || record.Vertices.IsDefault)
            return BrepRayFaceStatus.Refused;

        try
        {
            var pieces = new List<TrimPiece>();
            var joins = new List<EnclosedPoint>();
            var count = 0;
            foreach (var id in entry.Loops)
            {
                if ((uint)id >= (uint)record.Loops.Length || record.Loops[id] is not { Vertex: null } loop ||
                    loop.Trims.IsDefaultOrEmpty || loop.Trims.Length > MaximumTrimEdges - count)
                    return BrepRayFaceStatus.Refused;
                count += loop.Trims.Length;
                TrimEnd? first = null;
                TrimEnd? previous = null;
                foreach (var trim in loop.Trims)
                {
                    status = ReadTrim(record, trim, ref work, out var start, out var end);
                    if (status != BrepRayFaceStatus.Qualified)
                        return status;
                    if (previous is { } tail)
                    {
                        status = Join(record, chart, tail, start, pieces, joins, ref work);
                        if (status != BrepRayFaceStatus.Qualified)
                            return status;
                    }
                    first ??= start;
                    previous = end;
                    pieces.Add(new(start.Uv, end.Uv));
                }
                if (previous is not { } final || first is not { } initial)
                    return BrepRayFaceStatus.Refused;
                status = Join(record, chart, final, initial, pieces, joins, ref work);
                if (status != BrepRayFaceStatus.Qualified)
                    return status;
            }

            prepared = new PreparedFace(chart, pieces.ToArray(), joins.ToArray());
            return BrepRayFaceStatus.Qualified;
        }
        catch (OutOfMemoryException)
        {
            return BrepRayFaceStatus.Allocation;
        }
    }

    private static BrepRayFaceStatus ReadChart(BrepRecord record, BrepFaceId id, ref ulong work, out PlaneChart chart)
    {
        chart = default;
        if (record.Faces.IsDefault || (uint)id.Index >= (uint)record.Faces.Length ||
            record.Faces[id.Index] is not { Plane: { } plane, Surface: null, ModeledDomain: { } domain, ProceduralBlend: null } ||
            !double.IsFinite(domain.UStart) || !double.IsFinite(domain.UEnd) || !(domain.UStart < domain.UEnd) ||
            !double.IsFinite(domain.VStart) || !double.IsFinite(domain.VEnd) || !(domain.VStart < domain.VEnd))
            return BrepRayFaceStatus.Refused;

        switch (plane)
        {
            case PlaneSurfaceRecord axes:
                chart = new(EnclosedPoint.At(axes.Origin), EnclosedPoint.At(axes.AxisU), EnclosedPoint.At(axes.AxisV), domain);
                break;
            case PlaneThroughPointsRecord points:
                var origin = EnclosedPoint.At(points.Origin);
                chart = new(origin, EnclosedPoint.At(points.PointU) - origin, EnclosedPoint.At(points.PointV) - origin, domain);
                break;
            default:
                return BrepRayFaceStatus.Refused;
        }

        if (!chart.Origin.IsFinite || !chart.UAxis.IsFinite || !chart.VAxis.IsFinite)
            return BrepRayFaceStatus.Refused;
        return BrepRaySceneWork.TrySpend(ref work, 64) ? BrepRayFaceStatus.Qualified : BrepRayFaceStatus.WorkExhausted;
    }

    private static BrepRayFaceStatus ReadTrim(BrepRecord record, TrimRecord trim, ref ulong work, out TrimEnd start, out TrimEnd end)
    {
        start = default;
        end = default;
        if (!BrepRaySceneWork.TrySpend(ref work, 1))
            return BrepRayFaceStatus.WorkExhausted;
        if (trim is not { Edge: { } index, SingularVertex: null } || (uint)index >= (uint)record.Edges.Length ||
            record.Edges[index] is not { StartVertex: { } first, EndVertex: { } last } edge ||
            (uint)first >= (uint)record.Vertices.Length || (uint)last >= (uint)record.Vertices.Length ||
            !double.IsFinite(edge.Start) || !double.IsFinite(edge.End) || !(edge.Start < edge.End))
            return BrepRayFaceStatus.Refused;

        // Native walks the spatial edge's intrinsic interval. Only a complete
        // polynomial degree-one span is supported here, so no knot insertion is needed.
        if (!TryReadLinearTrim(trim.ParameterCurve, out var p, out var q, out var knots))
            return BrepRayFaceStatus.Refused;
        var (low, low2, high, high2) = knots;
        if (!BrepRaySceneWork.TrySpend(ref work, 4))
            return BrepRayFaceStatus.WorkExhausted;
        if (!double.IsFinite(low) || !double.IsFinite(high) || !(low < high) || low != low2 || high != high2)
            return BrepRayFaceStatus.Refused;
        var clampedStart = Math.Clamp(edge.Start, low, high);
        var clampedEnd = Math.Clamp(edge.End, low, high);
        if (!BrepRaySceneWork.TrySpend(ref work, 8))
            return BrepRayFaceStatus.WorkExhausted;
        if (!p.IsFinite || !q.IsFinite || clampedStart != low || clampedEnd != high ||
            trim.ParameterInterval is { } interval && (interval.Start != low || interval.End != high))
            return BrepRayFaceStatus.Refused;

        // Axis::spans scans the four knots twice and copies its two retained controls.
        if (!BrepRaySceneWork.TrySpend(ref work, 4) || !BrepRaySceneWork.TrySpend(ref work, 4) ||
            !BrepRaySceneWork.TrySpend(ref work, 2))
            return BrepRayFaceStatus.WorkExhausted;
        var startUse = new TrimEnd(first, p, edge.Tolerance);
        var endUse = new TrimEnd(last, q, edge.Tolerance);
        (start, end) = trim.IsReversed ? (endUse, startUse) : (startUse, endUse);
        return BrepRayFaceStatus.Qualified;
    }

    private static bool TryReadLinearTrim(CurveRecord curve, out UvPoint start, out UvPoint end,
        out (double Low, double LowRepeat, double High, double HighRepeat) knots)
    {
        start = default;
        end = default;
        knots = default;
        switch (curve)
        {
            case SplineCurve2dRecord { Degree: 1 } uv when
                uv.Controls.AsSpan() is [var first, var last] && uv.Knots.AsSpan() is [var low, var low2, var high, var high2]:
                start = UvPoint.At(first);
                end = UvPoint.At(last);
                knots = (low, low2, high, high2);
                return true;
            case SplineCurveRecord { Degree: 1, Weights.IsDefaultOrEmpty: true } spatial when
                spatial.Controls.AsSpan() is [{ Z: 0 } a, { Z: 0 } b] &&
                spatial.Knots.AsSpan() is [var min, var min2, var max, var max2]:
                start = UvPoint.At(new(a.X, a.Y));
                end = UvPoint.At(new(b.X, b.Y));
                knots = (min, min2, max, max2);
                return true;
            case SegmentRecord { Start: { Z: 0 } lineStart, End: { Z: 0 } lineEnd }:
                start = UvPoint.At(new(lineStart.X, lineStart.Y));
                end = UvPoint.At(new(lineEnd.X, lineEnd.Y));
                knots = (0, 0, 1, 1);
                return true;
            default:
                return false;
        }
    }

    private static BrepRayFaceStatus Join(BrepRecord record, PlaneChart chart, TrimEnd end, TrimEnd start,
        List<TrimPiece> pieces, List<EnclosedPoint> joins, ref ulong work)
    {
        if (end.Vertex != start.Vertex)
            return BrepRayFaceStatus.Refused;
        if (end.Uv == start.Uv)
            return BrepRayFaceStatus.Qualified;
        if (!BrepRaySceneWork.TrySpend(ref work, 96))
            return BrepRayFaceStatus.WorkExhausted;
        if (record.Vertices[end.Vertex] is not { } vertex ||
            !(vertex.Tolerance >= 0 && end.Zone >= 0 && start.Zone >= 0))
            return BrepRayFaceStatus.Refused;

        var center = EnclosedPoint.At(vertex.Point);
        // SolidCoreGeometryReader stores half of each input tolerance. Restoring
        // the original full band is exact for the finite prepared geometry.
        var vertexBand = I.Point(vertex.Tolerance * 2);
        var edgeBand = I.Point(Math.Max(end.Zone, start.Zone) * 2);
        var radius = vertexBand + edgeBand.Scale(2);
        var squared = radius * radius;
        if (!center.IsFinite || !radius.IsFinite || radius.Low < 0 || !squared.IsFinite ||
            !FitsBall(end.Uv) || !FitsBall(start.Uv))
            return BrepRayFaceStatus.Refused;

        var extent = new I(-radius.High, radius.High);
        var band = center + new EnclosedPoint(extent, extent, extent);
        if (!band.IsFinite)
            return BrepRayFaceStatus.Refused;
        pieces.Add(new(end.Uv, start.Uv));
        joins.Add(band);
        return BrepRayFaceStatus.Qualified;

        bool FitsBall(UvPoint uv)
        {
            var delta = chart.At(uv) - center;
            var distance = delta.X * delta.X + delta.Y * delta.Y + delta.Z * delta.Z;
            return distance.IsFinite && distance.High <= squared.Low;
        }
    }

    private sealed class PreparedFace(PlaneChart chart, TrimPiece[] pieces, EnclosedPoint[] joins) : IBrepPreparedRaySceneFace
    {
        public BrepRayFaceStatus Prove(Point3d origin, Vector3d direction, BrepRaySceneInterval depth, ref ulong work,
            out BrepRayFaceProof proof)
        {
            proof = default;
            if (!origin.IsFinite || !direction.IsFinite || direction == default ||
                !depth.IsFiniteOrdered || depth.Lower < 0 || !(depth.Lower < depth.Upper))
                return BrepRayFaceStatus.InvalidRay;
            if (!BrepRaySceneWork.TrySpend(ref work, 4))
                return BrepRayFaceStatus.WorkExhausted;

            try
            {
                var tile = PlaneTile.Prove(chart, origin, direction, new(depth.Lower, depth.Upper), ref work);
                if (tile.Outcome == BrepRayFaceOutcome.Miss)
                    proof = new(BrepRayFaceOutcome.Miss);
                else if (tile.Outcome == BrepRayFaceOutcome.Unique &&
                    Material(chart.ToRaw(tile.Uv), origin, direction, tile.Depth, ref work) is { } material)
                    proof = material ? new(BrepRayFaceOutcome.Unique, tile.Depth.Scene) : new(BrepRayFaceOutcome.Miss);
                return BrepRayFaceStatus.Qualified;
            }
            catch (WorkStopped)
            {
                return BrepRayFaceStatus.WorkExhausted;
            }
        }

        private bool? Material(UvPoint uv, Point3d origin, Vector3d direction, I depth, ref ulong work)
        {
            RequireWork(ref work, (ulong)joins.Length * 3);
            var hit = EnclosedPoint.At(origin) +
                new EnclosedPoint(depth.Scale(direction.X), depth.Scale(direction.Y), depth.Scale(direction.Z));
            if (!uv.IsFinite || !hit.IsFinite || joins.Any(band => band.Overlaps(hit)))
                return null;
            var at = new Point2d(uv.U.ClampedMidpoint, uv.V.ClampedMidpoint);
            for (var axis = 0; axis < 2; axis++)
            {
                var parity = false;
                var decided = true;
                foreach (var piece in pieces)
                {
                    if (piece.Parity(uv, at, axis, MaximumTrimDepth, ref work) is not { } crossing)
                    {
                        decided = false;
                        break;
                    }
                    parity ^= crossing;
                }
                if (decided)
                    return parity;
            }
            return null;
        }
    }

    private readonly record struct PlaneChart(EnclosedPoint Origin, EnclosedPoint UAxis, EnclosedPoint VAxis, FaceDomainRecord Domain)
    {
        internal EnclosedPoint At(UvPoint uv) => Origin + UAxis.Multiply(uv.U) + VAxis.Multiply(uv.V);

        private EnclosedPoint Corner(double u, double v) => Origin + UAxis.Scale(u) + VAxis.Scale(v);

        internal (EnclosedPoint A, EnclosedPoint B, EnclosedPoint C, EnclosedPoint D) Corners() =>
            (Corner(Domain.UStart, Domain.VStart), Corner(Domain.UEnd, Domain.VStart),
             Corner(Domain.UStart, Domain.VEnd), Corner(Domain.UEnd, Domain.VEnd));

        internal UvPoint ToRaw(UvPoint unit) =>
            new(I.Point(Domain.UStart) + (I.Point(Domain.UEnd) - I.Point(Domain.UStart)) * unit.U,
                I.Point(Domain.VStart) + (I.Point(Domain.VEnd) - I.Point(Domain.VStart)) * unit.V);
    }

    private readonly record struct TrimEnd(int Vertex, UvPoint Uv, double Zone);
    private readonly record struct TrimPiece(UvPoint Start, UvPoint End)
    {
        internal bool? Parity(UvPoint query, Point2d at, int axis, int levels, ref ulong work)
        {
            RequireWork(ref work, 16);
            var bounds = Start.Hull(End);
            if (!bounds.IsFinite)
                return null;
            if (!bounds.Overlaps(query))
            {
                var bx = axis == 0 ? bounds.U : bounds.V;
                var by = axis == 0 ? bounds.V : bounds.U;
                var ax = axis == 0 ? at.X : at.Y;
                var ay = axis == 0 ? at.Y : at.X;
                if (bx.High < ax || by.High <= ay || by.Low > ay)
                    return false;
                if (bx.Low > ax &&
                    Above(axis == 0 ? Start.V : Start.U, ay) is { } a &&
                    Above(axis == 0 ? End.V : End.U, ay) is { } b)
                    return a != b;
            }
            if (levels == 0)
                return null;
            RequireWork(ref work, 32);
            var middle = Start.Blend(End, I.Half);
            if (new TrimPiece(Start, middle).Parity(query, at, axis, levels - 1, ref work) is not { } left)
                return null;
            return new TrimPiece(middle, End).Parity(query, at, axis, levels - 1, ref work) is { } right ? left ^ right : null;

            static bool? Above(I range, double ordinate) =>
                range.Low > ordinate ? true : range.High <= ordinate ? false : null;
        }
    }

    private sealed class WorkStopped : Exception { }

    private static void RequireWork(ref ulong work, ulong cost)
    {
        if (!BrepRaySceneWork.TrySpend(ref work, cost))
            throw new WorkStopped();
    }
}
