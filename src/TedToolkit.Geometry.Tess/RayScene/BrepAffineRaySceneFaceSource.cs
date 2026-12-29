// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts native face preparation and spline trim qualification in solidcore-tess/src/ray/face.rs.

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
        TensorChart? tensor = null;
        if (status == BrepRayFaceStatus.Refused)
            status = ReadTensorChart(record, face, ref work, out tensor);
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
            var controlCount = 0;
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
                    status = ReadTrim(record, trim, ref work, out var start, out var end, out var spans);
                    if (status != BrepRayFaceStatus.Qualified)
                        return status;
                    if (previous is { } tail)
                    {
                        status = Join(record, chart, tensor, tail, start, pieces, joins, ref controlCount, ref work);
                        if (status != BrepRayFaceStatus.Qualified)
                            return status;
                    }
                    first ??= start;
                    previous = end;
                    foreach (var span in spans)
                    {
                        controlCount += span.Controls.Length;
                        if (controlCount > MaximumTensorControls)
                            return BrepRayFaceStatus.Refused;
                        pieces.Add(span);
                    }
                }
                if (previous is not { } final || first is not { } initial)
                    return BrepRayFaceStatus.Refused;
                status = Join(record, chart, tensor, final, initial, pieces, joins, ref controlCount, ref work);
                if (status != BrepRayFaceStatus.Qualified)
                    return status;
            }

            prepared = new PreparedFace(chart, tensor, pieces.ToArray(), joins.ToArray());
            return BrepRayFaceStatus.Qualified;
        }
        catch (WorkStopped)
        {
            return BrepRayFaceStatus.WorkExhausted;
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

    private static BrepRayFaceStatus Join(BrepRecord record, PlaneChart chart, TensorChart? tensor, TrimEnd end, TrimEnd start,
        List<TrimPiece> pieces, List<EnclosedPoint> joins, ref int controlCount, ref ulong work)
    {
        if (end.Vertex != start.Vertex)
            return BrepRayFaceStatus.Refused;
        if (SameTrimEndpoint(end.Point, start.Point))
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
        if (!center.IsFinite || !radius.IsFinite || radius.Low < 0 || !squared.IsFinite)
            return BrepRayFaceStatus.Refused;

        var from = ProjectTrim(end.Point);
        var to = ProjectTrim(start.Point);
        if (tensor is null)
        {
            if (!FitsBall(chart.At(from)) || !FitsBall(chart.At(to)))
                return BrepRayFaceStatus.Refused;
        }
        else if (LiftTensorJoin(tensor, from, to, ref work) is not { } lift || !FitsBall(lift))
            return BrepRayFaceStatus.Refused;

        var extent = new I(-radius.High, radius.High);
        var band = center + new EnclosedPoint(extent, extent, extent);
        if (!band.IsFinite)
            return BrepRayFaceStatus.Refused;
        controlCount += 2;
        if (controlCount > MaximumTensorControls)
            return BrepRayFaceStatus.Refused;
        pieces.Add(new([end.Point, start.Point]));
        joins.Add(band);
        return BrepRayFaceStatus.Qualified;

        bool FitsBall(EnclosedPoint point)
        {
            var delta = point - center;
            var distance = delta.X * delta.X + delta.Y * delta.Y + delta.Z * delta.Z;
            return distance.IsFinite && distance.High <= squared.Low;
        }
    }

    private sealed partial class PreparedFace(PlaneChart chart, TensorChart? tensor, TrimPiece[] pieces, EnclosedPoint[] joins)
        : IBrepPreparedRaySceneFace
    {
        public BrepRayFaceStatus Prove(Point3d origin, Vector3d direction, BrepRaySceneInterval depth, ref ulong work,
            out BrepRayFaceProof proof)
        {
            proof = default;
            if (!origin.IsFinite || !direction.IsFinite || direction == default ||
                !depth.IsFiniteOrdered || depth.Lower < 0 || !(depth.Lower < depth.Upper))
                return BrepRayFaceStatus.InvalidRay;
            try
            {
                var segment = new I(depth.Lower, depth.Upper);
                if (tensor is not null)
                {
                    proof = ProveTensor(tensor, origin, direction, segment, ref work);
                    return BrepRayFaceStatus.Qualified;
                }
                RequireWork(ref work, 4);
                var tile = TensorTile.Prove(chart, origin, direction, segment, ref work);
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

    private sealed class WorkStopped : Exception { }

    private static void RequireWork(ref ulong work, ulong cost)
    {
        if (!BrepRaySceneWork.TrySpend(ref work, cost))
            throw new WorkStopped();
    }
}
