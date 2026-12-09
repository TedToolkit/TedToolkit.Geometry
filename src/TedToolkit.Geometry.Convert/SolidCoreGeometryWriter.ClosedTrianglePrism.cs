// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the planar input boundary in cov-junction-wedge-090-round.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    private static bool HasClosedTrianglePrismSize(BrepRecord record) =>
        record is { Faces.Length: 5, Loops.Length: 5, Edges.Length: 9, Vertices.Length: 6 } &&
        record.Shells is [{ Vertex: null, WireEdges.IsEmpty: true, Faces.Length: 5 }];

    private static void CheckClosedTrianglePrism(BrepRecord record, Brep body, double bodyZone, double[] edgeZones)
    {
        if (!HasClosedTrianglePrismSize(record) || !HasClosedPlanarOwnership(record, hasVoid: false) ||
            body.GetMaterialCensus() != (1, 0) || body.GetCertifiedVolumeSign() != BrepVolumeSign.Positive)
            throw UnsupportedClosedTrianglePrism();

        var reach = NativeLineReach(bodyZone);
        var triangles = new List<int>(2);
        for (var index = 0; index < record.Faces.Length; index++)
        {
            var face = record.Faces[index];
            var loop = record.Loops[face.Loops[0]];
            if (body.GetFace(new(index)).Plane is not { } plane || !HasNativeSquareAxes(plane) ||
                face.ModeledDomain is not { } domain || !(reach > 0) ||
                !HasStraightPrismLifts(record, loop, plane, domain, reach))
                throw UnsupportedClosedTrianglePrism();
            if (loop.Trims.Length == 3)
            {
                if (!HasPositiveTriangleWinding(loop))
                    throw UnsupportedClosedTrianglePrism();
                triangles.Add(index);
            }
            else
            {
                if (loop.Trims.Length != 4)
                    throw UnsupportedClosedTrianglePrism();
                CheckRectangularBoundary(record, loop, domain, sheet: false);
            }
        }
        if (triangles is not [var first, var second] || !HasTrianglePrismRulings(record, body, first, second, reach))
            throw UnsupportedClosedTrianglePrism();

        for (var i = 0; i < record.Edges.Length; i++)
        {
            var edge = record.Edges[i];
            if (edge is not { Curve: SegmentRecord line, Start: 0, End: 1, IsRayTraversalReversed: false,
                CurveLabel: null, Uses: [{ LoopIndex: 0 } a, { LoopIndex: 0 } b] } || a.Face == b.Face || a.IsUpper == b.IsUpper)
                throw UnsupportedClosedTrianglePrism();
            // Native normalizes its directed line and evaluates a separate scale and direction. Bound that
            // computation against the full source segment, while still writing the original bare line.
            var affine = edge with { Curve = new SplineCurveRecord(1, [line.Start, line.End], [0, 0, 1, 1], []) };
            if (!NativeBareLineFits(affine, line, Math.Min(bodyZone, edgeZones[i])))
                throw UnsupportedClosedTrianglePrism();
        }
    }

    private static bool HasStraightPrismLifts(BrepRecord record, LoopRecord loop, PlanarSurface3d plane,
        FaceDomainRecord domain, double reach)
    {
        var origin = new RoundedVector3d(plane.Origin);
        var uAxis = new RoundedVector3d(plane.AxisU);
        var vAxis = new RoundedVector3d(plane.AxisV);
        foreach (var trim in loop.Trims)
        {
            if (trim is not { Edge: int edgeId, SingularVertex: null, ParameterInterval: null,
                ParameterCurve: SplineCurve2dRecord { Degree: 1, Controls: [var a, var b], Knots: [0, 0, 1, 1] } } ||
                record.Edges[edgeId].Curve is not SegmentRecord line || !InDomain(a) || !InDomain(b) ||
                !Fits(a, line.Start) || !Fits(b, line.End))
                return false;
        }
        return true;

        bool InDomain(Coordinate2 uv) => domain.UStart <= uv.X && uv.X <= domain.UEnd && domain.VStart <= uv.Y && uv.Y <= domain.VEnd;

        // The UV guide and spatial segment have the same affine clock. Their whole lift discrepancy
        // is a convex combination of these two rounded endpoint residuals.
        bool Fits(Coordinate2 uv, Coordinate3 point) =>
            (origin - new RoundedVector3d(Read(point)) + uAxis * uv.X + vAxis * uv.Y).ScaledLength().High <= reach;
    }

    private static bool HasPositiveTriangleWinding(LoopRecord loop)
    {
        var a = Start(loop.Trims[0]);
        var b = Start(loop.Trims[1]);
        var c = Start(loop.Trims[2]);
        var abU = ((RoundedInterval)b.X).TightSubtract(a.X);
        var abV = ((RoundedInterval)b.Y).TightSubtract(a.Y);
        var acU = ((RoundedInterval)c.X).TightSubtract(a.X);
        var acV = ((RoundedInterval)c.Y).TightSubtract(a.Y);
        return abU.TightMultiply(acV).TightSubtract(abV.TightMultiply(acU)).Low > 0;

        static Coordinate2 Start(TrimRecord trim) => ((SplineCurve2dRecord)trim.ParameterCurve).Controls[trim.IsReversed ? 1 : 0];
    }

    private static bool HasTrianglePrismRulings(BrepRecord record, Brep body, int first, int second, double reach)
    {
        var whichCap = new int[record.Vertices.Length];
        var edgeKinds = new int[record.Edges.Length];
        if (!ReadCap(first, 1) || !ReadCap(second, 2))
            return false;

        var paired = new HashSet<int>();
        RoundedVector3d? translation = null;
        for (var i = 0; i < record.Edges.Length; i++)
        {
            if (edgeKinds[i] != 0)
                continue;
            var edge = record.Edges[i];
            if (edge.StartVertex is not int start || edge.EndVertex is not int end || whichCap[start] + whichCap[end] != 3 ||
                !paired.Add(start) || !paired.Add(end))
                return false;
            if (whichCap[start] == 2)
                (start, end) = (end, start);
            var shift = new RoundedVector3d(Read(record.Vertices[end].Point)) - new RoundedVector3d(Read(record.Vertices[start].Point));
            if (translation is { } prior && !((shift - prior).ScaledLength().High <= reach))
                return false;
            translation ??= shift;
        }

        if (paired.Count != record.Vertices.Length || translation is not { } displacement ||
            !(displacement.ScaledLength().Low > reach) || !PerpendicularTo(first, displacement) || !PerpendicularTo(second, displacement))
            return false;

        for (var face = 0; face < record.Faces.Length; face++)
        {
            if (face == first || face == second)
                continue;
            var kinds = record.Loops[record.Faces[face].Loops[0]].Trims.Select(trim => edgeKinds[trim.Edge!.Value]);
            if (!kinds.Order().SequenceEqual([0, 0, 1, 2]))
                return false;
        }
        return true;

        bool ReadCap(int face, int cap)
        {
            foreach (var trim in record.Loops[record.Faces[face].Loops[0]].Trims)
            {
                var id = trim.Edge!.Value;
                var edge = record.Edges[id];
                if (edgeKinds[id] != 0 || (trim.IsReversed ? edge.EndVertex : edge.StartVertex) is not int vertex || whichCap[vertex] != 0)
                    return false;
                edgeKinds[id] = cap;
                whichCap[vertex] = cap;
            }
            return true;
        }

        bool PerpendicularTo(int face, RoundedVector3d shift)
        {
            var plane = body.GetFace(new(face)).Plane!;
            return SmallAlong(plane.AxisU) && SmallAlong(plane.AxisV);

            bool SmallAlong(Vector3d axis)
            {
                var enclosed = new RoundedVector3d(axis);
                var limit = enclosed.ScaledLength().TightMultiply(reach);
                return limit.IsFinite && limit.Low > 0 && shift.Dot(enclosed).Magnitude <= limit.Low;
            }
        }
    }

    private static NotSupportedException UnsupportedClosedTrianglePrism() =>
        new("Native triangular prism output requires two closed triangular caps and three perpendicular rectangular sides with complete linear clocks.");
}
