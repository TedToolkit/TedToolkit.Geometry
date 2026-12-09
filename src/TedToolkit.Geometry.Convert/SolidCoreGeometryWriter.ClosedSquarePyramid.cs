// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the planar operand in gallery case #3633.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    private static bool HasClosedSquarePyramidSize(BrepRecord record) =>
        record is { Faces.Length: 5, Loops.Length: 5, Edges.Length: 8, Vertices.Length: 5 } &&
        record.Shells is [{ Vertex: null, WireEdges.IsEmpty: true, Faces.Length: 5 }];

    private static void CheckClosedSquarePyramid(BrepRecord record, Brep body, double bodyZone, double[] edgeZones)
    {
        var reach = NativeLineReach(bodyZone);
        if (!HasClosedSquarePyramidSize(record) || !HasClosedPlanarOwnership(record, hasVoid: false) ||
            !(reach > 0) || body.GetMaterialCensus() != (1, 0) || body.GetCertifiedVolumeSign() != BrepVolumeSign.Positive)
            throw UnsupportedSquarePyramid();

        var baseFace = -1;
        for (var i = 0; i < record.Faces.Length; i++)
        {
            var face = record.Faces[i];
            var loop = record.Loops[face.Loops[0]];
            if (face.FirstSideIsReversed || body.GetFace(new(i)).Plane is not { } plane || !HasNativeSquareAxes(plane) ||
                face.ModeledDomain is not { } domain || loop.Trims.Length is not (3 or 4) ||
                !HasStraightPrismLifts(record, loop, plane, domain, reach) || !HasPositiveTriangleWinding(loop))
                throw UnsupportedSquarePyramid();
            if (loop.Trims.Length != 4)
                continue;
            if (baseFace >= 0)
                throw UnsupportedSquarePyramid();
            baseFace = i;
        }
        if (baseFace < 0 || !HasSquarePyramidBoundary(record, baseFace, reach))
            throw UnsupportedSquarePyramid();

        for (var i = 0; i < record.Edges.Length; i++)
        {
            var edge = record.Edges[i];
            if (edge is not { Curve: SegmentRecord line, Start: 0, End: 1, IsRayTraversalReversed: false,
                CurveLabel: null, Uses: [{ LoopIndex: 0 } a, { LoopIndex: 0 } b] } || a.Face == b.Face || a.IsUpper == b.IsUpper)
                throw UnsupportedSquarePyramid();
            var affine = edge with { Curve = new SplineCurveRecord(1, [line.Start, line.End], [0, 0, 1, 1], []) };
            if (!NativeBareLineFits(affine, line, Math.Min(bodyZone, edgeZones[i])))
                throw UnsupportedSquarePyramid();
        }
    }

    private static bool HasSquarePyramidBoundary(BrepRecord record, int baseFace, double reach)
    {
        var boundary = record.Loops[record.Faces[baseFace].Loops[0]].Trims;
        var rim = new HashSet<int>();
        var corners = new List<int>(4);
        foreach (var trim in boundary)
        {
            var id = trim.Edge!.Value;
            var edge = record.Edges[id];
            if (!rim.Add(id) || (trim.IsReversed ? edge.EndVertex : edge.StartVertex) is not int start || corners.Contains(start))
                return false;
            corners.Add(start);
        }
        var apex = Enumerable.Range(0, record.Vertices.Length).Single(index => !corners.Contains(index));
        if (!HasCenteredSquareBase(corners.Select(index => new RoundedVector3d(Read(record.Vertices[index].Point))).ToArray(),
                new RoundedVector3d(Read(record.Vertices[apex].Point)), reach))
            return false;

        for (var face = 0; face < record.Faces.Length; face++)
        {
            if (face == baseFace)
                continue;
            var trims = record.Loops[record.Faces[face].Loops[0]].Trims;
            var baseEdges = 0;
            foreach (var trim in trims)
            {
                var id = trim.Edge!.Value;
                var edge = record.Edges[id];
                if (rim.Contains(id))
                    baseEdges++;
                else if (edge.StartVertex != apex && edge.EndVertex != apex)
                    return false;
            }
            if (baseEdges != 1)
                return false;
        }
        return true;
    }

    private static bool HasCenteredSquareBase(RoundedVector3d[] points, RoundedVector3d apex, double reach)
    {
        // Use the held spatial boundary. A native plane chart can extend well past the square it carries.
        var u = points[1] - points[0];
        var v = points[2] - points[1];
        var firstLength = u.ScaledLength();
        var secondLength = v.ScaledLength();
        var center = points[0] * .5 + points[2] * .5;
        var height = apex - center;
        return firstLength.Low > reach && secondLength.Low > reach && height.ScaledLength().Low > reach &&
            firstLength.TightSubtract(secondLength).Magnitude <= reach && Perpendicular(u, v) &&
            (u + points[3] - points[2]).ScaledLength().High <= reach &&
            (v + points[0] - points[3]).ScaledLength().High <= reach && Perpendicular(height, u) && Perpendicular(height, v);

        bool Perpendicular(RoundedVector3d a, RoundedVector3d b) =>
            a.Dot(b).Magnitude <= b.ScaledLength().TightMultiply(reach).Low;
    }

    private static NotSupportedException UnsupportedSquarePyramid() =>
        new("Native square pyramid output requires a square base with a centered apex and four straight triangular sides.");
}
