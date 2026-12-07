// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts mixed_ring and classify_mixed in SolidCore's blend/blend_corner/mixed.rs.

namespace TedToolkit.Geometry;

internal readonly record struct MixedRoundRing(BrepVertexId Vertex, BrepEdgeId Convex, BrepEdgeId Concave,
    BrepEdgeId Seam, BrepEdgeId? Beyond, BrepFaceId Common, BrepFaceId ConvexWall, BrepFaceId ConcaveWall);

public static partial class ExactRoundBuilder
{
    internal static bool TryReadMixedRoundRing(Brep body, BrepEdgeId first, BrepEdgeId second,
        double tolerance, double tangencyTolerance, out MixedRoundRing ring)
    {
        ring = default;
        if (first == second || (uint)first.Index >= body.Edges.Length || (uint)second.Index >= body.Edges.Length ||
            !(tolerance > 0 && double.IsFinite(tolerance) && tangencyTolerance is > 0 and < Math.PI / 2))
            return false;

        var firstEdge = body.GetEdge(first);
        var secondEdge = body.GetEdge(second);
        if (!IsOpen(firstEdge) || !IsOpen(secondEdge))
            return false;
        var sharesStart = Touches(secondEdge, firstEdge.StartVertex!.Value);
        var sharesEnd = Touches(secondEdge, firstEdge.EndVertex!.Value);
        if (sharesStart == sharesEnd)
            return false;
        var vertex = sharesStart ? firstEdge.StartVertex.Value : firstEdge.EndVertex.Value;

        Span<BrepEdgeId> sides = stackalloc BrepEdgeId[2];
        var sideCount = 0;
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == first || id == second || !Touches(body.Edges[i], vertex))
                continue;
            if (sideCount == sides.Length || !IsOpen(body.Edges[i]))
                return false;
            sides[sideCount++] = id;
        }

        var sine = Math.Sin(tangencyTolerance);
        if (sideCount == 0 || !TryReadSector(body, first, out var firstSector) ||
            !TryReadSector(body, second, out var secondSector) ||
            !firstSector.TryGetConcavity(body, out var firstConcave) ||
            !secondSector.TryGetConcavity(body, out var secondConcave) || firstConcave == secondConcave ||
            !TryReadLeaving(firstEdge, vertex, out var firstTangent) || !TryReadLeaving(secondEdge, vertex, out var secondTangent) ||
            !(firstTangent.Cross(secondTangent).Length < sine))
            return false;

        var convex = firstConcave ? secondSector : firstSector;
        var concave = firstConcave ? firstSector : secondSector;
        if (!TryCommonFace(convex, concave, out var common) || !body.GetFace(common).Surface.IsPlanar(tolerance))
            return false;
        var wall1 = convex.Other(common);
        var wall2 = concave.Other(common);
        if (wall1 == wall2)
            return false;

        for (var i = 0; i < sideCount; i++)
        {
            if (!TryReadTangentLine(sides[i], out var seam, out var down) || !seam.Contains(wall1) || seam.Contains(common))
                continue;
            var opposite = seam.Other(wall1);
            BrepEdgeId? beyond = null;
            if (sideCount == 1)
            {
                if (opposite != wall2)
                    continue;
            }
            else
            {
                beyond = sides[1 - i];
                if (!TryReadTangentLine(beyond.Value, out var continuation, out var up) || !continuation.Contains(wall2) ||
                    continuation.Other(wall2) != opposite || !(down.Dot(up) < 0 && down.Cross(up).Length < sine))
                    continue;
            }
            ring = new(vertex, convex.Edge, concave.Edge, seam.Edge, beyond, common, wall1, wall2);
            return true;
        }
        return false;

        bool TryReadTangentLine(BrepEdgeId id, out MixedEdgeSector sector, out Vector3d leaving)
        {
            sector = default;
            leaving = default;
            var edge = body.GetEdge(id);
            return FollowsBoxSegment(edge, body.GetVertex(edge.StartVertex!.Value).Point, body.GetVertex(edge.EndVertex!.Value).Point, tolerance) &&
                TryReadLeaving(edge, vertex, out leaving) && TryReadSector(body, id, out sector) &&
                sector.TryGetNormals(body, vertex, leaving, out var n1, out var n2) &&
                n1.Dot(n2) > 0 && n1.Cross(n2).Length < sine;
        }
    }

    internal static bool TryReadMixedRoundSupport(Brep body, MixedRoundRing ring, double tolerance, out MixedCornerSupportFrame support)
        => TryReadMixedRoundSupport(body, ring, tolerance, out support, out _, out _);

    private static bool TryReadMixedRoundSupport(Brep body, MixedRoundRing ring, double tolerance,
        out MixedCornerSupportFrame support, out double sweep, out Vector3d arcTangent)
    {
        support = default;
        sweep = 0;
        arcTangent = default;
        var convex = body.GetEdge(ring.Convex);
        var concave = body.GetEdge(ring.Concave);
        if (!FollowsBoxSegment(convex, body.GetVertex(convex.StartVertex!.Value).Point, body.GetVertex(convex.EndVertex!.Value).Point, tolerance) ||
            !TryReadOpenCircle(concave, tolerance / 8, out var circle, out sweep) ||
            !TryReadLeaving(convex, ring.Vertex, out var along) ||
            !TryReadLeaving(concave, ring.Vertex, out arcTangent) ||
            !TryReadLeaving(body.GetEdge(ring.Seam), ring.Vertex, out var seam) ||
            !TryReadSector(body, ring.Convex, out var convexSector) || !TryReadSector(body, ring.Concave, out var concaveSector) ||
            !convexSector.TryGetNormals(body, ring.Vertex, along, out var c1, out var c2) ||
            !concaveSector.TryGetNormals(body, ring.Vertex, arcTangent, out var a1, out var a2))
            return false;

        var (normal, wall1) = convexSector.First.Face == ring.Common ? (c1, c2) : (c2, c1);
        var wall2 = concaveSector.First.Face == ring.ConcaveWall ? a1 : a2;
        var vertex = body.GetVertex(ring.Vertex).Point;
        if (!(Math.Abs(circle.Center.OffsetFrom(vertex).Dot(normal)) + normal.Cross(circle.Frame.ZAxis).Length * circle.Radius <= tolerance))
            return false;
        // The material-side normals point inward. The corner ribbons use the exterior normals.
        support = new(vertex, normal.Scale(-1), along.Scale(-1), seam, circle.Center,
            wall1.Scale(-1), wall2.Scale(-1));
        return true;
    }

    private static bool IsOpen(BrepEdge edge) =>
        edge.StartVertex.HasValue && edge.EndVertex.HasValue && edge.StartVertex != edge.EndVertex && edge.Interval.Length > 0;

    private static bool Touches(BrepEdge edge, BrepVertexId vertex) => edge.StartVertex == vertex || edge.EndVertex == vertex;

    private static bool TryReadLeaving(BrepEdge edge, BrepVertexId vertex, out Vector3d tangent)
    {
        return Brep.EvaluateEdgeLeavingDerivative(edge, edge.StartVertex == vertex).TryNormalizeDirection(out tangent);
    }

    private static bool TryReadSector(Brep body, BrepEdgeId id, out MixedEdgeSector sector)
    {
        sector = default;
        var uses = body.GetRadialEdgeUses(id);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face ||
            !body.TryReadRadialFaceSides(uses[0].Face, uses[1].Face, out var first, out var second, requireMaterial: true))
            return false;
        sector = new(id, first, second, TrimAt(uses[0]), TrimAt(uses[1]));
        return true;

        BrepEdgeUse TrimAt(BrepEdgeUseReference use)
        {
            var face = body.GetFace(use.Face);
            var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            return new(id, trim.IsReversed, trim.ParameterCurve);
        }
    }

    private static bool TryCommonFace(MixedEdgeSector first, MixedEdgeSector second, out BrepFaceId face)
    {
        var sharesFirst = second.Contains(first.First.Face);
        var sharesSecond = second.Contains(first.Second.Face);
        face = sharesFirst ? first.First.Face : first.Second.Face;
        return sharesFirst != sharesSecond;
    }

    private readonly record struct MixedEdgeSector(BrepEdgeId Edge, BrepFaceUse First, BrepFaceUse Second,
        BrepEdgeUse FirstTrim, BrepEdgeUse SecondTrim)
    {
        internal bool Contains(BrepFaceId face) => First.Face == face || Second.Face == face;
        internal BrepFaceId Other(BrepFaceId face) => First.Face == face ? Second.Face : First.Face;

        internal bool TryGetNormals(Brep body, BrepVertexId vertex, Vector3d leaving, out Vector3d n1, out Vector3d n2)
        {
            n2 = default;
            var atStart = body.GetEdge(Edge).StartVertex == vertex;
            var tangent = atStart ? leaving : leaving.Scale(-1);
            var fraction = atStart ? 0 : 1;
            return body.TryGetRadialFrame(First, FirstTrim, fraction, tangent, out n1, out _) &&
                body.TryGetRadialFrame(Second, SecondTrim, fraction, tangent, out n2, out _);
        }

        internal bool TryGetConcavity(Brep body, out bool concave)
        {
            const int samples = 10;
            const double sectorRoundoff = 1e-12;
            concave = true;
            var edge = body.GetEdge(Edge);
            var hasSharpSample = false;
            for (var i = 1; i <= samples; i++)
            {
                var fraction = (double)i / (samples + 1);
                var jet = edge.Curve.EvaluateJet(edge.Interval.Evaluate(fraction), SplineKnotSide.Right);
                if (!jet.FirstDerivative.TryNormalizeDirection(out var tangent) ||
                    !body.TryGetRadialFrame(First, FirstTrim, fraction, tangent, out var n1, out var b1) ||
                    !body.TryGetRadialFrame(Second, SecondTrim, fraction, tangent, out var n2, out var b2))
                    return false;
                var crossing1 = n2.Dot(b1);
                var crossing2 = n1.Dot(b2);
                hasSharpSample |= Math.Min(Math.Abs(crossing1), Math.Abs(crossing2)) > sectorRoundoff || n1.Dot(n2) < 0;
                concave &= crossing1 <= -sectorRoundoff || crossing2 <= -sectorRoundoff;
            }
            return hasSharpSample;
        }
    }
}
