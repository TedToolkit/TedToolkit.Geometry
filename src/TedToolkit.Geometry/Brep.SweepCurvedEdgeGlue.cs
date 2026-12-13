// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/stitch/p2.rs::{glue_edges_at_vertex,RadialGlue}, topology/edge.rs::find_radial_sector_between,
// and topology/brep/p7.rs::glue_edges_general_searching for a swept exterior sheet.

using static TedToolkit.Geometry.BrepStitcher;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // The indexed occurrences belong to the composed input. With no split edges, each
    // original trim keeps its identity while its two coedges move to a surviving carrier.
    private BrepEdge[] GlueCurvedSweepEdges(SweepBoundaryWalk boundary, SweepJoinChoices choices,
        BrepVertexId[] vertices, IReadOnlyDictionary<int, BrepEdgeUseReference> occurrences,
        bool[] carrierForward, double tolerance, CancellationToken cancellationToken)
    {
        var activeEdges = (BrepEdge[])_edges.Clone();
        GlueSweepEdgesInVertexOrder(vertices, boundary.ReadVertexEdges, () => boundary.EdgeCount, Glue, cancellationToken);
        return activeEdges;

        SweepGlueResult Glue(BrepVertexId vertex, BrepEdgeId first, BrepEdgeId second, Func<IEnumerable<BrepEdgeId>> readRemaining)
        {
            if (OtherVertex(first, vertex) != OtherVertex(second, vertex) || !MeasureCoincidence(first, second, out var match))
                return SweepGlueResult.Skipped;

            if (boundary.ReadEdgeUses(first).Length == 2 && boundary.ReadEdgeUses(second).Length == 2 &&
                Crosses(first, second, match, readRemaining().Where(other => other != first && other != second &&
                    boundary.ReadEdgeUses(other).Length == 2 && OtherVertex(other, vertex) == OtherVertex(first, vertex))))
                return SweepGlueResult.Skipped;

            var keepFirst = choices.KeepFirst(new(first), new(second));
            var (keep, donor) = keepFirst ? (first, second) : (second, first);
            var movedPairs = 0;
            boundary.GlueEdges(keep, donor, match.OppositeNativeOrientation,
                (_, coedge) =>
                {
                    if (movedPairs++ > 0)
                        SetMergedZone();
                    return FindCurvedSweepSector(boundary, activeEdges, occurrences, carrierForward, keep, donor,
                        coedge, cancellationToken);
                }, _ => false);
            SetMergedZone();
            return keepFirst ? SweepGlueResult.KeptFirst : SweepGlueResult.KeptSecond;

            void SetMergedZone()
            {
                // p7 sets the zone after each mated pair, before finding the next sector.
                var existing = activeEdges[keep.Index];
                var radius = Math.Max(match.Gap * 2, match.Gap + Math.Max(existing.Tolerance, activeEdges[donor.Index].Tolerance));
                if (radius > existing.Tolerance * 1.1)
                    activeEdges[keep.Index] = existing with { Tolerance = radius };
            }
        }

        BrepVertexId OtherVertex(BrepEdgeId edge, BrepVertexId first)
        {
            var (start, end) = boundary.ReadEdgeEnds(edge);
            return start == first ? end : start;
        }

        bool MeasureCoincidence(BrepEdgeId first, BrepEdgeId second, out SweepEdgeMatch result)
        {
            result = default;
            var a = activeEdges[first.Index];
            var b = activeEdges[second.Index];
            var zone = Math.Max(tolerance, a.Tolerance + b.Tolerance);
            var site = a.Interval.Midpoint;
            var jet = a.Curve.EvaluateJet(site, SplineKnotSide.Right);
            var drop = b.Curve.DropPoint(jet.Position, new(CurvePointQuery.Closest, zone, b.Interval.Midpoint), b.Interval).Solution;
            if (drop is not { Distance: var distance } hit || distance > zone)
                return false;

            var param = hit.Parameters.Min;
            var other = b.Curve.EvaluateJet(param, SplineKnotSide.Right).FirstDerivative;
            var opposite = jet.FirstDerivative.Dot(other) < 0;
            var nativeOpposite = opposite ^ (carrierForward[first.Index] != carrierForward[second.Index]);
            var gap = 0d;
            if (!IsStitchLine(a.Curve) || !IsStitchLine(b.Curve))
            {
                // The native sweep stitch uses the five-sample test followed by the precise pass.
                gap = a.Curve.EstimateMaximumGapTo(b.Curve, a.Interval, b.Interval,
                    new(SampleCount: 5, ReverseTraversal: opposite, StopAbove: zone)).Distance;
                if (gap > zone)
                    return false;
                gap = a.Curve.EstimateMaximumGapTo(b.Curve, a.Interval, b.Interval,
                    new(ReverseTraversal: opposite, StopAbove: zone)).Distance;
                if (gap > zone)
                    return false;
            }
            var tangent = carrierForward[first.Index] ? jet.FirstDerivative : jet.FirstDerivative.Scale(-1);
            result = new(site, param, tangent, nativeOpposite, gap);
            return true;
        }

        bool Crosses(BrepEdgeId first, BrepEdgeId second, SweepEdgeMatch match, IEnumerable<BrepEdgeId> possible)
        {
            var onCurve = new List<(BrepEdgeId Edge, double Parameter)>();
            foreach (var edge in possible)
                if (MeasureCoincidence(first, edge, out var other))
                    onCurve.Add((edge, other.SecondParameter));
            if (onCurve.Count < 2)
                return false;

            var firstUse = boundary.ReadEdgeUses(first)[0];
            var secondUse = boundary.ReadEdgeUses(second)[0];
            var visitedFaces = new HashSet<BrepFaceId> { boundary.ReadFaceUse(firstUse).Face };
            if (!visitedFaces.Add(boundary.ReadFaceUse(secondUse).Face) ||
                onCurve.Any(edge => !visitedFaces.Add(boundary.ReadFaceUse(boundary.ReadEdgeUses(edge.Edge)[0]).Face)))
                return false;
            if (!match.NativeTangent.TryNormalizeDirection(out var axis) ||
                !TryGetEdgeUseBinormal(occurrences[firstUse], match.FirstParameter, boundary.ReadFaceUse(firstUse), out var basis))
                throw new InvalidOperationException("The source lamina edge must supply its radial directions.");

            var start = ProjectAcross(axis, basis.Binormal);
            var side = axis.Cross(start);
            var limit = ReadAngle(secondUse, match.SecondParameter);
            var inside = false;
            var outside = false;
            foreach (var (edge, parameter) in onCurve)
            {
                var angle = ReadAngle(boundary.ReadEdgeUses(edge)[0], parameter);
                inside |= angle > 0 && angle < limit;
                outside |= angle > limit;
            }
            return inside && outside;

            double ReadAngle(int coedge, double parameter)
            {
                if (!TryGetEdgeUseBinormal(occurrences[coedge], parameter, boundary.ReadFaceUse(coedge), out var frame))
                    throw new InvalidOperationException("The source lamina edge must supply a binormal.");
                var value = ProjectAcross(axis, frame.Binormal);
                var angle = Math.Atan2(value.Dot(side), value.Dot(start));
                return angle < 0 ? angle + Math.Tau : angle;
            }
        }
    }

    private readonly record struct SweepEdgeMatch(double FirstParameter, double SecondParameter, Vector3d NativeTangent,
        bool OppositeNativeOrientation, double Gap);

    private static bool IsStitchLine(ICurve3d curve) => curve is LineSegment3d or
        BSplineCurve { Degree: 1, Knots: [_, _, _, _] } or HomogeneousBSplineCurve { Degree: 1, Knots: [_, _, _, _] };
}
