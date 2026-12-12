// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the vertex-first imprint in intersect/curve_class/p5.rs::merge_intervals_using.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryPrepareNativeCurvedSweepBoundarySites(BrepFaceId face, List<FaceCutGuide> guides, double tolerance,
        CancellationToken cancellationToken)
    {
        // A single transverse trace can be published as several in-face intervals when a loop cuts it.
        // Process the pieces as one carrier only when their order and common UV line are established.
        if (guides.Count == 0 || GetFace(face).FirstSideIsReversed || !HasOrderedSweepCarrier(guides))
            return null;

        var vertices = new List<BrepVertex>(_vertices);
        var sites = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        var order = new List<BrepEdgeId>();
        foreach (var guide in guides)
        {
            var intervals = ClassifyFaceCurve(face, guide.Trace, tolerance, cancellationToken).Intervals;
            var retained = false;
            foreach (var part in intervals)
            {
                if (part.Midpoint.Classification.Location != BrepFacePointLocation.Interior)
                    continue;
                if (!ReadEnd(part.Start) || !ReadEnd(part.End))
                    return null;
                retained = true;
            }
            if (!retained)
                return null;

            bool ReadEnd(BrepFaceCurveStation end)
            {
                var contact = end.Classification;
                if (contact.Vertex is not null)
                    return true;
                if (contact.Edge is not { } edge || sites.ContainsKey(edge) || GetRadialEdgeUses(edge).Length != 1)
                    return false;
                PlaceTrimContact(contact, guide.Trace.Evaluate(end.Parameter, end.Side), tolerance, vertices, sites);
                order.Add(edge);
                return true;
            }
        }
        return ApplyBoundarySplits(vertices.ToArray(), sites, cancellationToken, preserveMatchedTrimParameters: true,
            trimContactTolerance: tolerance, orderedSweepSites: order).Body;
    }

    private bool IsNativeSweepBoundaryPrimaryIncreasing(BrepEdgeId edge)
    {
        if (GetEdge(edge).HeldEdgeOrder is { } held)
            return held.PrimaryIncreasing;
        if (GetAuthoredRadialUses(edge.Index) is not [var reference])
            return true;

        // BRep record import chooses the first authored coedge and uses its mate for a lower entry.
        // solidcore-convert/src/brep.rs::data, topology/brep/p10.rs::set_primary_edgeuses.
        var loop = GetLoop(GetFace(reference.Face).Loops[reference.LoopIndex]);
        return (!loop.GetTrim(reference.TrimIndex).IsReversed) == reference.IsUpper;
    }

    private static bool HasOrderedSweepCarrier(List<FaceCutGuide> guides)
    {
        if (guides.Count == 1)
            return true;

        var first = guides[0].Trace;
        var origin = first.EvaluateUv(first.DomainStart);
        var next = first.EvaluateUv(first.DomainEnd, SplineKnotSide.Left);
        var x = next.X - origin.X;
        var y = next.Y - origin.Y;
        var length = double.Hypot(x, y);
        var resolution = 8 * FaceUvRegion.ReadResolution(first.SurfaceDomain);
        if (!(length > resolution))
            return false;
        x /= length;
        y /= length;
        var end = 0d;
        foreach (var guide in guides)
        {
            var trace = guide.Trace;
            var start = trace.EvaluateUv(trace.DomainStart);
            var stop = trace.EvaluateUv(trace.DomainEnd, SplineKnotSide.Left);
            var low = Clock(start);
            var high = Clock(stop);
            if (low < end - resolution || high - low <= resolution)
                return false;
            foreach (var control in trace.ParameterCurve.ControlPoints)
                if (Math.Abs((control.X - origin.X) * y - (control.Y - origin.Y) * x) > resolution)
                    return false;
            end = high;
        }
        return true;

        double Clock(Point2d point) => (point.X - origin.X) * x + (point.Y - origin.Y) * y;
    }
}