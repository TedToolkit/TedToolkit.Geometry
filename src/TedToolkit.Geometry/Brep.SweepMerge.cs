// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the lower-dimensional union in sweep/topology_sweep/engine.rs and boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static Brep MergeSweptFreeTopology(Brep faces, Brep lower, Vector3d direction, CancellationToken cancellationToken)
    {
        var zone = Math.Max(faces.Tolerance, lower.Tolerance);
        if (!faces.GetBounds(modelTolerance: zone).TryIntersect(lower.GetBounds(modelTolerance: zone), out _))
            return BrepStitcher.Compose([faces, lower], preserveRadialOrder: true);
        if (lower._faces.Length != 0)
        {
            var sheets = BrepStitcher.KeepFaces(lower, Enumerable.Repeat(true, lower._faces.Length).ToArray(),
                out _, out _, keepRadialOrder: true, keepWires: false);
            faces = MergeSweptSheetFragments(faces, sheets, direction, zone, cancellationToken);
        }
        return faces.MergeSweptRails(lower, zone, cancellationToken);
    }

    private static Brep MergeSweptSheetFragments(Brep primary, Brep sheets, Vector3d direction, double zone,
        CancellationToken cancellationToken)
    {
        var sourceSectors = new BrepStitcher.SweepSourceSectors();
        var planar = BrepStitcher.ImprintPlanarBooleanPair(primary, sheets, cancellationToken, sweepSectors: sourceSectors);
        if (planar is null)
        {
            if (TryMergeSphericalSweepSheets(primary, sheets, direction, zone, cancellationToken) is { } merged)
                return merged;
            var uncovered = RemoveCoincidentSweepSheets(primary, sheets, zone, cancellationToken);
            if (uncovered is null)
                return primary;
            sheets = uncovered;
        }
        var outlined = planar?.Second.Body ?? ImprintCurvedSweepPair(primary, sheets, zone, cancellationToken,
            imprintPrimary: false).Second;
        var keep = new bool[outlined._faces.Length];
        for (var i = 0; i < keep.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = planar?.Second.Fragments[i].Interior;
            if (!point.HasValue && outlined.TryGetFaceInteriorPoint(new(i), out var witness))
                point = witness.Point;
            if (point is not { } sample)
                throw new InvalidOperationException("A swept sheet fragment has no interior witness.");
            keep[i] = IsUncoveredSweepPoint(primary, sample, zone);
        }
        if (Array.IndexOf(keep, true) < 0)
            return primary;
        var retained = BrepStitcher.KeepFaces(outlined, keep, out _, out _, keepWires: false);

        // A discarded sheet fragment can cut a cap or wall. Imprint the retained outlines on the primary
        // so its material boundary only carries the cuts that meet the retained sheets.
        var trackPrimaryOwners = !primary.SweepRecordFaceOrder.IsDefaultOrEmpty && sourceSectors.Refused.Count != 0;
        if (BrepStitcher.ImprintPlanarBooleanPair(primary, retained, cancellationToken, trackOrigins: trackPrimaryOwners,
                sweepSectors: sourceSectors) is { } linear)
        {
            var first = linear.First.Body.WithSweepImprintTrimOwners(linear.First.EdgeSources, cancellationToken);
            var sewn = BrepStitcher.SewSweepOutline([first, linear.Second.Body], zone).MatchSewnTrimIntervals(0, cancellationToken);
            if (trackPrimaryOwners && sewn.ReadNativeThroughSweepOrder(primary, sheets, linear.First, linear.Second, direction,
                    cancellationToken) is { } order &&
                sewn.TryReadNativeThroughSweepRadial(primary, linear.First, linear.Second, cancellationToken, out var radial, out var starts))
            {
                var ordered = sewn.PublishNativeThroughSweepOrder(order, radial, starts, cancellationToken);
                return ordered.ApplyNativeThroughSweepCarriers(sheets, linear.First.Fragments.Count, cancellationToken) ?? ordered;
            }
            return sewn;
        }
        var imprint = ImprintCurvedSweepPair(primary, retained, zone, cancellationToken, imprintPrimary: true);
        return BrepStitcher.SewSweepOutline([imprint.Item1, imprint.Item2], zone)
            .MatchSewnTrimIntervals(0, cancellationToken);
    }

    private static (Brep First, Brep Second) ImprintCurvedSweepPair(Brep primary, Brep sheets, double zone,
        CancellationToken cancellationToken, bool imprintPrimary)
    {
        var intersections = ProtoTopologyManager.IntersectBodyFaces(primary, sheets, zone, cancellationToken);
        if (!intersections.CoincidentFaces.IsEmpty)
            throw new NotSupportedException("Coincident curved swept sheets need a common trim arrangement.");
        var graph = intersections.Topology;
        var sections = intersections.Edges.AsSpan();
        var first = imprintPrimary ? graph.ImprintFaceSections(primary, sections, cancellationToken).Body : primary;
        var second = graph.ImprintFaceSections(sheets, sections, cancellationToken).Body;
        return (first, second);
    }

    private static bool IsUncoveredSweepPoint(Brep primary, Point3d point, double zone)
    {
        var contact = primary.ClassifyPoint(point, tolerance: zone, bodyTolerance: zone);
        if (contact.Region is { } region)
            return primary.GetRegion(region).IsVoid;
        if (contact.Boundary.HasValue)
            return false;
        throw new InvalidOperationException("The swept piece could not be classified against the primary body.");
    }
}
