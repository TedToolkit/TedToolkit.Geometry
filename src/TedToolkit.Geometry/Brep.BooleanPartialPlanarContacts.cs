// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts planar portions of boolean/topology_intersector/p2.rs and the opposed
// material rule in boolean/merge/p4.rs to immutable planar face imprints.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static Brep? CombinePartialPlanarContact(Brep first, BrepFaceId firstFace, Brep second, BrepFaceId secondFace,
        BrepBooleanOperation operation, double tolerance, CancellationToken cancellationToken, ShellLineage? lineage,
        BrepBooleanTrace? provenance)
    {
        // Retain the section edits when the union is going to copy application values.
        // The mixed planar path assembles from those imprinted operands.
        if (provenance is not null && operation == BrepBooleanOperation.Union)
            return null;
        if (BrepStitcher.ImprintPlanarInterface(first, firstFace, second, secondFace, cancellationToken,
            trackOrigins: operation == BrepBooleanOperation.Union && lineage is not null) is not { } imprints)
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        if (operation == BrepBooleanOperation.Intersection)
            return CreateEmptyBody(tolerance);
        if (operation == BrepBooleanOperation.Difference)
        {
            if (provenance is not null)
                provenance.RejoinedContact = PreparePlanarContactRestoration(first, firstFace, second, tolerance, cancellationToken);
            return first;
        }

        var (firstImprint, removedA) = imprints.First;
        var (secondImprint, removedB) = imprints.Second;
        return AssemblePlanarInterface(firstImprint, removedA, secondImprint, removedB, subtract: false,
            keepPlanarSeams: false, tolerance, cancellationToken, lineage);
    }

    private static Brep? AssemblePlanarInterface(PlanarBooleanImprint firstImprint, HashSet<BrepFaceId> removedA,
        PlanarBooleanImprint secondImprint, HashSet<BrepFaceId> removedB, bool subtract, bool keepPlanarSeams,
        double tolerance, CancellationToken cancellationToken, ShellLineage? lineage)
    {
        var left = firstImprint.Body;
        var right = secondImprint.Body;
        var perimeterA = ReadInterfacePerimeter(left, removedA);
        var unpaired = ReadInterfacePerimeter(right, removedB);
        if (perimeterA.Count == 0 || FindBooleanPerimeterMates(left, right, perimeterA, unpaired, tolerance, cancellationToken) is not { } mates)
            return null;
        lineage?.ReadImprints(firstImprint, secondImprint);
        return AssembleBooleanBoundary(left, right, BoundaryWithout(left, removedA, outward: true),
            BoundaryWithout(right, removedB, outward: !subtract), mates, tolerance, cancellationToken,
            planarCuts: keepPlanarSeams ? null : [], lineage: lineage, guardUnionMaterial: !subtract);

        SortedSet<BrepEdgeId> ReadInterfacePerimeter(Brep body, HashSet<BrepFaceId> removed)
        {
            var perimeter = new SortedSet<BrepEdgeId>(Comparer<BrepEdgeId>.Create((a, b) => a.Index.CompareTo(b.Index)));
            foreach (var face in removed)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var edge in body.GetFaceEdgeIds(face))
                    foreach (var occurrence in body.GetRadialEdgeUses(edge))
                        if (!removed.Contains(occurrence.Face))
                            perimeter.Add(edge);
            }
            return perimeter;
        }

        static BrepFaceUse[] BoundaryWithout(Brep body, HashSet<BrepFaceId> removed, bool outward) => ReadMaterialSides(body)
            .Where(side => side.HasValue).Select(side => side!.Value).Where(side => !removed.Contains(side.Face))
            .Select(side => side with { IsReversed = side.IsReversed ^ outward }).ToArray();
    }

    private static List<BooleanEdgeMate>? FindBooleanPerimeterMates(Brep left, Brep right, IReadOnlyCollection<BrepEdgeId> perimeterA,
        IReadOnlyCollection<BrepEdgeId> perimeterB, double tolerance, CancellationToken cancellationToken, bool certifyCurves = false,
        (IReadOnlySet<BrepFaceId> First, IReadOnlySet<BrepFaceId> Second)? retainedFaces = null,
        IReadOnlySet<(BrepEdgeId First, BrepEdgeId Second)>? imprintedPairs = null,
        IReadOnlyDictionary<(BrepEdgeId First, BrepEdgeId Second), double>? roundedSlabMates = null,
        TangentBoxPerimeter? tangentPerimeter = null)
    {
        if (perimeterA.Count != perimeterB.Count)
            return null;
        var mates = new List<BooleanEdgeMate>(perimeterA.Count);
        var unpaired = perimeterB.ToHashSet();
        foreach (var id in perimeterA)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = left.GetEdge(id);
            var start = left.GetVertex(edge.StartVertex!.Value);
            var end = left.GetVertex(edge.EndVertex!.Value);
            BooleanEdgeMate? found = null;
            foreach (var candidate in unpaired)
            {
                var product = right.GetEdge(candidate);
                var otherStart = right.GetVertex(product.StartVertex!.Value);
                var otherEnd = right.GetVertex(product.EndVertex!.Value);
                var forward = Math.Max(start.Point.OffsetFrom(otherStart.Point).Length, end.Point.OffsetFrom(otherEnd.Point).Length);
                var reverse = Math.Max(start.Point.OffsetFrom(otherEnd.Point).Length, end.Point.OffsetFrom(otherStart.Point).Length);
                var reversed = reverse < forward;
                // Both descendants must come from the same proved prepared section.
                // The guide and its two authored endpoints still pass the normal mate checks.
                var roundedSlabReach = roundedSlabMates?.GetValueOrDefault((id, candidate)) ?? 0;
                var limit = Math.Max(tolerance, roundedSlabReach);
                if (!(Math.Min(forward, reverse) <= limit))
                {
                    // Only a shared imprinted section permits using an existing vertex zone at the join.
                    if (imprintedPairs?.Contains((id, candidate)) != true ||
                        !FitsVertexZone(start, reversed ? otherEnd : otherStart) ||
                        !FitsVertexZone(end, reversed ? otherStart : otherEnd))
                    {
                        if (forward != reverse && TryProvePositiveTangentMate(tangentPerimeter, left, right,
                            id, candidate, reversed, tolerance, cancellationToken) is { } positiveMate)
                        {
                            if (found.HasValue)
                                return null;
                            found = positiveMate;
                        }
                        continue;
                    }
                    limit = Math.Max(limit, Math.Max(start.Tolerance + (reversed ? otherEnd : otherStart).Tolerance,
                        end.Tolerance + (reversed ? otherStart : otherEnd).Tolerance));
                }
                ICurve3d? matchedTrim = null;
                BSplineCurve? spatialGuide = null;
                var sameGuide = ReferenceEquals(edge.Curve, product.Curve) && edge.Interval == product.Interval;
                if (forward == reverse && (!certifyCurves || edge.StartVertex != edge.EndVertex || product.StartVertex != product.EndVertex))
                    return null;
                if (certifyCurves && !(sameGuide && !reversed))
                {
                    var first = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval);
                    var second = BrepCurveGeometry.ReadExactAffineSpline(product.Curve, product.Interval);
                    if (forward == reverse)
                    {
                        var fitsForward = CertifiesPairedGuide(reversed: false, out var forwardGuide);
                        var fitsReverse = CertifiesPairedGuide(reversed: true, out var reverseGuide);
                        if (fitsForward == fitsReverse)
                            continue;
                        reversed = fitsReverse;
                        spatialGuide = reversed ? reverseGuide : forwardGuide;
                    }
                    else if (!CertifiesPairedGuide(reversed, out spatialGuide))
                    {
                        if (retainedFaces is not { } faces ||
                            !CurveProximity.TryProveWithinDistance(edge.Curve, edge.Interval, product.Curve, product.Interval,
                                limit, cancellationToken: cancellationToken) ||
                            !CurveProximity.TryProveWithinDistance(product.Curve, product.Interval, edge.Curve, edge.Interval,
                                limit, cancellationToken: cancellationToken) ||
                            (matchedTrim = ReadSharedBooleanTrim(left, id, right, candidate, reversed, faces.First, faces.Second,
                                limit, cancellationToken)) is null)
                            continue;
                    }

                    bool CertifiesPairedGuide(bool reversed, out BSplineCurve? guide)
                    {
                        guide = null;
                        if (first is not null && second is not null)
                            return first.FitsAlignedCurve(reversed ? second.Reverse() : second, limit);
                        if (second is not null && edge.Curve is CurveOnSurface a)
                        {
                            var lifted = ReadCertifiedLift(second, a, edge.Interval, reversed, limit, cancellationToken);
                            if (imprintedPairs?.Contains((id, candidate)) == true && edge.CurveLabel is null)
                                guide = lifted;
                            return lifted is not null;
                        }
                        return first is not null && product.Curve is CurveOnSurface b &&
                            ReadCertifiedLift(first, b, product.Interval, reversed, limit, cancellationToken) is not null;
                    }
                }
                var sharedGuide = sameGuide && !reversed;
                if (found.HasValue)
                    return null;
                var gap = Math.Max(edge.Curve.Evaluate(edge.Interval.Min)
                        .OffsetFrom(product.Curve.Evaluate(reversed ? product.Interval.Max : product.Interval.Min)).Length,
                    edge.Curve.Evaluate(edge.Interval.Max)
                        .OffsetFrom(product.Curve.Evaluate(reversed ? product.Interval.Min : product.Interval.Max)).Length);
                if (!(gap <= limit))
                    return null;
                found = new(id, candidate, reversed, certifyCurves && !sharedGuide ? limit : gap,
                    HasIndependentParameterization: !certifyCurves || !sharedGuide, SecondTrim: matchedTrim, EndpointTolerance: limit,
                    SpatialGuide: spatialGuide, RoundedSlabVertexReach: roundedSlabReach);
            }
            if (found is not { } mate)
                return null;
            mates.Add(mate);
            unpaired.Remove(mate.Second);
        }

        return mates;

        bool FitsVertexZone(BrepVertex a, BrepVertex b) =>
            a.Point.OffsetFrom(b.Point).Length <= Math.Max(tolerance, a.Tolerance + b.Tolerance);

        static BSplineCurve? ReadCertifiedLift(BSplineCurve curve, CurveOnSurface trace, ParameterInterval interval, bool reversed,
            double limit, CancellationToken cancellationToken)
        {
            if (trace.ContinuesEndSpans || trace.UsesStoredUv || trace.SurfaceDomain != trace.Surface.ActiveSurfaceBounds)
                return null;
            var aligned = (reversed ? curve.Reverse() : curve).Reparameterize(interval);
            return aligned.TryBoundLiftGap(trace.ParameterCurve, trace.Surface, out var gap, interval, sufficientBound: limit,
                cancellationToken: cancellationToken) && gap <= limit ? aligned : null;
        }
    }
}
