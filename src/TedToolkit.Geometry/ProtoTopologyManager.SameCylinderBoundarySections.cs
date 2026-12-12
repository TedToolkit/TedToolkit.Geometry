// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surface/p8.rs base_coincidence_check and surface/cone/p3.rs intersect_with_cone_on_into.
// The common-chart case projects the mutual isoboundaries from surface/surface/p11.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private static PreparedFacePair? TryPrepareSameCylinderBoundarySections((Brep Body, BrepFaceId Face) first,
        (Brep Body, BrepFaceId Face) second, double tolerance, CancellationToken cancellationToken)
    {
        var a = first.Body.GetFace(first.Face);
        var b = second.Body.GetFace(second.Face);
        if (a.SurfaceLabel is not CylinderFaceLabel { Radius: > 0 and < double.PositiveInfinity } label ||
            b.SurfaceLabel is not CylinderFaceLabel otherLabel || label != otherLabel || !label.Frame.IsValid() ||
            a.ProceduralBlend is not null || b.ProceduralBlend is not null ||
            a.ProceduralSweep is not null || b.ProceduralSweep is not null ||
            a.DraftedSurface is not null || b.DraftedSurface is not null ||
            a.ModeledDomain is not { } domainA || b.ModeledDomain is not { } domainB)
            return null;

        // A partial curved cover has no measured coincidence distance. Distinct supports follow
        // the cone intersection path. A shared support can supply a zero coincidence distance.
        var natural = a.NurbsForm;
        var full = natural.ActiveSurfaceBounds;
        if (ReferenceEquals(natural, b.NurbsForm) || !AwayFromSeam(domainA) || !AwayFromSeam(domainB) ||
            !SurfaceIntersections.HaveIdenticalSplineCharts(natural, b.NurbsForm))
            return null;
        if (!domainA.U.TryIntersect(domainB.U, out var u) || !(u.Length > 0) ||
            !Brep.IsNaturalCylinderSectionChart(natural, label, tolerance))
            return null;

        // The seam generators lie outside both modeled charts. The two reciprocal
        // isoboundary lists therefore share the same two axial-end candidates.
        var firstOperand = new FacePairOperand(first.Body, first.Face, a, domainA);
        var secondOperand = new FacePairOperand(second.Body, second.Face, b, domainB);
        var sections = new List<(PreparedFaceIntersection Section, bool Coincident)>(2);
        foreach (var v in new[] { full.Min.Y, full.Max.Y })
        {
            cancellationToken.ThrowIfCancellationRequested();
            var ring = natural.CreateIsoCurveAtV(v);
            if (ring.ApproximateLength(segmentCount: 4) < tolerance)
                continue;
            var trace = ParameterSegment(new(u.Min, v), new(u.Max, v)).Reparameterize(u);
            var section = PrepareFaceIntersection(ring, firstOperand.Trace(trace), secondOperand.Trace(trace),
                tolerance, cancellationToken);
            sections.Add((JoinSameCylinderBoundaryRuns(section), true));
        }

        return new(first, second, sections, []);

        bool AwayFromSeam(Bounds2d domain) => domain.V == full.V && full.Min.X < domain.Min.X && domain.Max.X < full.Max.X;
    }

    // Spatial ring classification has no UV output on this native path. While retaining the
    // managed paired lifts, remove subdivisions which leave both registered boundary runs intact.
    private static PreparedFaceIntersection JoinSameCylinderBoundaryRuns(PreparedFaceIntersection section)
    {
        if (section.Pieces.Count < 2)
            return section;

        var pieces = new List<PreparedFaceEdge> { section.Pieces[0] };
        var contacts = new Dictionary<FaceIntersectionStation, PreparedFaceContact>(section.Contacts);
        for (var i = 1; i < section.Pieces.Count; i++)
        {
            var last = pieces[^1];
            var next = section.Pieces[i];
            var joint = section.Contacts[last.End].Sources;
            if (last.End != next.Start || !last.Sources.IsSameAs(next.Sources) ||
                last.Sources.First.Witness.Edge is null || last.Sources.Second.Witness.Edge is null ||
                joint.First.Witness.Vertex.HasValue || joint.Second.Witness.Vertex.HasValue ||
                joint.First.RunsAlongSeam || joint.Second.RunsAlongSeam)
            {
                pieces.Add(next);
                continue;
            }

            pieces[^1] = last with { Interval = new(last.Interval.Min, next.Interval.Max), End = next.End };
            contacts.Remove(last.End);
        }

        return section with { Pieces = pieces, Contacts = contacts };
    }
}
