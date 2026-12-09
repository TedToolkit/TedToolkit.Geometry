// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the independent circular contacts in SolidCore gallery #1191.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal readonly record struct PairedTubeRimPlan(BrepEdgeId OuterRim, BrepFaceId OuterWall, BrepFaceId InnerWall,
        BrepFaceId Cap, BrepFaceId OppositeCap, BrepEdgeId OuterSeam, BrepEdgeId InnerSeam);

    internal PairedTubeRimPlan? PlanPairedTubeRims(BrepEdgeId first, double firstRadius, BrepEdgeId second,
        double secondRadius, double reach, CancellationToken cancellationToken)
    {
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (4, 6, 4, 6) ||
            !(reach > 0) || !IsManifoldSolid || GetCertifiedVolumeSign() != BrepVolumeSign.Positive ||
            !TryFindOutsideWall(out var outside, out var outer) ||
            ReadAxialBody(this, outer.Frame, reach, cancellationToken) is not { Walls: [var exterior, var inner] } tube ||
            exterior.Face != outside || GetFace(inner.Face).SurfaceLabel is not CylinderFaceLabel bore ||
            !HasAnnularCylinderChart(tube, exterior, outer, outward: true) ||
            !HasAnnularCylinderChart(tube, inner, bore, outward: false) ||
            !AxesAgreeForAnnularTube(outer.Frame, bore.Frame, inner.Band.Surface, reach) ||
            !BoundsWholeCapStation(tube.Lower, tube.Axis, reach) || !BoundsWholeCapStation(tube.Upper, tube.Axis, reach))
            return null;

        var outerBand = exterior.Band;
        var innerBand = inner.Band;
        var outerRim = outerBand.FarRim.Edge;
        var innerRim = innerBand.FarRim.Edge;
        var cap = tube.Upper.Face;
        var opposite = tube.Lower.Face;
        if (!Selected(outerRim, innerRim))
        {
            outerRim = outerBand.ContactRim.Edge;
            innerRim = innerBand.ContactRim.Edge;
            (cap, opposite) = (opposite, cap);
            if (!Selected(outerRim, innerRim))
                return null;
        }

        var outerRound = first == outerRim ? firstRadius : secondRadius;
        var innerRound = first == outerRim ? secondRadius : firstRadius;
        var zone = Math.Max(Tolerance, Math.Max(_faces.Max(face => face.Tolerance), _edges.Max(edge => edge.Tolerance)));
        var allowance = ((RoundedInterval)Math.Max(zone, reach)).TightMultiply(64).High;
        var height = ((RoundedInterval)tube.Upper.Height).TightSubtract(tube.Lower.Height);
        var annulus = ((RoundedInterval)outer.Radius).TightSubtract(outerRound)
            .TightSubtract(((RoundedInterval)bore.Radius).TightAdd(innerRound));
        // The two complete quarter-round meridians fit in disjoint radial intervals. Their
        // wall contacts also leave a nonzero band between each round and the opposite cap.
        if (!(outerRound > allowance && innerRound > allowance && annulus.Low > allowance &&
              height.TightSubtract(Math.Max(outerRound, innerRound)).Low > allowance) ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;

        return new(outerRim, outside, inner.Face, cap, opposite, outerBand.Seam, innerBand.Seam);

        bool Selected(BrepEdgeId outerEdge, BrepEdgeId innerEdge) =>
            first == outerEdge && second == innerEdge || first == innerEdge && second == outerEdge;
    }

    private bool BoundsWholeCapStation(AxialCap cap, Frame3d axis, double reach)
    {
        if (GetFace(cap.Face).ModeledDomain is not { } domain)
            return false;
        var origin = new RoundedVector3d(cap.Plane.Origin) - new RoundedVector3d(axis.Origin);
        var u = new RoundedVector3d(cap.Plane.AxisU);
        var v = new RoundedVector3d(cap.Plane.AxisV);
        var along = new RoundedVector3d(axis.ZAxis);
        // Axial height is affine on the cap chart. Its corner bounds cover the entire trim.
        return Fits(domain.U.Min, domain.V.Min) && Fits(domain.U.Min, domain.V.Max) &&
            Fits(domain.U.Max, domain.V.Min) && Fits(domain.U.Max, domain.V.Max);

        bool Fits(double s, double t) => (origin + u * s + v * t).Dot(along).TightSubtract(cap.Height).Magnitude <= reach;
    }

    internal Brep? CertifyPairedTubeBoreRail(BrepFaceId wall, BrepFaceId round, double reach, CancellationToken cancellationToken)
    {
        var face = GetFace(wall);
        if (face.Loops is not [var loopId] || face.ModeledDomain is not { } bounds)
            return null;
        var loop = GetLoop(loopId);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id || GetRadialEdgeUses(id) is not [var first, var second] ||
                first.Face != round && second.Face != round)
                continue;
            if (TryBoundEdgeTrimGap(id, reach, out _, cancellationToken))
                return this;

            var edge = GetEdge(id);
            var surface = face.NurbsForm;
            var range = edge.Interval;
            if (edge.StartVertex is null || edge.StartVertex != edge.EndVertex ||
                surface.DegreeU != 1 || surface.DegreeV <= 1 || bounds.V != surface.ActiveSurfaceBounds.V ||
                !TryReadAnnularWallGuide(trim.ParameterCurve, range, out var start, out var end) ||
                start.X != end.X || start.X != bounds.U.Min && start.X != bounds.U.Max)
                return null;

            var reverse = start.Y > end.Y;
            var from = reverse ? bounds.V.Max : bounds.V.Min;
            var to = reverse ? bounds.V.Min : bounds.V.Max;
            var roundoff = 8 * CertifiedGeometry.Gamma(3) * Math.Max(1, Math.Max(Math.Abs(from), Math.Abs(to)));
            if (!(Math.Abs(start.Y - from) <= roundoff && Math.Abs(end.Y - to) <= roundoff))
                return null;

            // The generated guide inherited the source chart's rounded endpoints. Pair the held
            // rail with the full exact modeled isocurve before replacing only this new guide.
            var iso = surface.CreateIsoCurveAtU(start.X).Reparameterize(range);
            if (!BoundAnnularWallPair(edge.Curve, iso, range, reverse, reach, cancellationToken))
                return null;
            var guide = BrepPrimitives.RingIsoTrim(new(start.X, from, 0), new(start.X, to, 0), range);
            var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
            trims[i] = trim with { ParameterCurve = guide };
            var loops = _loops.ToArray();
            loops[loopId.Index] = new(trims, loop.Vertex);
            var repaired = new Brep(_vertices, _edges, loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
            return repaired.TryBoundEdgeTrimGap(id, reach, out _, cancellationToken) ? repaired : null;
        }
        return null;
    }

    private bool TryFindOutsideWall(out BrepFaceId wall, out CylinderFaceLabel label)
    {
        wall = default;
        label = null!;
        var found = false;
        var count = 0;
        for (var i = 0; i < _faces.Length; i++)
        {
            if (_faces[i].SurfaceLabel is not CylinderFaceLabel cylinder)
                continue;
            count++;
            if (found && cylinder.Radius <= label.Radius)
                continue;
            wall = new(i);
            label = cylinder;
            found = true;
        }
        return found && count == 2;
    }
}
