// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the round shaft groove in SolidCore issue_3218_defeature_limits.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool IsConcaveRoundGroove(BrepFaceId id, GrooveRing lower, GrooveRing upper, Vector3d axis, double proof,
        CancellationToken cancellationToken)
    {
        var face = GetFace(id);
        var surface = face.Surface;
        if (surface is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: 9, ControlPointCountV: 5 } ||
            surface.Weights.IsEmpty || TryReadOffsetSplineSides(face) is not { } sides)
            return false;

        var lowerRim = sides.Single(side => side.Side == SurfaceBoundarySides.MinimumV).Trim;
        var upperRim = sides.Single(side => side.Side == SurfaceBoundarySides.MaximumV).Trim;
        var firstSeam = sides.Single(side => side.Side == SurfaceBoundarySides.MinimumU).Trim;
        var lastSeam = sides.Single(side => side.Side == SurfaceBoundarySides.MaximumU).Trim;
        if (lowerRim.Edge != lower.Edge || upperRim.Edge != upper.Edge ||
            firstSeam.Edge is not { } seam || lastSeam.Edge != seam || firstSeam.IsReversed == lastSeam.IsReversed ||
            GetRadialEdgeUses(seam) is not [var first, var last] || first.Face != id || last.Face != id)
            return false;
        foreach (var side in sides)
        {
            var edge = GetEdge(side.Trim.Edge!.Value);
            var curve = side.Trim.ParameterCurve;
            if (curve.DomainStart != edge.Interval.Min || curve.DomainEnd != edge.Interval.Max ||
                ReadPolynomialSplineSheetTrim(curve, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 })
                return false;
        }

        var radius = lower.Circle.Radius;
        var minor = Height(upper, lower, axis) / 2;
        if (!(minor > proof && radius - minor > proof))
            return false;
        var domain = surface.ActiveSurfaceBounds;
        var meridian = surface.CreateIsoCurveAtU(domain.U.Min);
        var offset = meridian.ControlPoints[0].OffsetFrom(lower.Circle.Center);
        if (!offset.Subtract(axis.Scale(offset.Dot(axis))).TryNormalizeDirection(out var radial))
            return false;
        var center = lower.Circle.Center.Along(axis, minor);
        var tubeCenter = center.Along(radial, radius);
        if (!Frame3d.TryCreate(tubeCenter, axis.Scale(-1), radial.Scale(-1), out var section) ||
            !HomogeneousBSplineCurve.TryMeasureConicSweep(meridian, section, minor, minor, out var span) ||
            Math.Abs(span - Math.PI) > Math.Min(1e-9, proof / minor))
            return false;

        // A positive half turn in this frame goes inward. Correspondence also fixes both rim stations
        // and the meridian clock. The other half of the same torus implicit cannot pass this check.
        var expectedMeridian = new CircularArc3d(new(section, minor), 0, Math.PI).ToBSplineCurve();
        if (!meridian.TryBoundCorrespondenceGap(domain.V, expectedMeridian, new(expectedMeridian.DomainStart, expectedMeridian.DomainEnd),
                out var meridianGap, cancellationToken: cancellationToken) || meridianGap > proof)
            return false;

        // Read the actual azimuthal direction from the stored bottom orbit. The two directions have
        // the same spatial locus but their parameter clocks and corresponding control nets differ.
        var orbit = surface.CreateIsoCurveAtV(domain.V.Min);
        var advance = orbit.ControlPoints[1].OffsetFrom(orbit.ControlPoints[0]).Dot(axis.Cross(radial));
        if (!(Math.Abs(advance) > proof) ||
            !Frame3d.TryCreateFromStep(center, axis.Scale(Math.Sign(advance)), radial, out var revolution))
            return false;
        var expected = BSplineSurface.CreateRevolutionSector(expectedMeridian, revolution, new(0, 360)).Reparameterize(domain);
        if (!surface.KnotsU.SequenceEqual(expected.KnotsU) || !surface.KnotsV.SequenceEqual(expected.KnotsV) ||
            !surface.Weights.SequenceEqual(expected.Weights) ||
            !surface.LiesOnAnalyticSupport(new TorusSurface3d(revolution, radius, minor)))
            return false;

        // With identical knots and positive weights the same nonnegative normalized basis applies
        // to both nets. The maximum displacement of corresponding controls bounds the entire patch.
        for (var i = 0; i < surface.ControlPoints.Length; i++)
            if (!CurveGapQueries.TryBoundPointDistance(surface.ControlPoints[i], expected.ControlPoints[i], out var gap) || gap > proof)
                return false;
        return true;
    }
}
