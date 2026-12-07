// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Torus::create_offset_surface in surface/torus.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep OffsetToroidalFace(TorusSurface3d torus, Point3d point, Vector3d normal, double distance, DetachedOffsetLineage? lineage)
    {
        var face = _faces[0];
        var sides = TryReadOffsetSplineSides(face);
        var relative = point.OffsetFrom(torus.Frame.Origin);
        var radial = relative.Subtract(torus.Frame.ZAxis.Scale(relative.Dot(torus.Frame.ZAxis)));
        if (!radial.TryNormalizeDirection(out var direction))
            throw new NotSupportedException("The toroidal face has no regular radial direction.");
        var tube = relative.Subtract(direction.Scale(torus.MajorRadius));
        var radius = torus.MinorRadius + distance * Math.CopySign(1, normal.Dot(tube));
        var scale = radius / torus.MinorRadius;
        if (!(scale > TransformEffectiveZero))
            throw new InvalidOperationException("The offset collapses the torus's minor radius.");
        var form = face.NurbsForm;
        var hasSeam = _loops.Sum(loop => loop.Edges.Length) > _edges.Length;
        var offset = OffsetToroidalForm(form, torus, radius, hasSeam, sides is not null, out var collapsedSide);
        var label = face.SurfaceLabel is TorusFaceLabel stored ? stored with { MinorRadius = radius } :
            new TorusFaceLabel(torus.Frame, torus.MajorRadius, radius, torus.TubeStartRadians);
        if (collapsedSide == SurfaceBoundarySides.None && !HasSingularOffsetTrims())
            return ReplaceRegularOffsetChart(offset, label, sides);
        if (sides is null)
            throw new NotSupportedException("A toroidal offset that moves an axial boundary requires a full isoparametric loop.");
        return ReplaceOffsetSplineChart(offset, label, sides, collapsedSide, lineage);
    }

    internal static BSplineSurface OffsetToroidalForm(BSplineSurface form, TorusSurface3d torus, double offsetRadius,
        bool hasSeam, bool rectangularBoundary, out SurfaceBoundarySides collapsedSide)
    {
        var origin = torus.Frame.Origin;
        var axis = torus.Frame.ZAxis;
        var tolerance = Math.Max(1e-11 * Math.Max(torus.MajorRadius, torus.MinorRadius),
            CertifiedGeometry.Gamma(128) * origin.MaximumMagnitude);
        var axisRoundoff = CertifiedGeometry.Gamma(128) * Math.Max(Math.Max(torus.MajorRadius, offsetRadius), origin.MaximumMagnitude);
        var mayReachAxis = torus.MajorRadius - offsetRadius <= axisRoundoff;
        collapsedSide = SurfaceBoundarySides.None;
        var angularU = IsOrbit(form.CreateIsoCurveAtV(form.DomainV.Start), out var orbit, out var orbitRadius);
        if (!angularU && !IsOrbit(form.CreateIsoCurveAtU(form.DomainU.Start), out orbit, out orbitRadius))
            throw new NotSupportedException("The toroidal face has no identifiable angular spline basis.");

        var controls = form.ControlPoints.ToArray();
        var weights = form.Weights;
        var angularCount = angularU ? form.ControlPointCountU : form.ControlPointCountV;
        var sectionCount = angularU ? form.ControlPointCountV : form.ControlPointCountU;
        var angularStride = angularU ? form.ControlPointCountV : 1;
        var sectionStride = angularU ? 1 : form.ControlPointCountV;
        if (weights.IsEmpty || orbit.ControlPoints.Length != angularCount)
            throw new NotSupportedException("The toroidal rows must share a rational angular basis.");

        var spokes = new Vector3d[angularCount];
        for (var i = 0; i < angularCount; i++)
            spokes[i] = ProjectRadial(orbit.ControlPoints[i].OffsetFrom(origin)).Divide(orbitRadius);
        if (mayReachAxis && (hasSeam || rectangularBoundary &&
            (form.IsPeriodic(SurfaceParameterAxis.U) || form.IsPeriodic(SurfaceParameterAxis.V))))
        {
            var section = angularU ? form.CreateIsoCurveAtU(form.DomainU.Start) : form.CreateIsoCurveAtV(form.DomainV.Start);
            if (!spokes[0].TryNormalizeDirection(out var outward) ||
                !StaysOutsideToroidalAxis(section, outward, torus.MajorRadius, offsetRadius, tolerance))
                throw new NotSupportedException("The periodic offset face would touch or cross the torus axis.");
        }

        var scale = offsetRadius / torus.MinorRadius;
        for (var j = 0; j < sectionCount; j++)
        {
            var referenceIndex = j * sectionStride;
            var reference = controls[referenceIndex].OffsetFrom(origin);
            var height = reference.Dot(axis);
            var radius = ProjectRadial(reference).Dot(spokes[0]) / spokes[0].LengthSquared;
            var collapse = mayReachAxis && (j == 0 || j == sectionCount - 1) &&
                Math.Abs(Math.FusedMultiplyAdd(radius - torus.MajorRadius, scale, torus.MajorRadius)) <= axisRoundoff;
            var pole = collapse ? origin.Along(axis, height * scale) : default;
            if (collapse)
            {
                if (collapsedSide != SurfaceBoundarySides.None)
                    throw new NotSupportedException("The offset face would collapse both toroidal boundary circles.");
                collapsedSide = angularU
                    ? j == 0 ? SurfaceBoundarySides.MinimumV : SurfaceBoundarySides.MaximumV
                    : j == 0 ? SurfaceBoundarySides.MinimumU : SurfaceBoundarySides.MaximumU;
            }
            var rowWeight = weights[referenceIndex] / weights[0];
            for (var i = 0; i < angularCount; i++)
            {
                var first = i * angularStride;
                var index = first + referenceIndex;
                var vector = controls[index].OffsetFrom(origin);
                var radial = ProjectRadial(vector);
                var ratio = weights[index] / weights[first];
                if (!(Math.Abs(vector.Dot(axis) - height) <= tolerance &&
                    radial.Subtract(spokes[i].Scale(radius)).Length <= tolerance &&
                    Math.Abs(ratio - rowWeight) <= CertifiedGeometry.Gamma(32) * rowWeight))
                    throw new NotSupportedException("The toroidal net is not separable in its angular and section parameters.");

                // Scale each tube section from the associated control of the major circle.
                var center = origin.Along(spokes[i], torus.MajorRadius);
                controls[index] = collapse ? pole : center.Along(controls[index].OffsetFrom(center), scale);
            }
        }
        return BSplineSurface.CreateUnclamped(form.DegreeU, form.DegreeV, controls, form.KnotsU, form.KnotsV, weights);

        Vector3d ProjectRadial(Vector3d vector) => vector.Subtract(axis.Scale(vector.Dot(axis)));

        bool IsOrbit(BSplineCurve curve, out BSplineCurve boundary, out double radius)
        {
            boundary = curve;
            radius = 0;
            if (!curve.TryReadOffsetCircle(tolerance, out var circle, out _) ||
                circle.Frame.ZAxis.Cross(axis).Length > 1e-10 ||
                ProjectRadial(circle.Center.OffsetFrom(origin)).Length > tolerance)
                return false;
            radius = circle.Radius;
            return true;
        }
    }

    private static bool StaysOutsideToroidalAxis(BSplineCurve section, Vector3d outward, double majorRadius,
        double offsetRadius, double tolerance)
    {
        if (!section.TryReadOffsetCircle(tolerance, out var circle, out var sweep))
            return false;

        // The signed radius of the meridian attains its minimum at an endpoint or at the inward pole.
        var opposite = Math.Atan2(-outward.Dot(circle.Frame.YAxis), -outward.Dot(circle.Frame.XAxis));
        if (opposite < 0)
            opposite += Math.Tau;
        var minimum = opposite <= sweep + 1e-12 ? -1 : Math.Min(
            outward.Dot(circle.Frame.XAxis), circle.Evaluate(sweep).OffsetFrom(circle.Center).Dot(outward) / circle.Radius);
        return Math.FusedMultiplyAdd(offsetRadius, minimum, majorRadius) > tolerance;
    }
}
