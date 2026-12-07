// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the analytic cylinder-plane section from SolidCore's surface/cone/p3.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static SplineSurfaceIntersection? IntersectLabeledCylinderPlane(BrepFace face, Bounds2d faceDomain,
        PlanarSurface3d plane, Bounds2d planeDomain, double tolerance, bool cylinderFirst, CancellationToken cancellationToken)
    {
        if (face.SurfaceLabel is not CylinderFaceLabel { Radius: > 0 } cylinder || !double.IsFinite(cylinder.Radius) ||
            face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            !Frame3d.TryCreateOrthonormal(plane.Origin, plane.AxisU, plane.AxisV, out var planeFrame))
            return null;
        var support = face.Surface;
        var angularU = support.DegreeV == 1 && support.ControlPointCountV == 2;
        var natural = angularU ? support : support.SwapUV();
        if (natural.DegreeU != 2 || natural.DegreeV != 1 || natural.ControlPointCountV != 2 || natural.Weights.IsEmpty)
            return null;

        var axis = cylinder.Frame.ZAxis;
        var normal = planeFrame.ZAxis;
        var cosine = normal.Dot(axis);
        if (Math.Abs(cosine) <= CylinderParallelAngleTolerance)
            return null;
        var axial = natural.ActiveSurfaceBounds.V;
        var anchor = axial.Midpoint;
        var controls = natural.ControlPoints;
        var axialStep = controls[1].OffsetFrom(controls[0]);
        var shift = axis.Scale(axialStep.Dot(axis));
        if (!(shift.Length > 0 && shift.IsFinite))
            return null;
        var gap = 0d;
        var scale = 0d;
        for (var i = 0; i < controls.Length; i += 2)
        {
            if (natural.Weights[i] != natural.Weights[i + 1])
                return null;
            gap = Math.Max(gap, controls[i + 1].OffsetFrom(controls[i]).Subtract(shift).Length);
            scale = Math.Max(scale, Math.Max(controls[i].MaximumMagnitude, controls[i + 1].MaximumMagnitude));
        }
        if (!(gap <= Math.Min(tolerance / 16, CertifiedGeometry.Gamma(32) * scale)))
            return null;

        try
        {
            var angular = angularU ? faceDomain.U : faceDomain.V;
            var ring = natural.CreateIsoCurveAtV(anchor, angular);
            var basePoint = ring.Evaluate(ring.DomainStart);
            var baseHeight = basePoint.OffsetFrom(cylinder.Frame.Origin).Dot(axis);
            if (!ReadFrame(cylinder.Frame.Origin.Along(axis, baseHeight), cylinder.Frame, out var ringFrame) ||
                ConicSectionForm.FromSpline(new Circle3d(ringFrame, cylinder.Radius), ring) is null)
                return null;

            var centerHeight = plane.Origin.OffsetFrom(cylinder.Frame.Origin).Dot(normal) / cosine;
            var center = cylinder.Frame.Origin.Along(axis, centerHeight);
            if (!ReadSectionConic(cylinder, center, axis, normal, cosine, out var label))
                return null;
            var ruling = shift.Divide(axial.Length);
            var fitted = FitCylindricalRulingSection(ring, anchor, ruling, angularU, plane, normal, tolerance / 4);
            var cylinderTrim = fitted.CylinderParameters;
            var planeTrim = fitted.PlaneParameters;
            var arithmeticScale = scale + shift.Length + Math.Abs(centerHeight) + center.MaximumMagnitude +
                ruling.Length * axial.MaximumMagnitude;
            var cylinderBound = Math.BitIncrement(gap + CertifiedGeometry.Gamma(64) * arithmeticScale);
            if (!(cylinderBound <= tolerance / 4))
                return null;
            var faceRegion = new FaceUvRegion(support);
            var planeRegion = new FaceUvRegion(plane.CreatePatch(planeDomain));
            var cuts = faceRegion.FindCurveCuts(cylinderTrim, out var resolution, cancellationToken, faceDomain);
            var otherCuts = planeRegion.FindCurveCuts(planeTrim, out _, cancellationToken, planeDomain);
            var range = new ParameterInterval(ring.DomainStart, ring.DomainEnd);
            var stations = new List<double> { range.Min };
            foreach (var cut in cuts.Concat(otherCuts).Order())
                if (cut - stations[^1] > resolution && range.Max - cut > resolution)
                    stations.Add(cut);
            stations.Add(range.Max);

            var ranges = new List<ParameterInterval>();
            for (var i = 1; i < stations.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var span = new ParameterInterval(stations[i - 1], stations[i]);
                if (!Contains(At(span.Midpoint)))
                    continue;
                if (ranges.Count > 0 && ranges[^1].Max == span.Min)
                    ranges[^1] = new(ranges[^1].Min, span.Max);
                else
                    ranges.Add(span);
            }
            var curves = new List<SplineSurfaceIntersectionCurve>();
            foreach (var span in ranges)
            {
                var spatial = fitted.Curve.Extract(span);
                var onCylinder = cylinderTrim.Extract(span);
                var onPlane = planeTrim.Extract(span);
                curves.Add(cylinderFirst
                    ? new(spatial, onCylinder, onPlane, cylinderBound, fitted.PlaneLiftDeviationBound, SplineSectionKind.Crossing)
                    : new(spatial, onPlane, onCylinder, fitted.PlaneLiftDeviationBound, cylinderBound, SplineSectionKind.Crossing));
            }
            var points = new List<SurfaceIntersectionSample>();
            foreach (var parameter in stations)
            {
                if (ranges.Any(span => span.Contains(parameter)))
                    continue;
                var sample = At(parameter);
                if (Contains(sample))
                    points.Add(cylinderFirst ? sample : new(sample.Point, sample.SecondParameters, sample.FirstParameters));
            }
            return new(curves.ToArray(), points.ToArray(), [], [], null) { ConicSupport = label };

            SurfaceIntersectionSample At(double parameter)
            {
                var side = parameter == range.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
                var a = cylinderTrim.Evaluate(parameter, side);
                var b = planeTrim.Evaluate(parameter, side);
                return new(fitted.Curve.Evaluate(parameter, side), new(a.X, a.Y), new(b.X, b.Y));
            }

            bool Contains(SurfaceIntersectionSample at) =>
                faceDomain.Contains(at.FirstParameters, faceRegion.Resolution) &&
                planeDomain.Contains(at.SecondParameters, planeRegion.Resolution);
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    private static bool ReadSectionConic(CylinderFaceLabel cylinder, Point3d center, Vector3d axis, Vector3d normal, double cosine,
        out ICurve3d? label)
    {
        label = null;
        if (axis.Cross(normal).Length <= CertifiedGeometry.Gamma(8))
        {
            if (!ReadFrame(center, cylinder.Frame, out var circleFrame))
                return false;
            label = new Circle3d(circleFrame, cylinder.Radius);
            return true;
        }

        var major = axis.Subtract(normal.Scale(cosine));
        var radius = cylinder.Radius / Math.Abs(cosine);
        if (!double.IsFinite(radius) ||
            !Frame3d.TryCreateOrthonormal(center, major, normal.Cross(major).Scale(Math.CopySign(1, cosine)), out var frame))
            return false;
        label = new Ellipse3d(frame, radius, cylinder.Radius);
        return true;
    }

    private static bool ReadFrame(Point3d origin, Frame3d axes, out Frame3d frame) =>
        Frame3d.TryReadOrthonormalAxes(origin, axes.XAxis, axes.YAxis, out frame);
}
