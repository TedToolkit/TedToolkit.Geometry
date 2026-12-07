// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the profile hull and slab queries in curve/path.rs and the default loop normal in curve/curve/p3.rs.

namespace TedToolkit.Geometry;

public static partial class CurvePlanarity
{
    /// <summary>Checks whether a sweep profile lies in a plane perpendicular to the supplied direction.</summary>
    /// <param name="profile">The ordered lines, conics, and positive-weight splines defining the profile.</param>
    /// <param name="direction">The finite nonzero direction normal to the plane through the first control point.</param>
    /// <param name="relativeTolerance">The finite nonnegative distance tolerance as a ratio of profile size, with size at least one.</param>
    /// <returns>The certified comparison over the entire control hull. An empty or unsupported profile yields no.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArgumentException">The direction is invalid or a profile contains invalid spatial data.</exception>
    public static ToleranceVerdict CompareProfilePerpendicular(ReadOnlySpan<ICurve3d> profile, Vector3d direction,
        double relativeTolerance = 1e-9)
    {
        CertifiedGeometry.ValidateTolerance(relativeTolerance);
        if (!CertifiedGeometry.TryGetUnitDirection(direction, out var normal))
            throw new ArgumentException("A finite nonzero profile direction is required.", nameof(direction));
        var hull = new List<HullPoint>();
        if (!TryReadSweepProfile(profile, hull))
            return ToleranceVerdict.No;

        var origin = hull[0];
        var size = 0d;
        foreach (var point in hull)
        {
            var distance = CertifiedGeometry.Distance(point.Point, origin.Point);
            if (!double.IsFinite(distance.Value))
                return ToleranceVerdict.Undecided;
            var error = ControlError(point) + ControlError(origin);
            size = Math.Max(size, distance.Value - error * (1 + CertifiedGeometry.Gamma(2)));
        }
        var tolerance = relativeTolerance * Math.Max(size, 1) * (1 - CertifiedGeometry.Gamma(8));
        if (!double.IsFinite(tolerance))
            return ToleranceVerdict.Undecided;
        var verdict = ToleranceVerdict.Yes;
        foreach (var point in hull)
            verdict = CertifiedGeometry.And(verdict, DistanceFromProfilePlane(point, origin, normal).AtMost(tolerance));
        return verdict;
    }

    /// <summary>Checks whether a point lies outside a slab containing a sweep profile.</summary>
    /// <param name="profile">The ordered lines, conics, and positive-weight splines defining the profile.</param>
    /// <param name="point">The finite point to compare with the slab.</param>
    /// <param name="relativeTolerance">The finite nonnegative clearance as a ratio of profile size, with size at least one.</param>
    /// <returns>The certified comparison. An unsupported profile or one with no computable normal yields no.</returns>
    /// <remarks>The slab is perpendicular to the profile's sampled normal and encloses its entire control hull.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArgumentException">The profile is empty or the spatial data is invalid.</exception>
    public static ToleranceVerdict ComparePointOutsideProfileSlab(ReadOnlySpan<ICurve3d> profile, Point3d point,
        double relativeTolerance = 1e-9)
    {
        CertifiedGeometry.ValidateTolerance(relativeTolerance);
        if (profile.IsEmpty)
            throw new ArgumentException("At least one profile curve is required.", nameof(profile));
        if (!point.IsFinite)
            throw new ArgumentException("The comparison point must be finite.", nameof(point));
        var hull = new List<HullPoint>();
        var forms = new List<ICurve3d>(profile.Length);
        if (!TryReadSweepProfile(profile, hull, forms) || !TryGetSweepProfileNormal(forms, out var normal))
            return ToleranceVerdict.No;

        var origin = hull[0];
        var size = 0d;
        var halfWidth = 0d;
        foreach (var control in hull)
        {
            var distance = CertifiedGeometry.Distance(control.Point, origin.Point);
            var error = ControlError(control) + ControlError(origin);
            size = Math.Max(size, (distance.Value + distance.ErrorBound + error) * (1 + CertifiedGeometry.Gamma(2)));
            var height = DistanceFromProfilePlane(control, origin, normal);
            halfWidth = Math.Max(halfWidth, (height.Value + height.ErrorBound) * (1 + CertifiedGeometry.Gamma(2)));
        }
        var clearance = (relativeTolerance * Math.Max(1, size) + halfWidth) * (1 + CertifiedGeometry.Gamma(4));
        var target = DistanceFromProfilePlane(new(point, new RoundedVector3d(point)), origin, normal);
        var rounding = CertifiedGeometry.Gamma(1) * (target.Value + clearance);
        return new BoundedScalar(target.Value - clearance, target.ErrorBound + rounding).Above(0);
    }

    private static bool TryReadSweepProfile(ReadOnlySpan<ICurve3d> profile, List<HullPoint> hull, List<ICurve3d>? forms = null)
    {
        foreach (var curve in profile)
        {
            ICurve3d? form = curve switch
            {
                LineSegment3d or BSplineCurve or HomogeneousBSplineCurve => curve,
                CircularArc3d arc when arc.SweepAngle > 0 => arc.ToBSplineCurve(),
                EllipticalArc3d arc => arc.ToBSplineCurve(),
                Circle3d circle => circle.ToBSplineCurve(),
                Ellipse3d ellipse => ellipse.ToBSplineCurve(),
                _ => null,
            };
            if (form is null)
                return false;
            if (form is HomogeneousBSplineCurve homogeneous)
                foreach (var control in homogeneous.ControlPoints)
                    if (!(control.Weight > 0 && double.IsFinite(control.Weight)))
                        return false;
            ReadHull(form, hull);
            forms?.Add(form);
        }
        return hull.Count > 0;
    }

    internal static bool TryGetSweepProfileNormal(IReadOnlyList<ICurve3d> forms, out Vector3d normal)
    {
        var sum = default(Vector3d);
        var firstPoint = forms[0].Evaluate(forms[0].DomainStart);
        var firstChord = default(Vector3d);
        var previousChord = default(Vector3d);
        var closure = Line3d.EffectiveZero * (1 + firstPoint.OffsetFrom(default).MaximumMagnitude);
        for (var i = 0; i < forms.Count; i++)
        {
            var curve = forms[i];
            var count = curve switch
            {
                LineSegment3d => 1,
                BSplineCurve spline when spline.ControlPoints.Length == 2 => 1,
                HomogeneousBSplineCurve spline when spline.ControlPoints.Length == 2 => 1,
                _ => 5,
            };
            var start = curve.Evaluate(curve.DomainStart);
            for (var j = 1; j <= count; j++)
            {
                var end = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, (double)j / count));
                var chord = end.OffsetFrom(start);
                if (i == 0 && j == 1)
                    firstChord = chord;
                sum = sum.Add(previousChord.Cross(chord));
                if (i == forms.Count - 1)
                {
                    var gap = end.OffsetFrom(firstPoint);
                    if (Math.Abs(gap.X) + Math.Abs(gap.Y) + Math.Abs(gap.Z) < closure)
                        sum = sum.Add(chord.Cross(firstChord));
                }
                (start, previousChord) = (end, chord);
            }
        }
        return CertifiedGeometry.TryGetUnitDirection(sum, out normal);
    }

    private static BoundedScalar DistanceFromProfilePlane(HullPoint point, HullPoint origin, Vector3d normal)
    {
        var delta = point.Point.OffsetFrom(origin.Point);
        var value = Math.Abs(delta.Dot(normal));
        var gamma1 = CertifiedGeometry.Gamma(1);
        var bound = (2 * gamma1 + 2 * CertifiedGeometry.UnitComponentError + 2 * CertifiedGeometry.Gamma(3)) *
            delta.Length * (1 + CertifiedGeometry.Gamma(5));
        var controlError = ControlError(point) + ControlError(origin);
        // A nonzero dot product can round to zero even when all relative error terms underflow.
        return new(value, (bound + controlError) * (1 + CertifiedGeometry.Gamma(2)) + 8 * double.Epsilon);
    }

    private static double ControlError(HullPoint point)
    {
        if (point.Enclosure.IsPoint)
            return 0;
        return (point.Enclosure - new RoundedVector3d(point.Point)).Length().High;
    }
}
