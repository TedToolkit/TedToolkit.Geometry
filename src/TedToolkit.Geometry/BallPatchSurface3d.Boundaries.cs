// Adapts curve_on_sphere in SolidCore's eval/sphere.rs. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BallPatchSurface3d
{
    /// <summary>Tests whether the complete active form of a spline curve lies on this patch's sphere.</summary>
    /// <param name="curve">The authored spatial spline with positive weights, when rational.</param>
    /// <returns>True when every span satisfies the sphere equation within the relative tolerance and arithmetic error.</returns>
    /// <remarks>The certificate checks Bernstein coefficients over the whole curve. A face can use only part of that form.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    public bool IsCurveOnSphere(ICurve3d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (curve is HomogeneousBSplineCurve homogeneous)
        {
            foreach (var point in homogeneous.ControlPoints)
                if (!(point.Weight > 0))
                    return false;
        }
        else if (curve is not BSplineCurve)
        {
            return false;
        }

        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!CertifiedCurveSegments.TryReadProfile(curve, range, out var segments))
            return false;
        foreach (var segment in segments)
            if (!IsSpanOnSphere(segment, Label))
                return false;
        return true;
    }

    private static bool IsSpanOnSphere(RoundedSplineControl[] controls, BallPatchLabel sphere)
    {
        var x = new Interval[controls.Length];
        var y = new Interval[controls.Length];
        var z = new Interval[controls.Length];
        var radius = new Interval[controls.Length];
        var largestRadius = 0d;
        var scale = Math.ScaleB(1, -1022);
        for (var i = 0; i < controls.Length; i++)
        {
            var point = controls[i];
            x[i] = point.X - sphere.Center.X * point.Weight;
            y[i] = point.Y - sphere.Center.Y * point.Weight;
            z[i] = point.Z - sphere.Center.Z * point.Weight;
            radius[i] = sphere.Radius * point.Weight;
            largestRadius = Math.Max(largestRadius, radius[i].Magnitude);
            scale = Math.Max(scale, Math.Max(x[i].Magnitude, Math.Max(y[i].Magnitude, z[i].Magnitude)));
        }
        scale = Math.Max(scale, largestRadius);
        if (!double.IsFinite(scale) || largestRadius <= 0)
            return false;

        for (var i = 0; i < controls.Length; i++)
        {
            x[i] /= scale;
            y[i] /= scale;
            z[i] /= scale;
            radius[i] /= scale;
        }
        var xx = RoundedBernstein.Product(x, x);
        var yy = RoundedBernstein.Product(y, y);
        var zz = RoundedBernstein.Product(z, z);
        var rr = RoundedBernstein.Product(radius, radius);
        var limit = ((Interval)largestRadius / scale).Square() * SphereRelativeTolerance;
        for (var i = 0; i < xx.Length; i++)
        {
            // The enclosure supplies the forward error allowance for this coefficient.
            var residual = xx[i] + yy[i] + zz[i] - rr[i];
            if (!double.IsFinite(residual.Magnitude) || residual.Low > limit.High || residual.High < -limit.High)
                return false;
        }
        return true;
    }
}
