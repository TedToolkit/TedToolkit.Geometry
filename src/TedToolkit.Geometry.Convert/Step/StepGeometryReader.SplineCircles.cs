// Adapts solidcore-step/src/topology/swept.rs::spline_circle and on_circle,
// and the curve coefficients in solidcore-kernel/src/eval/sphere.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    // Failure declines only the analytic label. The authored B-spline
    // remains the profile, including its own parameter and trim clock.
    private static bool TryProveStoredCircle(BSplineCurve spline, out Circle3d circle, out double sweptAngle)
    {
        circle = default;
        sweptAngle = 0;
        if (spline.Weights.IsEmpty || spline.Degree > 16)
            return false;
        try
        {
            return TryMeasureStoredCircle(spline, out circle, out sweptAngle);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryMeasureStoredCircle(BSplineCurve spline, out Circle3d circle, out double sweptAngle)
    {
        const int samples = 64;
        circle = default;
        sweptAngle = 0;
        var domain = new ParameterInterval(spline.DomainStart, spline.DomainEnd);
        if (!Circle3d.TryCreateThroughPoints(At(0), At(1d / 3), At(2d / 3), out circle))
            return false;
        var frame = circle.Frame;
        var radius = circle.Radius;
        var low = At(0);
        var high = low;
        var last = 0d;
        for (var i = 0; i <= samples; i++)
        {
            var point = At(i / (double)samples);
            if (!point.IsFinite)
                return false;
            low = new(Math.Min(low.X, point.X), Math.Min(low.Y, point.Y), Math.Min(low.Z, point.Z));
            high = new(Math.Max(high.X, point.X), Math.Max(high.Y, point.Y), Math.Max(high.Z, point.Z));
            var local = frame.ToLocal(point);
            var angle = Math.Atan2(local.Y, local.X);
            var step = AngleDifference(angle, last);
            if (!(step >= -1e-9 && step < Math.PI))
                return false;
            sweptAngle += step;
            last = angle;
        }

        // The stations establish extent and direction. Membership is a
        // statement about every polynomial piece, including tiny knot spans.
        var size = high.OffsetFrom(low).Length;
        if (!(size > 0 && double.IsFinite(size)) || !OnStoredCircle(spline, circle, 1e-9 * size, domain))
            return false;

        // A line with a barely resolved bow can pass a sphere test against
        // a huge circle through its rounded sites. Require a visible sagitta.
        var sine = Math.Sin(.25 * Math.Min(sweptAngle, Math.PI));
        return 2 * radius * (sine * sine) > 1e-6 * size;

        Point3d At(double fraction) => spline.Evaluate(domain.Evaluate(fraction),
            fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
    }

    private static bool OnStoredCircle(BSplineCurve spline, Circle3d circle, double reach, ParameterInterval domain)
    {
        var center = circle.Center;
        var axis = circle.Frame.ZAxis;
        var origin = center.OffsetFrom(default).Length;
        var least = double.PositiveInfinity;
        var largest = 0d;
        var farthest = 0d;
        for (var i = 0; i < spline.ControlPoints.Length; i++)
        {
            var point = spline.ControlPoints[i];
            var weight = spline.Weights[i];
            var length = point.OffsetFrom(default).Length;
            var planeGap = Math.Abs(point.OffsetFrom(center).Dot(axis));
            if (!(weight > 0 && double.IsFinite(weight) && double.IsFinite(length) &&
                planeGap <= reach + CertifiedGeometry.Gamma(8) * (length + origin)))
                return false;
            least = Math.Min(least, weight);
            largest = Math.Max(largest, weight);
            farthest = Math.Max(farthest, length);
        }

        var within = reach + CertifiedGeometry.Gamma(3) * farthest * (largest / least);
        var relative = within / circle.Radius * (least / largest) * (least / largest);
        if (!double.IsFinite(relative))
            return false;

        var active = spline.IsClamped ? spline : spline.Extract(domain);
        var parts = active.GetBezierSpans();
        var degree = active.Degree;
        var insertions = (long)parts.Length * degree + 1 - active.ControlPoints.Length;
        if (parts.Length == 0 || insertions < 0 || insertions > int.MaxValue / 6)
            return false;
        var scale = 0d;
        var weightScale = 0d;
        for (var i = 0; i < active.ControlPoints.Length; i++)
        {
            var a = active.ControlPoints[i];
            var w = active.Weights.IsEmpty ? 1 : active.Weights[i];
            scale = Math.Max(scale, w * Math.Max(Math.Abs(a.X), Math.Max(Math.Abs(a.Y), Math.Abs(a.Z))));
            weightScale = Math.Max(weightScale, w);
        }
        var maximum = 0d;
        foreach (var part in parts)
        {
            if (part.Weights.IsEmpty)
                maximum = Math.Max(maximum, 1);
            foreach (var w in part.Weights)
                maximum = Math.Max(maximum, w);
        }
        var allowance = relative * (circle.Radius * maximum) * (circle.Radius * maximum);
        var round = CertifiedGeometry.Gamma(6 * (int)insertions);
        if (!double.IsFinite(allowance) || !double.IsFinite(scale))
            return false;
        foreach (var part in parts)
            if (!OnStoredSphere(part, center, circle.Radius, allowance, round * scale, round * weightScale))
                return false;
        return true;
    }

    // The product of Bernstein basis functions B_i^p B_j^p contributes
    // C(p,i) C(p,j) / C(2p,i+j) to coefficient i+j. Certify every coefficient
    // of |H − C W|² − R² W² including the errors of knot insertion.
    private static bool OnStoredSphere(BSplineCurve piece, Point3d center, double radius,
        double allowance, double controlError, double weightError)
    {
        var p = piece.Degree;
        Span<(Vector3d H, Vector3d Error, double Weight)> poles = stackalloc (Vector3d, Vector3d, double)[p + 1];
        for (var i = 0; i <= p; i++)
        {
            var point = piece.ControlPoints[i];
            var w = piece.Weights.IsEmpty ? 1 : piece.Weights[i];
            var (x, ex) = Shift(point.X, center.X, w);
            var (y, ey) = Shift(point.Y, center.Y, w);
            var (z, ez) = Shift(point.Z, center.Z, w);
            poles[i] = (new(x, y, z), new(ex, ey, ez), w);
        }
        var squared = radius * radius;
        for (var k = 0; k <= 2 * p; k++)
        {
            var residual = 0d;
            var propagated = 0d;
            var magnitude = 0d;
            var lo = Math.Max(0, k - p);
            var hi = Math.Min(k, p);
            for (var i = lo; i <= hi; i++)
            {
                var a = poles[i];
                var b = poles[k - i];
                var weight = squared * a.Weight * b.Weight;
                var factor = Choose(p, i) * Choose(p, k - i);
                var productError = squared * weightError * (a.Weight + b.Weight + weightError);
                var left = Absolute(a.H);
                var right = Absolute(b.H);
                residual += factor * (a.H.Dot(b.H) - weight);
                propagated += factor * (a.Error.Dot(right) + left.Dot(b.Error) + a.Error.Dot(b.Error) + productError);
                magnitude += factor * (left.Dot(right) + Math.Abs(weight));
            }
            var denominator = Choose(2 * p, k);
            var operations = 8 + 8 * (2 * p) + hi - lo + 1;
            var value = residual / denominator;
            var error = (propagated + CertifiedGeometry.Gamma(operations) * magnitude) / denominator *
                (1 + CertifiedGeometry.Gamma(2));
            if (!double.IsFinite(value) || !double.IsFinite(error + allowance) || Math.Abs(value) > error + allowance)
                return false;
        }
        return true;

        (double Shifted, double Error) Shift(double coordinate, double origin, double weight)
        {
            var h = coordinate * weight;
            var c = origin * weight;
            var error = controlError + Math.Abs(origin) * weightError + CertifiedGeometry.Gamma(2) * (Math.Abs(h) + Math.Abs(c));
            return (h - c, error);
        }

        static Vector3d Absolute(Vector3d v) => new(Math.Abs(v.X), Math.Abs(v.Y), Math.Abs(v.Z));

        static double Choose(int n, int k)
        {
            var value = 1d;
            for (var i = 1; i <= k; i++)
                value = value * (n - k + i) / i;
            return value;
        }
    }
}
