using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class SplineIntersectionControlProof
{
    internal bool ExcludesContact(Bounds2d domain, Point2d uv, AnalyticImplicitSupport equation, double tolerance) =>
        ExcludesContact(domain, new Bounds2d(uv), equation, tolerance);

    internal bool ExcludesContact(Bounds2d domain, Bounds2d bracket, AnalyticImplicitSupport equation, double tolerance)
    {
        // Restrict before projection. Positive weights place the whole bracket
        // in the hull of its projected poles. Work locally, since reconstructing
        // a world point first can round a macroscopic radial gap to zero.
        var controls = Restrict(domain, bracket)._controls;
        var pole = controls[0].Project();
        foreach (var control in controls.AsSpan(1))
        {
            var point = control.Project();
            pole = new(pole.X.Hull(point.X), pole.Y.Hull(point.Y), pole.Z.Hull(point.Z));
        }
        var frame = equation.Frame;
        var origin = new RoundedVector3d(DirectedDifference(_origin.X, frame.Origin.X),
            DirectedDifference(_origin.Y, frame.Origin.Y), DirectedDifference(_origin.Z, frame.Origin.Z));
        var band = new Interval(-tolerance, tolerance);
        var box = pole + origin + new RoundedVector3d(band, band, band);
        if (!box.IsFinite)
            return false;

        // The box contains the whole model-space tolerance ball. Invert the
        // authored axes with outward products rather than assuming a numerically
        // perfect rotation. Exclude a witness only if even this box misses.
        var ex = new RoundedVector3d(frame.XAxis);
        var ey = new RoundedVector3d(frame.YAxis);
        var ez = new RoundedVector3d(frame.ZAxis);
        var xy = ex.Cross(ey);
        var determinant = ez.Dot(xy);
        var z = box.Dot(xy).TightDivide(determinant);
        if (equation.Kind == AnalyticImplicitKind.Plane)
            return ExcludesZero(z);
        var x = box.Dot(ey.Cross(ez)).TightDivide(determinant);
        var y = box.Dot(ez.Cross(ex)).TightDivide(determinant);
        var radial = new RoundedVector3d(x, y, 0).ScaledLength();
        if (!radial.IsFinite || !z.IsFinite)
            return false;
        return equation.Kind switch
        {
            AnalyticImplicitKind.Cylinder => ExcludesZero(radial - equation.Radius),
            AnalyticImplicitKind.Sphere => ExcludesZero(new RoundedVector3d(x, y, z).ScaledLength() - equation.Radius),
            AnalyticImplicitKind.Cone => OutsideBothRadii(equation.Radius + z * equation.Slope),
            AnalyticImplicitKind.Torus => OutsideTube(radial - equation.Radius) && OutsideTube(radial + equation.Radius),
            _ => false,
        };

        bool OutsideBothRadii(Interval radius) => ExcludesZero(radial - radius) && ExcludesZero(radial + radius);

        bool OutsideTube(Interval offset) =>
            ExcludesZero(new RoundedVector3d(offset, z, 0).ScaledLength() - equation.MinorRadius);

        static bool ExcludesZero(Interval value) => value.IsFinite && (value.Low > 0 || value.High < 0);
    }
}
