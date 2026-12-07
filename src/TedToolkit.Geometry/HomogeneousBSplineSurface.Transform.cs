namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineSurface
{
    internal HomogeneousBSplineSurface TransformAffine(Transform3d transform)
    {
        var points = new HomogeneousPoint3d[_controls.Length];
        var origin = transform.Origin.OffsetFrom(default);
        for (var i = 0; i < points.Length; i++)
        {
            var control = _controls[i];
            var numerator = transform.Transform(control.Numerator).Add(origin.Scale(control.Weight));
            if (!numerator.IsFinite)
                throw new ArithmeticException("A transformed homogeneous surface control exceeds the finite range.");
            points[i] = new(numerator, control.Weight);
        }
        return new(DegreeU, DegreeV, points, _knotsU, _knotsV);
    }
}
