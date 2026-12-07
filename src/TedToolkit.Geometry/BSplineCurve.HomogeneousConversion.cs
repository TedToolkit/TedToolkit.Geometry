namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Copies the control net in homogeneous coordinates, using weight one for a polynomial curve.</summary>
    /// <exception cref="ArithmeticException">A weighted coordinate exceeds the available precision.</exception>
    public HomogeneousBSplineCurve ToHomogeneousCurve()
    {
        var controls = new HomogeneousPoint3d[_controlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = HomogeneousPoint3d.FromCartesian(_controlPoints[i], _weights.Length == 0 ? 1 : _weights[i]);
        return new(Degree, controls, _knots);
    }
}
