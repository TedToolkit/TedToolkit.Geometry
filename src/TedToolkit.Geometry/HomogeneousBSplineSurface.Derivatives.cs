namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineSurface
{
    /// <summary>Evaluates the position and Cartesian partials through the requested total order, up to four.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="maxTotalOrder">The highest sum of U and V differentiation orders, from zero through four.</param>
    /// <param name="derivatives">The packed U-major partials with V varying fastest and position omitted. For order two the order is V, VV, U, UV, UU. Extra entries are left unchanged.</param>
    /// <param name="sideU">The side of an interior U knot. Endpoints use the in-domain side.</param>
    /// <param name="sideV">The side of an interior V knot. Endpoints use the in-domain side.</param>
    /// <returns>The evaluated Cartesian position.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, order, or knot side is invalid.</exception>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    /// <exception cref="ArithmeticException">The evaluated weight is zero or a result exceeds the finite range.</exception>
    public Point3d EvaluateDerivatives(double u, double v, int maxTotalOrder, Span<Vector3d> derivatives,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        if (maxTotalOrder is < 0 or > CertifiedSplinePartials.Order)
            throw new ArgumentOutOfRangeException(nameof(maxTotalOrder));
        var count = (maxTotalOrder + 1) * (maxTotalOrder + 2) / 2 - 1;
        if (derivatives.Length < count)
            throw new ArgumentException("The destination does not hold every requested partial.", nameof(derivatives));
        var net = new CertifiedSplinePartials.Net(this);
        SplineDirectionalNormal.ValidateQuery(net, u, v, 0, sideU, sideV);
        if (maxTotalOrder <= 2)
        {
            if (maxTotalOrder == 0)
                return EvaluatePointOnSpan(u, v, sideU, sideV);
            if (maxTotalOrder == 1)
            {
                var (point, du, dv) = EvaluateWithDerivatives(u, v, sideU, sideV);
                derivatives[0] = dv;
                derivatives[1] = du;
                return point;
            }
            var jet = EvaluateJet(u, v, sideU, sideV);
            derivatives[0] = jet.DerivativeV;
            derivatives[1] = jet.DerivativeVV;
            derivatives[2] = jet.DerivativeU;
            derivatives[3] = jet.DerivativeUV;
            derivatives[4] = jet.DerivativeUU;
            return jet.Position;
        }

        Span<CertifiedSplinePartials.Partial> partials = stackalloc CertifiedSplinePartials.Partial[CertifiedSplinePartials.Count];
        if (!CertifiedSplinePartials.TryEvaluate(net, new(u, v), sideU, sideV, partials, maxTotalOrder, certify: false))
            throw new ArithmeticException("The surface has zero evaluated weight at these parameters.");
        var position = partials[0].Value.ToVector();
        if (!position.IsFinite)
            throw new ArithmeticException("The projected surface point is outside the finite range.");
        var destination = 0;
        for (var i = 0; i <= maxTotalOrder; i++)
            for (var j = i == 0 ? 1 : 0; j <= maxTotalOrder - i; j++)
            {
                var partial = partials[CertifiedSplinePartials.Index(i, j)].Value.ToVector();
                if (!partial.IsFinite)
                    throw new ArithmeticException("A projected surface partial is outside the finite range.");
                derivatives[destination++] = partial;
            }
        return position.AsPoint();
    }

    private Point3d EvaluatePointOnSpan(double u, double v, SplineKnotSide sideU, SplineKnotSide sideV)
    {
        Span<ScaledNumber> values = stackalloc ScaledNumber[4];
        EvaluateControls(u, v, sideU, sideV, 0, values);
        return Project(values);
    }
}
