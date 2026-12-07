namespace TedToolkit.Geometry.Convert;

// A stored surface advertises the complete knot range. SolidCore continues its boundary
// spans through that range, while C# spline evaluation normally requires the active span.
internal sealed class LegacyUnclampedSurface(ISurface3d spline, Bounds2d active, Bounds2d natural) : ISurface3d
{
    internal ISurface3d Spline { get; } = spline;

    public Point3d Evaluate(double u, double v)
    {
        var net = GetNet(u, v);
        Span<double> basisU = stackalloc double[net.DegreeU + 1];
        Span<double> basisV = stackalloc double[net.DegreeV + 1];
        var startU = ReadPointBasis(net.KnotsU, u, basisU);
        var startV = ReadPointBasis(net.KnotsV, v, basisV);
        ScaledVector3d numerator = default;
        ScaledNumber weight = default;
        for (var i = 0; i < basisU.Length; i++)
        for (var j = 0; j < basisV.Length; j++)
        {
            var coefficient = ScaledNumber.From(basisU[i]).Multiply(ScaledNumber.From(basisV[j]));
            var control = net.Read(startU + i, startV + j, default);
            numerator = numerator.Add(control.Numerator.Scale(coefficient));
            weight = weight.Add(control.Weight.Multiply(coefficient));
        }
        if (weight.IsZero)
            throw new ArithmeticException("The surface has zero evaluated weight at these parameters.");
        var value = numerator.Scale(ScaledNumber.From(1).Divide(weight)).ToVector();
        if (!value.IsFinite)
            throw new ArithmeticException("The continued surface point exceeds the finite coordinate range.");
        return value.AsPoint();
    }

    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        EvaluateFirst(new(u, v), SplineKnotSide.Right);

    internal (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateFirst(Point2d uv, SplineKnotSide side)
    {
        if (uv.IsFinite && active.Contains(uv))
            return LegacySurfaceEvaluation.EvaluateFirst(Spline, uv, active, side);
        return CertifiedSplinePartials.ContinueBoundary(GetNet(uv.X, uv.Y), LegacySurfaceEvaluation.Clamp(natural, uv),
            includeDerivatives: true, side, side);
    }

    internal SurfaceDerivatives3d EvaluateJet(Point2d uv, SplineKnotSide side) =>
        uv.IsFinite && active.Contains(uv) ? SurfaceDifferentials.EvaluateJet(Spline, uv, side, side) :
            CertifiedSplinePartials.ContinueBoundaryJet(GetNet(uv.X, uv.Y), LegacySurfaceEvaluation.Clamp(natural, uv),
                order: 2, side, side);

    private CertifiedSplinePartials.Net GetNet(double u, double v)
    {
        if (!double.IsFinite(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!double.IsFinite(v))
            throw new ArgumentOutOfRangeException(nameof(v));
        return Spline is BSplineSurface cartesian
            ? new CertifiedSplinePartials.Net(cartesian)
            : new CertifiedSplinePartials.Net((HomogeneousBSplineSurface)Spline);
    }

    private static int ReadPointBasis(ReadOnlySpan<double> knots, double parameter, Span<double> basis)
    {
        var degree = basis.Length - 1;
        var end = knots.Length - basis.Length;
        // Native point evaluation selects the end control at either active endpoint,
        // even with unclamped knots. Its derivative path evaluates the polynomial span.
        if (parameter == knots[degree])
        {
            basis.Clear();
            basis[0] = 1;
            return 0;
        }
        if (parameter == knots[end])
        {
            basis.Clear();
            basis[^1] = 1;
            return end - basis.Length;
        }
        return SplineBasis.Evaluate(knots, parameter, basis, [], SplineKnotSide.Right);
    }
}
