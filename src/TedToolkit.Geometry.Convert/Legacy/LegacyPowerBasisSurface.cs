namespace TedToolkit.Geometry.Convert;

/// <summary>A power-basis surface with the knot metadata and derivative orders from its archive.</summary>
public sealed class LegacyPowerBasisSurface : ISurface3d
{
    private readonly double[] _knotsU;
    private readonly double[] _knotsV;

    internal LegacyPowerBasisSurface(PowerBasisSurface3d polynomial, int derivativeDegreeU, int derivativeDegreeV,
        double[] knotsU, double[] knotsV, ulong knotType)
    {
        Polynomial = polynomial;
        DerivativeDegreeU = derivativeDegreeU;
        DerivativeDegreeV = derivativeDegreeV;
        _knotsU = knotsU;
        _knotsV = knotsV;
        KnotType = knotType;
    }

    /// <summary>Gets the entire net of power-basis coefficients used for standalone point evaluation.</summary>
    public PowerBasisSurface3d Polynomial { get; }

    /// <summary>Gets the highest U coefficient index used by the archived derivative evaluator.</summary>
    public int DerivativeDegreeU { get; }

    /// <summary>Gets the highest V coefficient index used by the archived derivative evaluator.</summary>
    public int DerivativeDegreeV { get; }

    /// <summary>Gets the stored knot metadata in U.</summary>
    public ReadOnlySpan<double> KnotsU => _knotsU;

    /// <summary>Gets the stored knot metadata in V.</summary>
    public ReadOnlySpan<double> KnotsV => _knotsV;

    internal ulong KnotType { get; }

    /// <inheritdoc/>
    public Point3d Evaluate(double u, double v) => Polynomial.Evaluate(u, v);

    /// <inheritdoc/>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
    {
        var jet = Polynomial.EvaluateCore(u, v, DerivativeDegreeU, DerivativeDegreeV, order: 1);
        return (jet.Position, jet.DerivativeU, jet.DerivativeV);
    }

    internal SurfaceDerivatives3d EvaluateJet(double u, double v) =>
        Polynomial.EvaluateCore(u, v, DerivativeDegreeU, DerivativeDegreeV, order: 2);
}
