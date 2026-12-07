using System.Collections.Immutable;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>One of the two representations of a STEP curve trim endpoint.</summary>
public abstract record StepTrimSelection
{
    private StepTrimSelection() { }

    /// <summary>The endpoint as a model-space point in millimeters.</summary>
    public sealed record Cartesian(Point3d Point) : StepTrimSelection;

    /// <summary>The endpoint in the basis curve's parameter units.</summary>
    public sealed record Parameter(double Value) : StepTrimSelection;
}

/// <summary>The preferred representation when both forms of a trim endpoint are present.</summary>
public enum StepTrimPreference
{
    /// <summary>Use the curve parameter when available.</summary>
    Unspecified,
    /// <summary>Prefer the Cartesian point.</summary>
    Cartesian,
    /// <summary>Prefer the curve parameter.</summary>
    Parameter,
}

/// <summary>A directed STEP curve interval with its original trim selections.</summary>
public sealed class StepTrimmedCurve : ICurve3d
{
    internal StepTrimmedCurve(ICurve3d basis, ParameterInterval interval, ImmutableArray<StepTrimSelection> trim1,
        ImmutableArray<StepTrimSelection> trim2, bool senseAgreement, StepTrimPreference preference)
    {
        Basis = basis;
        Interval = interval;
        Trim1 = trim1;
        Trim2 = trim2;
        SenseAgreement = senseAgreement;
        Preference = preference;
    }

    /// <summary>The curve from which the interval was taken.</summary>
    public ICurve3d Basis { get; }
    /// <summary>The increasing interval in the basis curve's parameter units.</summary>
    public ParameterInterval Interval { get; }
    /// <summary>The authored representations of the first trim point.</summary>
    public ImmutableArray<StepTrimSelection> Trim1 { get; }
    /// <summary>The authored representations of the second trim point.</summary>
    public ImmutableArray<StepTrimSelection> Trim2 { get; }
    /// <summary>Whether increasing parameters follow the basis curve's direction.</summary>
    public bool SenseAgreement { get; }
    /// <summary>The authored preference between Cartesian and parameter representations.</summary>
    public StepTrimPreference Preference { get; }
    /// <inheritdoc />
    public double DomainStart => Interval.Min;
    /// <inheritdoc />
    public double DomainEnd => Interval.Max;

    internal double MapParameter(double parameter) =>
        SenseAgreement ? parameter :
        parameter == Interval.Min ? Interval.Max :
        parameter == Interval.Max ? Interval.Min :
        Math.Clamp(Interval.Max - (parameter - Interval.Min), Interval.Min, Interval.Max);

    /// <inheritdoc />
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        Basis.Evaluate(MapParameter(parameter), BasisSide(parameter, side));

    /// <inheritdoc />
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
    {
        var jet = Basis.EvaluateJet(MapParameter(parameter), BasisSide(parameter, side));
        return SenseAgreement ? jet : jet with
        {
            FirstDerivative = jet.FirstDerivative.Scale(-1),
            ThirdDerivative = jet.ThirdDerivative?.Scale(-1),
        };
    }

    private SplineKnotSide BasisSide(double parameter, SplineKnotSide side)
    {
        if (!(DomainStart <= parameter && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        if (parameter == DomainStart)
            side = SplineKnotSide.Right;
        if (parameter == DomainEnd)
            side = SplineKnotSide.Left;
        return SenseAgreement ? side : side == SplineKnotSide.Left ? SplineKnotSide.Right : SplineKnotSide.Left;
    }
}

/// <summary>A rectangular STEP trim and the original evaluator of its basis surface.</summary>
/// <remarks>
/// Evaluation uses basis coordinates. The two corners and the orientation flags describe the bounded use of the surface.
/// </remarks>
public sealed class StepRectangularTrimmedSurface : ISurface3d
{
    internal StepRectangularTrimmedSurface(ISurface3d basis, Point2d firstCorner, Point2d secondCorner, bool uSense, bool vSense)
    {
        Basis = basis;
        FirstCorner = firstCorner;
        SecondCorner = secondCorner;
        USense = uSense;
        VSense = vSense;
    }

    /// <summary>The original surface evaluator.</summary>
    public ISurface3d Basis { get; }
    /// <summary>The first authored corner, normalized to the basis parameter units.</summary>
    public Point2d FirstCorner { get; }
    /// <summary>The second authored corner, normalized to the basis parameter units.</summary>
    public Point2d SecondCorner { get; }
    /// <summary>The STEP orientation flag along U.</summary>
    public bool USense { get; }
    /// <summary>The STEP orientation flag along V.</summary>
    public bool VSense { get; }
    /// <inheritdoc />
    public Point3d Evaluate(double u, double v) => Basis.Evaluate(u, v);
    /// <inheritdoc />
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        Basis.EvaluateWithDerivatives(u, v);
}
