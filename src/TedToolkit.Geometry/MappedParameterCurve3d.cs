namespace TedToolkit.Geometry;

internal sealed class MappedParameterCurve3d : ICurve3d
{
    internal MappedParameterCurve3d(ICurve3d source, ParameterInterval slice, ParameterInterval domain, bool reversed)
    {
        Source = source;
        Map = new(source, slice, domain, reversed);
    }

    internal ICurve3d Source { get; }
    internal CurveParameterMap Map { get; }

    public double DomainStart => Map.Target.Min;
    public double DomainEnd => Map.Target.Max;

    public Point3d Evaluate(double parameter, SplineKnotSide side) =>
        Source.Evaluate(Map.ToSource(parameter), GetSourceSide(parameter, side));

    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
    {
        var jet = Source.EvaluateJet(Map.ToSource(parameter), GetSourceSide(parameter, side));
        var scale = ScaledNumber.From(Map.Source.Length).Divide(ScaledNumber.From(Map.Target.Length));
        if (Map.Reversed)
            scale = scale with { Significand = -scale.Significand };
        var square = scale.Multiply(scale);
        var first = Scale(jet.FirstDerivative, scale);
        var second = Scale(jet.SecondDerivative, square);
        Vector3d? third = jet.ThirdDerivative is { } value
            ? Scale(value, square.Multiply(scale))
            : null;
        if (!first.IsFinite || !second.IsFinite || third is { IsFinite: false })
            throw new ArithmeticException("A parameter-scaled derivative exceeds the finite range.");
        return new(jet.Position, first, second, third);

        static Vector3d Scale(Vector3d vector, ScaledNumber factor) =>
            ScaledVector3d.From(vector).Scale(factor).ToVector();
    }

    internal SplineKnotSide GetSourceSide(double parameter, SplineKnotSide side)
    {
        if (!(DomainStart <= parameter && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        side = parameter == DomainStart ? SplineKnotSide.Right : parameter == DomainEnd ? SplineKnotSide.Left : side;
        if (!Map.Reversed)
            return side;
        return side == SplineKnotSide.Left ? SplineKnotSide.Right : SplineKnotSide.Left;
    }
}
