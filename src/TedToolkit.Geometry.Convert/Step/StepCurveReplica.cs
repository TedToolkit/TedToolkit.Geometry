namespace TedToolkit.Geometry.Convert.Step;

/// <summary>A STEP curve replica evaluated in the same parameter domain as its parent.</summary>
public sealed class StepCurveReplica : ICurve3d
{
    private readonly double _scale;

    internal StepCurveReplica(ICurve3d parent, Transform3d transform, double scale)
    {
        Parent = parent;
        Transform = transform;
        _scale = scale;
    }

    /// <summary>Gets the referenced parent curve.</summary>
    public ICurve3d Parent { get; }

    /// <summary>Gets the similarity that maps the parent to the replica, including any reflection.</summary>
    public Transform3d Transform { get; }

    internal double UniformScale => _scale;

    /// <inheritdoc />
    public double DomainStart => Parent.DomainStart;

    /// <inheritdoc />
    public double DomainEnd => Parent.DomainEnd;

    /// <inheritdoc />
    /// <exception cref="ArithmeticException">The transformed point is nonfinite.</exception>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        MapPoint(Parent.Evaluate(parameter, side));

    /// <inheritdoc />
    /// <exception cref="ArithmeticException">The transformed point or a derivative is nonfinite.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
    {
        var jet = Parent.EvaluateJet(parameter, side);
        return new(MapPoint(jet.Position), MapDerivative(jet.FirstDerivative), MapDerivative(jet.SecondDerivative),
            jet.ThirdDerivative is { } third ? MapDerivative(third) : null);
    }

    internal Point3d ToParent(Point3d point)
    {
        var offset = point.OffsetFrom(Transform.Origin);
        return new(offset.Dot(Transform.XAxis.Divide(_scale)) / _scale,
            offset.Dot(Transform.YAxis.Divide(_scale)) / _scale, offset.Dot(Transform.ZAxis.Divide(_scale)) / _scale);
    }

    internal double ToParentDistance(double distance) => distance / _scale;

    private Point3d MapPoint(Point3d point)
    {
        var mapped = Transform.Transform(point);
        return mapped.IsFinite ? mapped : throw new ArithmeticException("The replica point exceeds the finite coordinate range.");
    }

    private Vector3d MapDerivative(Vector3d vector)
    {
        var mapped = Transform.Transform(vector);
        return mapped.IsFinite ? mapped : throw new ArithmeticException("A replica derivative exceeds the finite coordinate range.");
    }
}
