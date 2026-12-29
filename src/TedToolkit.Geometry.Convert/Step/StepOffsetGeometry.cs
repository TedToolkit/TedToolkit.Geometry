namespace TedToolkit.Geometry.Convert.Step;

/// <summary>A STEP directional curve offset and its authored self-intersection flag.</summary>
public sealed class StepOffsetCurve : ICurve3d
{
    internal StepOffsetCurve(ICurve3d basis, Vector3d direction, double distance, bool? selfIntersects, ICurve3d geometry)
    {
        Basis = basis;
        ReferenceDirection = direction;
        Distance = distance;
        SelfIntersects = selfIntersects;
        Geometry = geometry;
    }

    /// <summary>The source curve of the offset.</summary>
    public ICurve3d Basis { get; }
    /// <summary>The unit STEP reference direction.</summary>
    public Vector3d ReferenceDirection { get; }
    /// <summary>The signed distance in millimeters.</summary>
    public double Distance { get; }
    /// <summary>The authored logical value, with null for unknown.</summary>
    public bool? SelfIntersects { get; }
    /// <summary>The kernel evaluator for the offset.</summary>
    public ICurve3d Geometry { get; }
    /// <inheritdoc />
    public double DomainStart => Geometry.DomainStart;
    /// <inheritdoc />
    public double DomainEnd => Geometry.DomainEnd;
    /// <inheritdoc />
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) => Geometry.Evaluate(parameter, side);
    /// <inheritdoc />
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) => Geometry.EvaluateJet(parameter, side);
}

/// <summary>A STEP surface offset that retains its originating surface and logical flag.</summary>
public sealed class StepOffsetSurface : ISurface3d
{
    internal StepOffsetSurface(ISurface3d basis, bool? selfIntersects, double distance, OffsetSurface3d geometry)
    {
        Basis = basis;
        SelfIntersects = selfIntersects;
        Distance = distance;
        Geometry = geometry;
    }

    /// <summary>The referenced surface, including authored trims.</summary>
    public ISurface3d Basis { get; }
    /// <summary>The authored logical value, with null for unknown.</summary>
    public bool? SelfIntersects { get; }
    /// <summary>The kernel evaluator for the offset, in the basis coordinates.</summary>
    public OffsetSurface3d Geometry { get; }
    /// <summary>The authored distance in millimeters along the STEP normal of <see cref="Basis"/>.</summary>
    public double Distance { get; }
    /// <inheritdoc />
    public Point3d Evaluate(double u, double v) => Geometry.Evaluate(u, v);
    /// <inheritdoc />
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        Geometry.EvaluateWithDerivatives(u, v);
}
