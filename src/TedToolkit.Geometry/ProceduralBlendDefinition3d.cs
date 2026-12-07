namespace TedToolkit.Geometry;

/// <summary>A seeded blend between two supports, evaluated in the leader and section parameters.</summary>
/// <remarks>The supports and curves must remain stable while retained.</remarks>
public abstract class ProceduralBlendDefinition3d : ISurface3d
{
    internal virtual PlanarRoundChart? PlanarRound => null;

    private protected ProceduralBlendDefinition3d(RollingBallSupport first, RollingBallSupport second, ICurve3d leader,
        ICurve2d firstSeed, ICurve2d secondSeed, ParameterInterval u, double tolerance)
    {
        GeometryDepth = Math.Max(GeometryNesting.Include(first.Surface, nameof(first)), GeometryNesting.Include(second.Surface, nameof(second)));
        GeometryDepth = Math.Max(GeometryDepth, GeometryNesting.Include(leader, nameof(leader)));
        GeometryDepth = Math.Max(GeometryDepth, GeometryNesting.Include(firstSeed, nameof(firstSeed)));
        GeometryDepth = Math.Max(GeometryDepth, GeometryNesting.Include(secondSeed, nameof(secondSeed)));
        First = first;
        Second = second;
        Leader = leader;
        FirstSeed = firstSeed;
        SecondSeed = secondSeed;
        Domain = new(u, new(0, 1));
        Tolerance = tolerance;
    }

    /// <summary>Gets the first support and its signed offset. With a radius law only the sign is used.</summary>
    public RollingBallSupport First { get; }

    /// <summary>Gets the second support and its signed offset. With a radius law only the sign is used.</summary>
    public RollingBallSupport Second { get; }

    /// <summary>Gets the leader whose point and tangent define each station plane.</summary>
    public ICurve3d Leader { get; }

    /// <summary>Gets the first support's initial contact parameters as a function of the leader parameter.</summary>
    public ICurve2d FirstSeed { get; }

    /// <summary>Gets the second support's initial contact parameters as a function of the leader parameter.</summary>
    public ICurve2d SecondSeed { get; }

    /// <summary>Gets the common curve interval in U and [0, 1] in V.</summary>
    public Bounds2d Domain { get; }

    /// <summary>Gets the model-space tolerance used to solve the contacts.</summary>
    public double Tolerance { get; }

    internal int GeometryDepth { get; }

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside the closed domain.</exception>
    /// <exception cref="ArithmeticException">The contacts or section cannot be evaluated at this station.</exception>
    public Point3d Evaluate(double u, double v) => Evaluate(u, v, SplineKnotSide.Right);

    /// <summary>Evaluates a point on the requested side of a station.</summary>
    /// <param name="u">The leader parameter inside the common curve interval.</param>
    /// <param name="v">The section parameter on [0, 1].</param>
    /// <param name="side">The side used at a joint. An endpoint uses the in-domain side.</param>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The contacts or section cannot be evaluated at this station.</exception>
    public abstract Point3d Evaluate(double u, double v, SplineKnotSide side);

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside the closed domain.</exception>
    /// <exception cref="ArithmeticException">The contacts, section, or required derivatives cannot be evaluated.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        EvaluateWithDerivatives(u, v, SplineKnotSide.Right);

    /// <summary>Evaluates a point and the first partials on the requested side of a station.</summary>
    /// <param name="u">The leader parameter inside the common curve interval.</param>
    /// <param name="v">The section parameter on [0, 1].</param>
    /// <param name="side">The side used at a joint. An endpoint uses the in-domain side.</param>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The contacts, section, or required derivatives cannot be evaluated.</exception>
    public abstract (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(
        double u, double v, SplineKnotSide side);

    /// <summary>Evaluates the point and analytic first and second partials in the definition chart.</summary>
    /// <param name="u">The leader parameter.</param>
    /// <param name="v">The section parameter.</param>
    /// <param name="jet">The point and partials on success.</param>
    /// <param name="side">The side at a leader station joint.</param>
    /// <returns>Whether the definition and its support derivatives determine a finite analytic jet.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or side is invalid.</exception>
    public bool TryEvaluateJet(double u, double v, out SurfaceDerivatives3d jet, SplineKnotSide side = SplineKnotSide.Right)
    {
        try
        {
            return ExactRoundBuilder.TryEvaluateBlendJet(this, u, v, side, continueSection: false, out jet);
        }
        catch (ArithmeticException)
        {
            jet = default;
            return false;
        }
    }
}
