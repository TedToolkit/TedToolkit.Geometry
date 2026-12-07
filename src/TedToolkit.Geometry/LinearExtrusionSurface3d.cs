// Adapts STEP extrusion evaluation in SolidCore's solidcore-step/src/eval.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A surface swept by translating a spatial curve along a fixed vector.</summary>
public sealed partial class LinearExtrusionSurface3d : ISurface3d
{
    /// <summary>Creates an extrusion with the profile parameter in U and the translation parameter in V.</summary>
    /// <param name="profile">The generating curve evaluated in its original units.</param>
    /// <param name="translationPerUnit">The displacement for a unit increase in V.</param>
    /// <exception cref="ArgumentNullException">The profile is null.</exception>
    /// <exception cref="ArgumentException">The displacement is zero or nonfinite, or the profile exceeds the nesting limit.</exception>
    public LinearExtrusionSurface3d(ICurve3d profile, Vector3d translationPerUnit)
    {
        ArgumentNullException.ThrowIfNull(profile);
        GeometryDepth = GeometryNesting.Include(profile, nameof(profile));
        if (!translationPerUnit.IsFinite || translationPerUnit == default)
            throw new ArgumentException("The extrusion needs a finite nonzero translation.", nameof(translationPerUnit));
        Profile = profile;
        TranslationPerUnit = translationPerUnit;
    }

    /// <summary>The generating curve at V equal to zero.</summary>
    public ICurve3d Profile { get; }

    internal int GeometryDepth { get; }

    /// <summary>The displacement for a unit increase in V.</summary>
    public Vector3d TranslationPerUnit { get; }

    /// <summary>Builds an exact spline on a finite part of the extrusion.</summary>
    /// <param name="domain">The original profile interval in U and translation interval in V.</param>
    /// <returns>A tensor-product spline with the same parameters.</returns>
    /// <remarks>The exact forms cover lines, polylines, parabolas, cubic Hermite curves, and B-splines.
    /// A homogeneous B-spline must have one strict weight sign and finite Cartesian controls.
    /// Use <see cref="ToMappedSplineForm"/> when the exact spline uses a different parameterization.</remarks>
    /// <exception cref="ArgumentException">The profile has an interior position break.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval is invalid or U is outside its profile.</exception>
    /// <exception cref="NotSupportedException">The profile has no supported spline in its original parameters.</exception>
    /// <exception cref="ArithmeticException">The control net exceeds the finite range.</exception>
    public BSplineSurface ToSplineForm(Bounds2d domain)
    {
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)) ||
            domain.Min.X < Profile.DomainStart || domain.Max.X > Profile.DomainEnd)
            throw new ArgumentOutOfRangeException(nameof(domain));

        var profile = TryReadSplineProfile(domain.U) ??
            throw new NotSupportedException($"The extrusion profile {Profile.GetType().Name} has no supported exact spline form.");
        return BSplineSurface.CreateParameterizedExtrusion(profile, TranslationPerUnit, domain.V);
    }

    private BSplineCurve? TryReadSplineProfile(ParameterInterval interval) =>
        Profile switch
        {
            BSplineCurve spline => spline.Extract(interval),
            HomogeneousBSplineCurve homogeneous when homogeneous.TryToBSplineCurve(out var spline) => spline.Extract(interval),
            HermiteCurve3d hermite => hermite.ToBSplineCurve().Extract(interval),
            Polyline3d polyline => polyline.ToBSplineCurve().Extract(interval),
            Parabola3d parabola => parabola.WithDomain(interval).ToBSplineCurve(),
            LineSegment3d segment => segment.ToBSplineCurve(interval),
            Line3d line => new BSplineCurve(1, [line.Evaluate(interval.Min), line.Evaluate(interval.Max)],
                [interval.Min, interval.Min, interval.Max, interval.Max]),
            _ => null,
        };

    /// <inheritdoc />
    public Point3d Evaluate(double u, double v)
    {
        CheckParameters(u, v);
        return Translate(Profile.Evaluate(u), v);
    }

    /// <inheritdoc />
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
    {
        var jet = EvaluateJet(u, v);
        return (jet.Position, jet.DerivativeU, jet.DerivativeV);
    }

    internal SurfaceDerivatives3d EvaluateJet(double u, double v, SplineKnotSide profileSide = SplineKnotSide.Right)
    {
        CheckParameters(u, v);
        var jet = Profile.EvaluateJet(u, profileSide);
        return new(Translate(jet.Position, v), jet.FirstDerivative, TranslationPerUnit, jet.SecondDerivative, default, default);
    }

    private void CheckParameters(double u, double v)
    {
        if (!double.IsFinite(u) ||
            (Profile is not (Circle3d or Ellipse3d) && (u < Profile.DomainStart || u > Profile.DomainEnd)))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!double.IsFinite(v))
            throw new ArgumentOutOfRangeException(nameof(v));
    }

    private Point3d Translate(Point3d point, double v)
    {
        var translated = new Point3d(Math.FusedMultiplyAdd(v, TranslationPerUnit.X, point.X),
            Math.FusedMultiplyAdd(v, TranslationPerUnit.Y, point.Y), Math.FusedMultiplyAdd(v, TranslationPerUnit.Z, point.Z));
        if (!translated.IsFinite)
            throw new ArithmeticException("The extruded point exceeds the finite coordinate range.");
        return translated;
    }
}
