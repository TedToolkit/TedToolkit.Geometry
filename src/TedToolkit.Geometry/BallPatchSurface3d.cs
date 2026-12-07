// Adapts BallPatch and its exact offset in SolidCore's surface/ball_patch.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A rational spline patch with a certified spherical support.</summary>
/// <remarks>Point and derivative evaluation use the spline's original chart, including any collapsed boundary.</remarks>
public sealed partial class BallPatchSurface3d : ISurface3d
{
    // SolidCore eval/sphere.rs measures this tolerance against (radius * max weight)^2.
    private const double SphereRelativeTolerance = 1e-12;

    private BallPatchSurface3d(BSplineSurface spline, BallPatchLabel label)
    {
        Spline = spline;
        Label = label;
    }

    /// <summary>Gets the immutable spline carrying the bounded geometry and UV chart.</summary>
    public BSplineSurface Spline { get; }

    /// <summary>Gets the center and radius of the supporting sphere.</summary>
    public BallPatchLabel Label { get; }

    /// <summary>Certifies a rational spline against a supplied sphere.</summary>
    /// <param name="spline">The immutable, positive-weight rational support.</param>
    /// <param name="label">The finite center and positive radius to certify.</param>
    /// <param name="patch">The evaluated ball patch when the certificate succeeds.</param>
    /// <returns>True when the spline coefficients satisfy the sphere equation within the geometric tolerance and rounding allowance.</returns>
    /// <exception cref="ArgumentNullException">The spline is null.</exception>
    /// <exception cref="ArgumentException">The label is uninitialized.</exception>
    public static bool TryCreate(BSplineSurface spline, BallPatchLabel label, [NotNullWhen(true)] out BallPatchSurface3d? patch)
    {
        ArgumentNullException.ThrowIfNull(spline);
        if (label.Radius == 0)
            throw new ArgumentException("The sphere label requires a positive radius.", nameof(label));
        patch = spline.LiesOnBall(label, SphereRelativeTolerance) ? new(spline, label) : null;
        return patch is not null;
    }

    /// <inheritdoc/>
    public Point3d Evaluate(double u, double v) => Spline.Evaluate(u, v);

    /// <inheritdoc/>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        Spline.EvaluateWithDerivatives(u, v);

    /// <summary>Tests whether a signed normal offset leaves at most the given radius.</summary>
    /// <param name="distance">The finite displacement along the patch's natural normal.</param>
    /// <param name="tolerance">The finite nonnegative radius below which the patch is considered collapsed.</param>
    /// <returns>True when the midpoint normal determines a side and the remaining radius is at most the tolerance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    public bool WouldOffsetCollapse(double distance, double tolerance = 0)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        return TryReadOffsetRadius(distance, out var radius) && radius <= tolerance;
    }

    /// <summary>Scales the patch onto its concentric signed normal offset.</summary>
    /// <param name="distance">The finite displacement along the patch's natural normal.</param>
    /// <param name="offset">The offset on the same UV chart, with the original weights.</param>
    /// <returns>True when the midpoint normal determines a side and the offset has a representable positive radius and net.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The distance is nonfinite.</exception>
    public bool TryOffset(double distance, [NotNullWhen(true)] out BallPatchSurface3d? offset)
    {
        offset = null;
        if (!TryReadOffsetRadius(distance, out var radius) || !(radius > 0 && double.IsFinite(radius)))
            return false;
        if (radius == Label.Radius)
        {
            offset = this;
            return true;
        }

        var factor = radius / Label.Radius;
        if (!(factor > 0 && double.IsFinite(factor)))
            return false;
        var source = Spline.ControlPoints;
        var points = new Point3d[source.Length];
        for (var i = 0; i < points.Length; i++)
        {
            points[i] = Label.Center.Along(source[i].OffsetFrom(Label.Center), factor);
            if (!points[i].IsFinite)
                return false;
        }
        var form = BSplineSurface.CreateUnclamped(Spline.DegreeU, Spline.DegreeV, points, Spline.KnotsU, Spline.KnotsV, Spline.Weights);
        return TryCreate(form, new(Label.Center, radius), out offset);
    }

    /// <summary>Moves the patch and its sphere by a rigid motion or a uniform spatial scale.</summary>
    /// <param name="transform">A finite similarity. Point and normal orientation follow its affine part.</param>
    /// <returns>The mapped patch with its original UV chart and weights.</returns>
    /// <exception cref="ArgumentException">The map is nonfinite, singular, or distorts the sphere.</exception>
    /// <exception cref="ArithmeticException">The mapped patch or its sphere cannot be represented or certified.</exception>
    public BallPatchSurface3d Transform(Transform3d transform)
    {
        if (transform == Transform3d.Identity)
            return this;
        if (!transform.Origin.IsFinite || !transform.TryGetSimilarityScale(out var scale))
            throw new ArgumentException("The mapping must be a finite spatial similarity.", nameof(transform));
        var center = transform.Transform(Label.Center);
        var radius = scale * Label.Radius;
        if (!center.IsFinite || !(radius > 0 && double.IsFinite(radius)) ||
            !TryCreate(Spline.Transform(transform), new(center, radius), out var mapped))
            throw new ArithmeticException("The transformed ball patch cannot be certified at the available precision.");
        return mapped;
    }

    internal bool TryReadOffsetRadius(double distance, out double radius)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        var mid = Spline.ActiveSurfaceBounds.Midpoint;
        radius = 0;
        if (!Spline.TryEvaluateNormal(mid.X, mid.Y, out var normal, SplineKnotSide.Left, SplineKnotSide.Left) ||
            !Spline.Evaluate(mid.X, mid.Y).OffsetFrom(Label.Center).TryNormalizeDirection(out var radial))
            return false;
        radius = Label.Radius + (normal.Dot(radial) >= 0 ? distance : -distance);
        return true;
    }
}
