// Adapts SurfaceEval::new and the plane partials in SolidCore's eval/surface.rs and eval/spline.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>Represents an unbounded plane with an affine U and V parameterization.</summary>
/// <remarks>The axes retain their lengths and included angle so the original parameter units survive exchange.</remarks>
public sealed partial class PlanarSurface3d : ISurface3d
{
    /// <summary>Creates a plane with the given tangent vectors, including skew axes.</summary>
    /// <param name="origin">The finite point at U = V = 0.</param>
    /// <param name="axisU">The finite displacement for one unit of U.</param>
    /// <param name="axisV">The finite displacement for one unit of V.</param>
    /// <exception cref="ArgumentException">The origin or axes are nonfinite, or the two axes are linearly dependent.</exception>
    public PlanarSurface3d(Point3d origin, Vector3d axisU, Vector3d axisV)
    {
        if (!origin.IsFinite)
            throw new ArgumentException("The surface origin must be finite.", nameof(origin));
        if (!axisU.TryNormalizeDirection(out var u) || !axisV.TryNormalizeDirection(out var v) || u.Cross(v) == default)
            throw new ArgumentException("The surface requires two finite, independent axes.");

        Origin = origin;
        AxisU = axisU;
        AxisV = axisV;
    }

    /// <summary>Creates a plane specified by its origin and one point on each parameter axis.</summary>
    /// <param name="origin">The point at U = V = 0.</param>
    /// <param name="pointU">The point at U = 1, V = 0.</param>
    /// <param name="pointV">The point at U = 0, V = 1.</param>
    /// <returns>A plane retaining the supplied defining points.</returns>
    /// <exception cref="ArgumentException">The points are collinear or their displacements are nonfinite.</exception>
    public static PlanarSurface3d FromPoints(Point3d origin, Point3d pointU, Point3d pointV) =>
        new(origin, pointU.OffsetFrom(origin), pointV.OffsetFrom(origin)) { DefiningPoints = (pointU, pointV) };

    /// <summary>Gets the point at U = V = 0.</summary>
    public Point3d Origin { get; }

    /// <summary>Gets the displacement for one unit of U.</summary>
    public Vector3d AxisU { get; }

    /// <summary>Gets the displacement for one unit of V.</summary>
    public Vector3d AxisV { get; }

    /// <summary>Gets the original U and V axis points when constructed by <see cref="FromPoints"/>.</summary>
    /// <value>The two authored points, or <see langword="null"/> for a plane constructed from vectors.</value>
    public (Point3d U, Point3d V)? DefiningPoints { get; private init; }

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The point exceeds the finite coordinate range.</exception>
    public Point3d Evaluate(double u, double v)
    {
        if (!double.IsFinite(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!double.IsFinite(v))
            throw new ArgumentOutOfRangeException(nameof(v));
        var point = Origin.Along(AxisU, u).Along(AxisV, v);
        if (!point.IsFinite)
            throw new ArithmeticException("The evaluated point exceeds the finite coordinate range.");
        return point;
    }

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The point exceeds the finite coordinate range.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        (Evaluate(u, v), AxisU, AxisV);

    /// <summary>Bounds the distance to a finite rectangle on the affine plane from below.</summary>
    /// <param name="point">The finite model-space query point.</param>
    /// <param name="domain">The closed search rectangle in the plane's original parameter units.</param>
    /// <param name="requestedLowerBound">The finite nonnegative distance to try to prove.</param>
    /// <returns>A nonnegative lower bound on the distance to the bounded plane.</returns>
    /// <remarks>A rectangle can collapse to a line or point. The bound includes rounding of the plane's spline form.</remarks>
    /// <exception cref="ArgumentException">The query point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle or requested distance is invalid.</exception>
    /// <exception cref="ArithmeticException">The rectangle or its form error cannot be enclosed at the available precision.</exception>
    public double GetDistanceLowerBound(Point3d point, Bounds2d domain, double requestedLowerBound = 0)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(point));
        if (!(domain.IsValid && domain.IsBounded && double.IsFinite(domain.Width) && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        if (!(requestedLowerBound >= 0 && double.IsFinite(requestedLowerBound)))
            throw new ArgumentOutOfRangeException(nameof(requestedLowerBound));

        var minimum = domain.Min;
        var maximum = domain.Max;
        Span<Point3d> controls = stackalloc Point3d[4];
        var deviation = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            var u = i < 2 ? minimum.X : maximum.X;
            var v = (i & 1) == 0 ? minimum.Y : maximum.Y;
            var control = Evaluate(u, v);
            controls[i] = control;
            var x = ((Interval)Origin.X - control.X) + (Interval)u * AxisU.X + (Interval)v * AxisV.X;
            var y = ((Interval)Origin.Y - control.Y) + (Interval)u * AxisU.Y + (Interval)v * AxisV.Y;
            var z = ((Interval)Origin.Z - control.Z) + (Interval)u * AxisU.Z + (Interval)v * AxisV.Z;
            deviation = Math.Max(deviation, BSplineSurface.ReadDistanceLength((x, y, z)).High);
        }

        // Bilinear interpolation is a convex combination of the same four corner errors.
        if (!double.IsFinite(deviation))
            throw new ArithmeticException("The plane's definition deviation exceeds double precision.");
        var form = new BSplineSurface(1, 1, controls, [0, 0, 1, 1], [0, 0, 1, 1]);
        return form.GetDefinitionDistanceLowerBound(point, requestedLowerBound, null, deviation);
    }

    /// <summary>Creates the exact bilinear patch of this plane in the given UV rectangle.</summary>
    /// <param name="domain">The finite positive-area rectangle in the original plane parameters.</param>
    /// <returns>A clamped degree-one spline with the same parameterization.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is invalid or has zero area.</exception>
    /// <exception cref="ArithmeticException">A corner is unrepresentable or the patch collapses at double precision.</exception>
    public BSplineSurface CreatePatch(Bounds2d domain)
    {
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        var (min, max) = (domain.Min, domain.Max);
        ReadOnlySpan<Point3d> controls =
        [
            Evaluate(min.X, min.Y), Evaluate(min.X, max.Y),
            Evaluate(max.X, min.Y), Evaluate(max.X, max.Y),
        ];
        if (!controls[2].OffsetFrom(controls[0]).TryNormalizeDirection(out var u) ||
            !controls[1].OffsetFrom(controls[0]).TryNormalizeDirection(out var v) || u.Cross(v) == default)
            throw new ArithmeticException("The planar face collapses at the available coordinate precision.");
        return new BSplineSurface(1, 1, controls, [min.X, min.X, max.X, max.X], [min.Y, min.Y, max.Y, max.Y]);
    }

    internal PlanarSurface3d SwapParameterAxes() => DefiningPoints is { } points
        ? FromPoints(Origin, points.V, points.U)
        : new(Origin, AxisV, AxisU);
}
