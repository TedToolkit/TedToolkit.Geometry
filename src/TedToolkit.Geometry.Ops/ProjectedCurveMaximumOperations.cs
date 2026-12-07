using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Runs certified projected maximum queries on portable spatial curves.</summary>
public static class ProjectedCurveMaximumOperations
{
    /// <summary>Finds a globally certified projected maximum pair for portable curves.</summary>
    /// <param name="first">The first portable spatial curve.</param>
    /// <param name="second">The second portable spatial curve.</param>
    /// <inheritdoc cref="CertifiedProjectedCurveMaxima.FindMaximum" path="/param[not(@name='first' or @name='second')]|/returns|/remarks|/exception"/>
    public static CurvePairMaximum? FindMaximum(CurveRecord first, CurveRecord second, PlaneProjection3d projection,
        double distanceTolerance = 0, double? minimumDistance = null, ParameterInterval? firstInterval = null,
        ParameterInterval? secondInterval = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return CertifiedProjectedCurveMaxima.FindMaximum(CurveConverter.ToKernel(first), CurveConverter.ToKernel(second), projection,
            distanceTolerance, minimumDistance, firstInterval, secondInterval, cancellationToken);
    }

    /// <summary>Finds all certified isolated maxima of the projected distance for the supplied curve intervals.</summary>
    /// <param name="first">The first portable curve.</param>
    /// <param name="second">The second portable curve.</param>
    /// <param name="projection">The orthogonal projection plane.</param>
    /// <param name="distanceTolerance">The distance band below the best result.</param>
    /// <param name="minimumDistance">An optional lower distance cutoff, reduced by the distance tolerance.</param>
    /// <param name="firstInterval">The optional search interval on the first curve.</param>
    /// <param name="secondInterval">The optional search interval on the second curve.</param>
    /// <param name="cancellationToken">Cancels certificate construction.</param>
    /// <returns>The retained maxima with witnesses in the authored spatial curves.</returns>
    /// <inheritdoc cref="CertifiedProjectedCurveMaxima.FindAll" path="/remarks|/exception"/>
    public static CurvePairMaximum[] FindAll(CurveRecord first, CurveRecord second, PlaneProjection3d projection,
        double distanceTolerance = 0, double? minimumDistance = null, ParameterInterval? firstInterval = null,
        ParameterInterval? secondInterval = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return CertifiedProjectedCurveMaxima.FindAll(CurveConverter.ToKernel(first), CurveConverter.ToKernel(second), projection,
            distanceTolerance, minimumDistance, firstInterval, secondInterval, cancellationToken);
    }

    /// <summary>Finds every certified isolated projected maximum between two intervals on one open ellipse arc.</summary>
    /// <param name="support">The portable ellipse and its axes.</param>
    /// <param name="startAngleRadians">The start angle in scaled ellipse coordinates.</param>
    /// <param name="sweepRadians">The signed change in the ellipse angle.</param>
    /// <param name="projection">The orthogonal projection plane.</param>
    /// <param name="distanceTolerance">The distance band below the best isolated maximum.</param>
    /// <param name="minimumDistance">An optional lower distance cutoff, reduced by the distance tolerance.</param>
    /// <param name="firstInterval">The first interval in fractions of the authored sweep, or null for the whole arc.</param>
    /// <param name="secondInterval">The second interval in fractions of the authored sweep, or null for the whole arc.</param>
    /// <param name="cancellationToken">Cancels the stationary-root and retention certificates.</param>
    /// <returns>The isolated pairs with spatial positions and parameters in sweep fractions.</returns>
    /// <exception cref="ArgumentException">The ellipse or projection is invalid.</exception>
    /// <inheritdoc cref="CertifiedProjectedCurveMaxima.FindAll" path="/exception[not(@cref='ArgumentException')]"/>
    public static CurvePairMaximum[] FindAllOnEllipseArc(EllipseRecord support, double startAngleRadians, double sweepRadians,
        PlaneProjection3d projection, double distanceTolerance = 0, double? minimumDistance = null,
        ParameterInterval? firstInterval = null, ParameterInterval? secondInterval = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var ellipse = (Ellipse3d)CurveConverter.ToKernel(support);
        var arc = new EllipticalArc3d(ellipse, startAngleRadians, sweepRadians);
        return CertifiedProjectedCurveMaxima.FindAll(arc, arc, projection, distanceTolerance, minimumDistance,
            firstInterval, secondInterval, cancellationToken);
    }
}
