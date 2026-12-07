// Adapts SolidCore's blend/law_corners.rs::sphere_zone. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Creates the spherical zone between two circular arcs sharing their two endpoints.</summary>
    /// <param name="center">The finite center of the sphere.</param>
    /// <param name="radius">The positive finite radius.</param>
    /// <param name="startPole">The common endpoint at V = 0.</param>
    /// <param name="endPole">The common endpoint at V = 1.</param>
    /// <param name="firstArcPoint">An interior point on the U = 0 arc.</param>
    /// <param name="lastArcPoint">An interior point on the U = 1 arc.</param>
    /// <param name="surface">The rational biquadratic zone with both poles collapsed, on success.</param>
    /// <param name="tolerance">A finite positive model-space tolerance for membership of the four points on the sphere.</param>
    /// <returns>False for degenerate or unrepresentable arcs, including wedges near a half turn.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The radius or tolerance is invalid.</exception>
    public static bool TryCreateSphericalZone(Point3d center, double radius, Point3d startPole, Point3d endPole,
        Point3d firstArcPoint, Point3d lastArcPoint, [NotNullWhen(true)] out BSplineSurface? surface, double tolerance = 1e-8)
    {
        RadialSurfaceEvaluation.RequirePositiveRadius(radius, nameof(radius));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        surface = null;
        if (!OnSphere(startPole) || !OnSphere(endPole) || !OnSphere(firstArcPoint) || !OnSphere(lastArcPoint))
            return false;

        var pole = startPole.OffsetFrom(endPole);
        var square = pole.LengthSquared;
        if (!(square > 0 && double.IsFinite(square)) ||
            !TryDirection(firstArcPoint, out var first) || !TryDirection(lastArcPoint, out var last))
            return false;
        var opening = 1 + Math.Clamp(first.Dot(last), -1, 1);
        // Near a half turn the rational middle weight and its control lose resolution.
        if (!(opening > 1e-6 && first.Subtract(last).LengthSquared > 0))
            return false;

        ReadOnlySpan<Vector3d> directions = [first, first.Add(last).Divide(opening), last];
        ReadOnlySpan<double> arcWeights = [1, Math.Sqrt(opening / 2), 1];
        Span<Point3d> controls = stackalloc Point3d[9];
        Span<double> weights = stackalloc double[9];
        for (var i = 0; i < 3; i++)
        {
            var ray = directions[i].Scale(arcWeights[i]);
            var weight = pole.Dot(ray);
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
            var mid = endPole.Along(ray, (.5 * square) / weight);
            var poleWeight = arcWeights[i] * square;
            if (!mid.IsFinite || !(poleWeight > 0 && double.IsFinite(poleWeight)))
                return false;
            controls[3 * i] = startPole;
            controls[3 * i + 1] = mid;
            controls[3 * i + 2] = endPole;
            weights[3 * i] = poleWeight;
            weights[3 * i + 1] = weight;
            weights[3 * i + 2] = arcWeights[i];
        }
        surface = new(2, 2, controls, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1], weights);
        return true;

        bool OnSphere(Point3d point) => point.IsFinite && Math.Abs(point.OffsetFrom(center).Length - radius) <= tolerance;

        bool TryDirection(Point3d onArc, out Vector3d direction)
        {
            var delta = onArc.OffsetFrom(endPole);
            var denominator = delta.LengthSquared;
            direction = default;
            return denominator > 0 && double.IsFinite(denominator) &&
                delta.Scale(square / denominator).Subtract(pole).TryNormalizeDirection(out direction);
        }
    }
}
