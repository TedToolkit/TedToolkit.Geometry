// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's curve/native_affine.rs.

using VectorBounds = TedToolkit.Geometry.RoundedVector3d;

namespace TedToolkit.Geometry;

public readonly partial record struct PlaneProjection3d
{
    /// <summary>Bounds the distance between a curve position and a target after orthogonal projection.</summary>
    /// <param name="curve">A line, a segment, or a degree-one spline.</param>
    /// <param name="parameter">A finite parameter in the curve's active domain.</param>
    /// <param name="target">The finite spatial target, projected onto the same plane.</param>
    /// <param name="bounds">The enclosing distance interval in model units on success.</param>
    /// <returns>True for an orthogonal projection with a unit normal and a representable affine position.</returns>
    /// <remarks>Inside a spline span the two weights must match. At a knot the right-hand control is used,
    /// except at the domain end. Knot values with unequal positive weights can still be enclosed.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    public bool TryGetAffineDistanceBounds(ICurve3d curve, double parameter, Point3d target, out ParameterInterval bounds)
    {
        ArgumentNullException.ThrowIfNull(curve);
        bounds = default;
        return IsOrthogonalParallel &&
            AffineCurveBounds.TryGetProjectedDistance(curve, parameter, target, Axis, out bounds);
    }

    internal bool IsOrthogonalParallel =>
        Kind == ProjectionKind.Parallel && Origin.IsFinite && Math.Abs(Axis.LengthSquared - 1) <= 1e-12;
}

internal static class AffineCurveBounds
{
    internal static bool TryGetProjectedDistance(ICurve3d curve, double parameter, Point3d target, Vector3d normal,
        out ParameterInterval bounds)
    {
        bounds = default;
        if (!target.IsFinite || !normal.IsFinite ||
            !TryEnclose(curve, new(parameter, parameter), pointOnly: true, out var position, out _))
            return false;

        return TryGetProjectedDistance(position, target, normal, out bounds);
    }

    internal static bool TryGetProjectedDistance(Point3d position, Point3d target, Vector3d normal, out ParameterInterval bounds) =>
        TryGetProjectedDistance(FromPoint(position), target, normal, out bounds);

    internal static bool TryGetProjectedDistance(VectorBounds position, Point3d target, Vector3d normal,
        out ParameterInterval bounds)
    {
        bounds = new(0);
        if (position.IsPoint && IsProjectedZero(position, target, normal))
            return true;
        var axis = new VectorBounds(normal);
        var projected = axis.Cross(position - FromPoint(target)).Cross(axis);
        var squared = Square(projected.X) + Square(projected.Y) + Square(projected.Z);
        if (!double.IsFinite(squared.Low) || !double.IsFinite(squared.High))
        {
            bounds = default;
            return false;
        }
        if (squared.High > 0)
            bounds = new(Math.Max(0, Math.BitDecrement(Math.Sqrt(Math.Max(0, squared.Low)))), Math.BitIncrement(Math.Sqrt(squared.High)));
        return true;

        static RoundedInterval Square(RoundedInterval range) => range == default ? default : range.Square();
    }

    internal static bool TryGetJet(ICurve3d curve, ParameterInterval range, out VectorBounds position, out VectorBounds derivative) =>
        TryEnclose(curve, range, pointOnly: false, out position, out derivative);

    internal static bool TryGetPoint(ICurve3d curve, double parameter, out VectorBounds position) =>
        TryEnclose(curve, new(parameter), pointOnly: true, out position, out _);

    internal static bool AreSignedProductsZero(ReadOnlySpan<(double A, double B, bool Subtract)> terms)
    {
        double[] sum = [];
        foreach (var term in terms)
        {
            if (!FloatingPointExpansion.TryProduct(term.A, term.B, out var product))
                return false;
            sum = term.Subtract ? FloatingPointExpansion.Subtract(sum, product) : FloatingPointExpansion.Add(sum, product);
        }
        return FloatingPointExpansion.IsZero(sum);
    }

    private static bool IsProjectedZero(VectorBounds position, Point3d target, Vector3d axis) =>
        AreSignedProductsZero([(axis.Y, position.Z.Low, false), (axis.Y, target.Z, true),
            (axis.Z, position.Y.Low, true), (axis.Z, target.Y, false)]) &&
        AreSignedProductsZero([(axis.Z, position.X.Low, false), (axis.Z, target.X, true),
            (axis.X, position.Z.Low, true), (axis.X, target.Z, false)]) &&
        AreSignedProductsZero([(axis.X, position.Y.Low, false), (axis.X, target.Y, true),
            (axis.Y, position.X.Low, true), (axis.Y, target.X, false)]);

    private static bool TryEnclose(ICurve3d curve, ParameterInterval range, bool pointOnly,
        out VectorBounds position, out VectorBounds derivative)
    {
        position = derivative = default;
        if (!(double.IsFinite(range.Min) && double.IsFinite(range.Max) && range.Min <= range.Max &&
              range.Min >= curve.DomainStart && range.Max <= curve.DomainEnd))
            return false;
        var t = new RoundedInterval(range.Min, range.Max);
        switch (curve)
        {
            case Line3d line:
                derivative = new(line.Direction);
                position = FromPoint(line.Origin) + derivative * t;
                return position.IsFinite && derivative.IsFinite;
            case LineSegment3d segment:
                var start = FromPoint(segment.Start);
                var end = FromPoint(segment.End);
                derivative = end - start;
                position = AtEndpoint(t, 0, 1) switch
                {
                    0 => start,
                    1 => end,
                    _ => start + derivative * t,
                };
                return position.IsFinite && (pointOnly || derivative.IsFinite);
            case BSplineCurve { Degree: 1 } spline:
                return EncloseSpline(spline.Knots, spline.ControlPoints, spline.Weights, [], t, pointOnly, out position, out derivative);
            case HomogeneousBSplineCurve { Degree: 1 } homogeneous:
                return EncloseSpline(homogeneous.Knots, [], [], homogeneous.ControlPoints, t, pointOnly, out position, out derivative);
            default:
                return false;
        }
    }

    private static bool EncloseSpline(ReadOnlySpan<double> knots, ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights,
        ReadOnlySpan<HomogeneousPoint3d> homogeneous, RoundedInterval t, bool pointOnly,
        out VectorBounds position, out VectorBounds derivative)
    {
        position = derivative = default;
        var span = SplineBasis.FindSpan(knots, 1, t.Low);
        var lo = knots[span];
        var hi = knots[span + 1];
        if (!(hi > lo && t.High <= hi))
            return false;
        var endpoint = AtEndpoint(t, lo, hi);
        var a = span - 1;
        var b = span;
        if (pointOnly && endpoint >= 0)
            return TryGetControl(points, weights, homogeneous, endpoint == 0 ? a : b, out position, out _);
        if (!TryGetControl(points, weights, homogeneous, a, out var start, out var startWeight) ||
            !TryGetControl(points, weights, homogeneous, b, out var end, out var endWeight) || startWeight != endWeight)
            return false;
        var width = (RoundedInterval)hi - lo;
        var offset = end - start;
        position = endpoint == 0 ? start : endpoint == 1 ? end : start + offset * ((t - lo) / width);
        if (!pointOnly)
            derivative = offset / width;
        return position.IsFinite && (pointOnly || derivative.IsFinite);
    }

    private static bool TryGetControl(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights,
        ReadOnlySpan<HomogeneousPoint3d> homogeneous, int index, out VectorBounds control, out double weight)
    {
        if (homogeneous.IsEmpty)
        {
            weight = weights.IsEmpty ? 1 : weights[index];
            control = FromPoint(points[index]);
            return true;
        }
        var value = homogeneous[index];
        weight = value.Weight;
        control = default;
        if (!(weight > 0 && double.IsFinite(weight)))
            return false;
        control = new VectorBounds(value.Numerator);
        if (weight != 1)
            control /= weight;
        return control.IsFinite;
    }

    private static int AtEndpoint(RoundedInterval t, double start, double end) =>
        t.Low != t.High ? -1 : t.Low == start ? 0 : t.Low == end ? 1 : -1;

    private static VectorBounds FromPoint(Point3d p) => new(p.X, p.Y, p.Z);
}
