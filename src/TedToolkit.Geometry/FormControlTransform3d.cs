// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's eval/form_transform.rs.

namespace TedToolkit.Geometry;

/// <summary>Three ordered orthonormal axes for a weighted control transform.</summary>
public readonly record struct FormTransformAxes3d(Vector3d X, Vector3d Y, Vector3d Z)
{
    internal Vector3d Components(Vector3d value) => new(value.Dot(X), value.Dot(Y), value.Dot(Z));
    internal Vector3d Expand(Vector3d value) => X.Scale(value.X).Add(Y.Scale(value.Y)).Add(Z.Scale(value.Z));
}

/// <summary>Weighted affine operations on a control point.</summary>
public static class FormControlTransform3d
{
    /// <summary>Translates a control point by the weighted displacement.</summary>
    public static Point3d Translate(Point3d point, Vector3d displacement, double weight) => point.Along(displacement, weight);

    /// <summary>Rotates a control point around a pivot by the weighted angle in radians.</summary>
    /// <returns>Whether the axis and weighted angle define a finite rotation and the result is finite.</returns>
    public static bool TryRotate(Point3d point, Point3d pivot, Vector3d axis, double radians, double weight, out Point3d result)
    {
        result = default;
        var turn = radians * weight;
        if (!double.IsFinite(turn) || !axis.TryUnitize(out _))
            return false;
        var rotation = Transform3d.CreateAxisRotation(default, axis, turn);
        var position = pivot.Along(rotation.Transform(point.OffsetFrom(pivot)), 1);
        if (!position.IsFinite)
            return false;
        result = position;
        return true;
    }

    /// <summary>Scales the frame components about a pivot, interpolating each scale factor from one by weight.</summary>
    public static Point3d Scale(Point3d point, Point3d pivot, FormTransformAxes3d axes, Vector3d factors, double weight)
    {
        var local = axes.Components(point.OffsetFrom(pivot));
        var sx = WeightedFactor(factors.X, weight);
        var sy = WeightedFactor(factors.Y, weight);
        var sz = WeightedFactor(factors.Z, weight);
        return pivot.Along(axes.Expand(new(local.X * sx, local.Y * sy, local.Z * sz)), 1);
    }

    /// <summary>Applies weighted scale, fixed X, Y and Z turns, then translation in one orthonormal frame.</summary>
    /// <param name="point">The source control point.</param>
    /// <param name="pivot">The fixed point for scaling and rotation.</param>
    /// <param name="axes">The ordered orthonormal directions. The turns use the original directions.</param>
    /// <param name="translation">The translation components in the frame.</param>
    /// <param name="radians">The three signed turn angles in radians.</param>
    /// <param name="factors">The three scale factors.</param>
    /// <param name="weight">The weight of the transformation at this control.</param>
    /// <param name="result">The finite transformed control on success.</param>
    public static bool TryApply(Point3d point, Point3d pivot, FormTransformAxes3d axes, Vector3d translation,
        Vector3d radians, Vector3d factors, double weight, out Point3d result)
    {
        result = default;
        var scaled = Scale(point, pivot, axes, factors, weight);
        if (!TryRotate(scaled, pivot, axes.X, radians.X, weight, out var rotatedX) ||
            !TryRotate(rotatedX, pivot, axes.Y, radians.Y, weight, out var rotatedY) ||
            !TryRotate(rotatedY, pivot, axes.Z, radians.Z, weight, out var rotatedZ))
            return false;
        var moved = Translate(rotatedZ, axes.Expand(translation), weight);
        if (!moved.IsFinite)
            return false;
        result = moved;
        return true;
    }

    /// <summary>Measures a displacement in the supplied frame and returns its spatial length.</summary>
    public static (double Length, Vector3d Components) MeasureTranslation(Vector3d displacement, FormTransformAxes3d axes) =>
        (EvaluatorLength(displacement), axes.Components(displacement));

    /// <summary>Gets oriented scale factors from the displacement divided by a reference length.</summary>
    /// <remarks>Each factor has a lower bound of 0.001.</remarks>
    public static Vector3d GetScaleFactors(Vector3d displacement, double referenceLength, FormTransformAxes3d axes) =>
        new(Factor(displacement, referenceLength, axes.X), Factor(displacement, referenceLength, axes.Y),
            Factor(displacement, referenceLength, axes.Z));

    /// <summary>Gets the uniform scale factor from a displacement along the sum of the plane axes.</summary>
    /// <remarks>The resulting factor has a lower bound of 0.001.</remarks>
    public static double GetUniformScaleFactor(Vector3d displacement, double referenceLength, Vector3d xAxis, Vector3d yAxis) =>
        Factor(displacement, referenceLength, xAxis.Add(yAxis));

    /// <summary>Constructs two axes perpendicular to a normal, with X aligned to the projected preferred direction.</summary>
    /// <param name="normal">The plane normal.</param>
    /// <param name="preferredX">The direction used to orient X.</param>
    /// <param name="axes">The perpendicular axes on success. Y follows X cross the normal.</param>
    /// <returns>Whether the normal and the projected direction both have usable length.</returns>
    public static bool TryGetPlaneAxes(Vector3d normal, Vector3d preferredX, out (Vector3d X, Vector3d Y) axes)
    {
        axes = default;
        if (!TryNormalizeAxis(normal, out var unit) ||
            !TryNormalizeAxis(preferredX.Subtract(unit.Scale(preferredX.Dot(unit))), out var x))
            return false;
        axes = (x, x.Cross(unit));
        return true;
    }

    internal static double EvaluatorLength(Vector3d vector) => Math.Sqrt(vector.LengthSquared);

    internal static bool TryNormalizeAxis(Vector3d direction, out Vector3d unit)
    {
        unit = default;
        var length = EvaluatorLength(direction);
        if (!(length > 1e-9 && double.IsFinite(length)))
            return false;
        unit = direction.Divide(length);
        return true;
    }

    private static double WeightedFactor(double factor, double weight) => weight == 1 ? factor : 1 + (factor - 1) * weight;
    private static double Factor(Vector3d displacement, double length, Vector3d direction) =>
        double.MaxNumber(1 + displacement.Dot(direction) / length, .001);
}

/// <summary>Orthogonal axes for quantizing a spatial displacement on a line or plane.</summary>
public readonly struct FormDisplacementFrame3d
{
    private const double MaximumTicks = 4_503_599_627_370_496;
    private readonly Vector3d _x;
    private readonly Vector3d _y;

    private FormDisplacementFrame3d(Vector3d x, Vector3d y) => (_x, _y) = (x, y);

    /// <summary>Creates a line constraint from a direction with finite length above 1e-9.</summary>
    public static bool TryCreateAxis(Vector3d direction, out FormDisplacementFrame3d frame)
    {
        frame = default;
        if (!FormControlTransform3d.TryNormalizeAxis(direction, out var x))
            return false;
        frame = new(x, default);
        return true;
    }

    /// <summary>Creates a planar constraint from two directions whose normalized dot product is within 1e-8 of zero.</summary>
    public static bool TryCreatePlane(Vector3d first, Vector3d second, out FormDisplacementFrame3d frame)
    {
        frame = default;
        if (!FormControlTransform3d.TryNormalizeAxis(first, out var x) ||
            !FormControlTransform3d.TryNormalizeAxis(second, out var y) || Math.Abs(x.Dot(y)) > 1e-8)
            return false;
        frame = new(x, y);
        return true;
    }

    /// <summary>Rounds each component to the nearest step with ties rounded away from zero.</summary>
    /// <returns>Whether the positive finite step and the displacement yield representable increments.</returns>
    public bool TryQuantize(Vector3d displacement, double step, out Vector3d result)
    {
        result = default;
        if (_x == default || !(step > 0 && double.IsFinite(step)))
            return false;
        var x = displacement.Dot(_x) / step;
        var y = _y == default ? 0 : displacement.Dot(_y) / step;
        if (!(Math.Abs(x) <= MaximumTicks && Math.Abs(y) <= MaximumTicks))
            return false;
        var snapped = _x.Scale(Math.Round(x, MidpointRounding.AwayFromZero) * step)
            .Add(_y.Scale(Math.Round(y, MidpointRounding.AwayFromZero) * step));
        if (!snapped.IsFinite)
            return false;
        result = snapped;
        return true;
    }
}
