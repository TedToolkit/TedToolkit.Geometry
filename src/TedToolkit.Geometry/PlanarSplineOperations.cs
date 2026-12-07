// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts control projection and linear_image in SolidCore's curve/conic_projection.rs and curve/fit_projection.rs.

namespace TedToolkit.Geometry;

/// <summary>Describes the orientation of one plane's orthogonal projection onto another.</summary>
/// <param name="IsParallel">Whether the plane normals are parallel within the orientation tolerance.</param>
/// <param name="IsEdgeOn">Whether the projected plane has only roundoff width.</param>
/// <param name="ReversesOrientation">Whether an oriented area projects with negative sign.</param>
public readonly record struct PlaneProjectionOrientation(bool IsParallel, bool IsEdgeOn, bool ReversesOrientation);

/// <summary>The complete image along a line, including both extent endpoints.</summary>
/// <param name="Start">The first endpoint of the extent in the chosen axis direction.</param>
/// <param name="End">The other endpoint. Equal endpoints describe a point image.</param>
public readonly record struct PlanarLinearExtent(Point2d Start, Point2d End);

/// <summary>The exact projected spline and its complete linear extent when the controls certify one.</summary>
/// <param name="Spline">The spline in target plane coordinates with unchanged parameters.</param>
/// <param name="LinearExtent">The line or point image within projection roundoff, or null.</param>
public sealed record PlanarSplineProjection(ICurve2d Spline, PlanarLinearExtent? LinearExtent);

/// <summary>Projects spline controls and partitions planar spline images without refitting them.</summary>
public static partial class PlanarSplineOperations
{
    private const double Roundoff = 2.220446049250313e-16;

    /// <summary>Reports the orientation of the projection between two orthonormal frames.</summary>
    /// <param name="source">The source plane frame.</param>
    /// <param name="target">The target plane frame.</param>
    /// <returns>The relationship between the two frame normals.</returns>
    /// <remarks>Uses the cross products of the stored axes to preserve the projection's roundoff threshold.</remarks>
    /// <exception cref="ArgumentException">A frame is invalid.</exception>
    public static PlaneProjectionOrientation GetProjectionOrientation(Frame3d source, Frame3d target)
    {
        ValidateFrame(source, nameof(source));
        ValidateFrame(target, nameof(target));
        var a = source.XAxis.Cross(source.YAxis);
        var b = target.XAxis.Cross(target.YAxis);
        var dot = a.Dot(b);
        return new(Math.Sqrt(a.Cross(b).LengthSquared) < 1e-9, Math.Abs(dot) <= 64 * Roundoff, dot < 0);
    }

    /// <summary>Projects a spatial spline orthogonally into an orthonormal plane chart.</summary>
    /// <param name="source">The polynomial or positive-weight rational spatial spline.</param>
    /// <param name="target">The frame whose XY coordinates define the projection plane.</param>
    /// <param name="findLinearExtent">Whether to classify and bound a collapsed line or point image.</param>
    /// <returns>The parameterized projection and an optional linear extent.</returns>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArithmeticException">Projected coordinates or controls exceed the available precision.</exception>
    public static PlanarSplineProjection ProjectOntoPlane(this BSplineCurve source, Frame3d target, bool findLinearExtent = true)
    {
        ArgumentNullException.ThrowIfNull(source);
        ValidateFrame(target, nameof(target));
        return Project(source, target, null, findLinearExtent);
    }

    /// <summary>Projects a spline from its source plane to a target plane.</summary>
    /// <param name="source">A polynomial or positive-weight rational planar spline.</param>
    /// <param name="sourceFrame">The frame in which the source spline's coordinates are defined.</param>
    /// <param name="target">The frame whose XY coordinates define the target plane.</param>
    /// <param name="findLinearExtent">Whether to classify and bound a collapsed line or point image.</param>
    /// <returns>The parameterized projection and an optional linear extent.</returns>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentException">A frame or spline form is invalid.</exception>
    /// <exception cref="ArithmeticException">Projected coordinates or controls exceed the available precision.</exception>
    public static PlanarSplineProjection ProjectOntoPlane(this ICurve2d source, Frame3d sourceFrame, Frame3d target,
        bool findLinearExtent = true)
    {
        ValidateFrame(sourceFrame, nameof(sourceFrame));
        ValidateFrame(target, nameof(target));
        return Project(ReadPlanar(source), target, sourceFrame, findLinearExtent);
    }

    /// <summary>Splits a clamped planar spline at existing knots to meet a control budget.</summary>
    /// <param name="source">A polynomial or positive-weight rational planar spline.</param>
    /// <param name="maximumControls">The maximum number of controls in any piece, at least the degree plus one.</param>
    /// <returns>The exact planar pieces in their original parameterization.</returns>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentException">The source does not have a supported finite spline form.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The budget is smaller than a single span.</exception>
    /// <exception cref="InvalidOperationException">The source endpoints are not clamped.</exception>
    /// <exception cref="ArithmeticException">The refined controls exceed the available precision.</exception>
    public static ICurve2d[] SplitByControlBudget(this ICurve2d source, int maximumControls) =>
        Array.ConvertAll(ReadPlanar(source).SplitByControlBudget(maximumControls), ToPlanar);

    private static PlanarSplineProjection Project(BSplineCurve source, Frame3d target, Frame3d? placement, bool findLinearExtent)
    {
        var controls = source.ControlPoints;
        var points = new Point3d[controls.Length];
        var scale = Math.Max(1, target.Origin.MaximumMagnitude);
        for (var i = 0; i < controls.Length; i++)
        {
            var world = placement is { } frame ? frame.ToWorld(controls[i]) : controls[i];
            var point = target.DropToPlane(world);
            points[i] = new(point.X, point.Y, 0);
            if (!points[i].IsFinite)
                throw new ArithmeticException("A projected control exceeds the finite range.");
            scale = Math.Max(scale, Math.Max(world.MaximumMagnitude, points[i].MaximumMagnitude));
        }
        var projected = BSplineCurve.FromControlNet(source.Degree, points, source.Knots, source.Weights);
        return new(ToPlanar(projected), findLinearExtent ? FindLinearExtent(projected, scale * (64 * Roundoff)) : null);
    }

    private static PlanarLinearExtent? FindLinearExtent(BSplineCurve spline, double tolerance)
    {
        var points = spline.ControlPoints;
        var origin = points[0];
        var direction = default(Vector3d);
        var length = 0d;
        foreach (var point in points)
        {
            var offset = point.OffsetFrom(origin);
            var distance = offset.Length;
            if (!double.IsFinite(distance))
                return null;
            if (distance >= length)
            {
                direction = offset;
                length = distance;
            }
        }
        var start = new Point2d(origin.X, origin.Y);
        if (length <= tolerance)
            return new(start, start);

        var unit = new Vector2d(direction.X / length, direction.Y / length);
        var scalar = new Point3d[points.Length];
        var scale = 1d;
        for (var i = 0; i < scalar.Length; i++)
        {
            var offset = Vector2d.FromXY(points[i].OffsetFrom(origin));
            if (Math.Abs(unit.Cross(offset)) > tolerance)
                return null;
            var x = unit.Dot(offset);
            if (!double.IsFinite(x))
                return null;
            scalar[i] = new(x, 0, 0);
            scale = Math.Max(scale, Math.Abs(x));
        }
        var linear = BSplineCurve.FromControlNet(spline.Degree, scalar, spline.Knots, spline.Weights);
        var accuracy = Math.Max(1e-10, scale * (8192 * Roundoff));
        if (!linear.TryGetTightBounds(new(linear.DomainStart, linear.DomainEnd), accuracy, out var bounds))
            return null;
        var lower = start.Along(unit, bounds.Min.X - accuracy);
        var upper = start.Along(unit, bounds.Max.X + accuracy);
        return double.IsFinite(lower.X) && double.IsFinite(lower.Y) && double.IsFinite(upper.X) && double.IsFinite(upper.Y)
            ? new(lower, upper) : null;
    }

    private static BSplineCurve ReadPlanar(ICurve2d source)
    {
        ArgumentNullException.ThrowIfNull(source);
        if (source is BSplineCurve2d { Degree: > 0 } polynomial)
        {
            var controls = new Point3d[polynomial.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
                controls[i] = new(polynomial.ControlPoints[i].X, polynomial.ControlPoints[i].Y, 0);
            return BSplineCurve.FromControlNet(polynomial.Degree, controls, polynomial.Knots);
        }
        if (source is HomogeneousBSplineCurve2d { Degree: > 0 } rational)
        {
            foreach (var control in rational.ControlPoints)
                if (!(control.Weight > 0))
                    throw new ArgumentException("The source spline requires positive weights.", nameof(source));
            if (rational.EmbeddedCurve.TryToBSplineCurve(out var cartesian))
                return cartesian;
        }
        throw new ArgumentException("A finite positive-degree planar spline is required.", nameof(source));
    }

    private static ICurve2d ToPlanar(BSplineCurve curve)
    {
        var controls = curve.ControlPoints;
        if (curve.Weights.IsEmpty)
        {
            var points = new Point2d[controls.Length];
            for (var i = 0; i < points.Length; i++)
                points[i] = new(controls[i].X, controls[i].Y);
            return new BSplineCurve2d(curve.Degree, points, curve.Knots);
        }

        var weighted = curve.ToHomogeneousCurve().ControlPoints;
        var homogeneous = new HomogeneousPoint2d[weighted.Length];
        for (var i = 0; i < homogeneous.Length; i++)
            homogeneous[i] = new(new(weighted[i].Numerator.X, weighted[i].Numerator.Y), weighted[i].Weight);
        return new HomogeneousBSplineCurve2d(curve.Degree, homogeneous, curve.Knots);
    }

    private static void ValidateFrame(Frame3d frame, string parameter)
    {
        if (!frame.IsValid() || !frame.Origin.IsFinite)
            throw new ArgumentException("A finite orthonormal frame is required.", parameter);
    }
}
