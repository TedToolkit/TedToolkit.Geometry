// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the meridians, cap surface and turn certificate in SolidCore's topology/brep/dome.rs.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>Builds rational dome surfaces over planar boundary stretches.</summary>
public static class DomeSurfaces
{
    private const int MaximumTurnSubdivisions = 8;

    /// <summary>Creates a dome patch with an elliptical meridian above a planar spline stretch.</summary>
    /// <param name="outline">The spline edge, oriented in either direction around the center.</param>
    /// <param name="center">The point in the base plane below the apex.</param>
    /// <param name="normal">The finite nonzero direction from the center to the apex.</param>
    /// <param name="height">The finite positive height.</param>
    /// <param name="surface">The dome patch with the original edge parameters in U and the meridian in V.</param>
    /// <param name="planeTolerance">The permitted model-space departure of the outline from the base plane.</param>
    /// <returns>True when the edge is planar within tolerance, turns strictly around the center and produces a finite net.</returns>
    /// <exception cref="ArgumentNullException">The outline is null.</exception>
    public static bool TryCreateEllipticalPatch(BSplineCurve outline, Point3d center, Vector3d normal, double height,
        [NotNullWhen(true)] out BSplineSurface? surface, double planeTolerance = Brep.DefaultTolerance) =>
        TryCreateEllipticalPatch(outline, center, normal, height, out surface, out _, planeTolerance);

    internal static bool TryCreateEllipticalPatch(BSplineCurve outline, Point3d center, Vector3d normal, double height,
        [NotNullWhen(true)] out BSplineSurface? surface, out int turn, double planeTolerance)
    {
        ArgumentNullException.ThrowIfNull(outline);
        surface = null;
        turn = 0;
        if (!center.IsFinite || !normal.TryNormalizeDirection(out var axis) || !(height > 0 && double.IsFinite(height)) ||
            !(planeTolerance >= 0 && double.IsFinite(planeTolerance)))
            return false;
        turn = GetStrictTurn(outline, center, axis, planeTolerance);
        return turn != 0 && TryCreatePatch(outline, center, axis, height, 1, Math.Sqrt(.5), out surface);
    }

    /// <summary>Creates the spherical cap patch above a circular boundary arc.</summary>
    /// <param name="rim">The circular arc at the cap's base, with its frame normal pointing toward the apex.</param>
    /// <param name="height">The finite positive height above the center of the circle.</param>
    /// <param name="surface">The dome patch in the arc's rational spline chart and the unit meridian chart.</param>
    /// <returns>True when the rim and height produce a finite spherical cap net.</returns>
    public static bool TryCreateSphericalPatch(CircularArc3d rim, double height, [NotNullWhen(true)] out BSplineSurface? surface)
    {
        surface = null;
        var circle = rim.Circle;
        if (!(height > 0 && double.IsFinite(height)) || !(circle.Radius > 0) ||
            rim.EndAngleRadians == rim.StartAngleRadians ||
            !circle.Center.IsFinite || circle.Frame.CheckAxes() != FrameAxisIssues.None)
            return false;
        try
        {
            return TryCreateSphericalPatch(rim.ToBSplineCurve(), circle.Center, circle.Frame.ZAxis, height, circle.Radius, out surface);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    internal static bool TryCreateSphericalPatch(BSplineCurve rim, Point3d center, Vector3d axis, double height, double radius,
        [NotNullWhen(true)] out BSplineSurface? surface)
    {
        surface = null;
        var ratio = height / radius;
        // The apex tangent is horizontal. Its intersection with the rim tangent fixes the middle control.
        var middleScale = (1 + ratio * ratio) / 2;
        var middleWeight = 1 / double.Hypot(1, ratio);
        return double.IsFinite(middleScale) && middleWeight > 0 &&
            TryCreatePatch(rim, center, axis, height, middleScale, middleWeight, out surface);
    }

    private static bool TryCreatePatch(BSplineCurve rim, Point3d center, Vector3d axis, double height,
        double middleScale, double middleWeight, [NotNullWhen(true)] out BSplineSurface? surface)
    {
        var apex = center.Along(axis, height);
        return TryCreatePatch(rim, apex, middleWeight,
            point => middleScale == 1 ? point.Along(axis, height) : apex.Along(point.OffsetFrom(center), middleScale), out surface);
    }

    internal static bool TryCreateTangentTipPatch(BSplineCurve rim, Point3d apex, Vector3d axis,
        [NotNullWhen(true)] out BSplineSurface? surface) =>
        TryCreatePatch(rim, apex, Math.Sqrt(.5), point => point.Along(axis, apex.OffsetFrom(point).Dot(axis)), out surface);

    private static bool TryCreatePatch(BSplineCurve rim, Point3d apex, double middleWeight, Func<Point3d, Point3d> readMiddle,
        [NotNullWhen(true)] out BSplineSurface? surface)
    {
        surface = null;
        var count = rim.ControlPoints.Length;
        if (count > Array.MaxLength / 3 || !apex.IsFinite)
            return false;
        var controls = new Point3d[count * 3];
        var weights = new double[controls.Length];
        for (var i = 0; i < count; i++)
        {
            var next = i * 3;
            var point = rim.ControlPoints[i];
            var middle = readMiddle(point);
            var weight = rim.Weights.IsEmpty ? 1 : rim.Weights[i];
            var weightedMiddle = middleWeight * weight;
            if (!middle.IsFinite || !(weightedMiddle > 0 && double.IsFinite(weightedMiddle)))
                return false;
            controls[next] = point;
            controls[next + 1] = middle;
            controls[next + 2] = apex;
            weights[next] = weights[next + 2] = weight;
            weights[next + 1] = weightedMiddle;
        }
        surface = BSplineSurface.CreateUnclamped(rim.Degree, 2, controls, rim.Knots, [0, 0, 0, 1, 1, 1], weights);
        return true;
    }

    private static int GetStrictTurn(BSplineCurve outline, Point3d center, Vector3d normal, double tolerance)
    {
        try
        {
            if (!CertifiedCurveSegments.TryReadProfile(outline, new(outline.DomainStart, outline.DomainEnd), out var pieces))
                return 0;
            var origin = new RoundedVector3d(center);
            var axis = new RoundedVector3d(normal);
            var previous = 0;
            foreach (var piece in pieces)
            {
                var relative = new RoundedVector3d[piece.Length];
                for (var i = 0; i < relative.Length; i++)
                {
                    var control = piece[i];
                    if (!(control.Weight.Low > 0))
                        return 0;
                    relative[i] = new RoundedVector3d(control.X, control.Y, control.Z) - origin * control.Weight;
                    var height = relative[i].Dot(axis) / control.Weight;
                    if (!height.IsFinite || height.Magnitude > tolerance)
                        return 0;
                }
                if (relative.Length == 1)
                    continue;
                var sign = ReadTurn(relative, axis);
                if (sign == 0 || previous != 0 && previous != sign)
                    return 0;
                previous = sign;
            }
            return previous;
        }
        catch (ArithmeticException)
        {
            return 0;
        }
    }

    private static int ReadTurn(RoundedVector3d[] relative, RoundedVector3d axis)
    {
        var degree = relative.Length - 1;
        var derivative = new RoundedVector3d[degree];
        for (var i = 0; i < degree; i++)
            derivative[i] = relative[i + 1] - relative[i];
        var coefficients = new Interval[2 * degree];
        Span<Interval> weights = degree <= 64 ? stackalloc Interval[degree] : new Interval[degree];
        // For R = H − W C, the turn is (R × R') · n / W². The term parallel to R cancels.
        for (var k = 0; k < coefficients.Length; k++)
        {
            var first = RoundedBernstein.FillProductWeights(degree, degree - 1, k, weights, out var count);
            for (var j = 0; j < count; j++)
            {
                var i = first + j;
                coefficients[k] += relative[i].Cross(derivative[k - i]).Dot(axis) * weights[j];
            }
        }
        return ReadSign(coefficients, 0);
    }

    private static int ReadSign(Interval[] coefficients, int depth)
    {
        if (coefficients.Any(c => !c.IsFinite))
            return 0;
        if (coefficients.All(c => c.Low > 0))
            return 1;
        if (coefficients.All(c => c.High < 0))
            return -1;
        if (depth == MaximumTurnSubdivisions || Sign(coefficients[0]) == 0 || Sign(coefficients[0]) != Sign(coefficients[^1]))
            return 0;

        var work = (Interval[])coefficients.Clone();
        var left = new Interval[work.Length];
        var right = new Interval[work.Length];
        left[0] = work[0];
        right[^1] = work[^1];
        for (var row = 1; row < work.Length; row++)
        {
            var last = work.Length - 1 - row;
            for (var i = 0; i <= last; i++)
                work[i] = Interval.InterpolateConvex(work[i], work[i + 1], .5);
            left[row] = work[0];
            right[last] = work[last];
        }
        var sign = ReadSign(left, depth + 1);
        return sign != 0 && sign == ReadSign(right, depth + 1) ? sign : 0;

        static int Sign(Interval value) => value.Low > 0 ? 1 : value.High < 0 ? -1 : 0;
    }
}
