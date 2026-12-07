// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the filtered and exact contact orientations in SolidCore's mesh_reduce/collision.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetReductionContact
{
    private static int? Orient2(Vector3d a, Vector3d b, Vector3d c, int axis)
    {
        if (!(a.IsFinite && b.IsFinite && c.IsFinite))
            return null;
        if (a == b || b == c || c == a)
            return 0;
        var x = (axis + 1) % 3;
        var y = (axis + 2) % 3;
        if (InFilterRange(a) && InFilterRange(b) && InFilterRange(c))
        {
            var left = (Component(b, x) - Component(a, x)) * (Component(c, y) - Component(a, y));
            var right = (Component(b, y) - Component(a, y)) * (Component(c, x) - Component(a, x));
            if (FilteredSign(left - right, Math.Abs(left) + Math.Abs(right), 1e-14) is { } sign)
                return sign;
        }
        var result = ExactNormalTerm(b, c, a, x, y);
        return result is not null ? ExpansionSign(result) : null;
    }

    private static int? Orient3(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
    {
        if (!(a.IsFinite && b.IsFinite && c.IsFinite && d.IsFinite))
            return null;
        if (a == b || a == c || a == d || b == c || b == d || c == d)
            return 0;
        if (InFilterRange(a) && InFilterRange(b) && InFilterRange(c) && InFilterRange(d))
        {
            var u = b.Subtract(a);
            var v = c.Subtract(a);
            var w = d.Subtract(a);
            var p = new Vector3d(v.Y * w.Z, v.Z * w.X, v.X * w.Y);
            var q = new Vector3d(v.Z * w.Y, v.X * w.Z, v.Y * w.X);
            var determinant = u.Dot(p.Subtract(q));
            var permanent = Math.Abs(u.X) * (Math.Abs(p.X) + Math.Abs(q.X)) +
                Math.Abs(u.Y) * (Math.Abs(p.Y) + Math.Abs(q.Y)) +
                Math.Abs(u.Z) * (Math.Abs(p.Z) + Math.Abs(q.Z));
            if (FilteredSign(determinant, permanent, 1e-13) is { } sign)
                return sign;
        }
        double[] result = [0];
        for (var axis = 0; axis < 3; axis++)
        {
            var cross = ExactNormalTerm(c, d, a, (axis + 1) % 3, (axis + 2) % 3);
            var coordinate = ExactDifference(Component(b, axis), Component(a, axis));
            if (cross is null || coordinate is null || ExactProduct(cross, coordinate) is not { } product)
                return null;
            result = FloatingPointExpansion.Add(result, product);
        }
        return ExpansionSign(result);
    }

    private static double[]? ExactNormalTerm(Vector3d b, Vector3d c, Vector3d origin, int x, int y)
    {
        var bx = ExactDifference(Component(b, x), Component(origin, x));
        var by = ExactDifference(Component(b, y), Component(origin, y));
        var cx = ExactDifference(Component(c, x), Component(origin, x));
        var cy = ExactDifference(Component(c, y), Component(origin, y));
        if (bx is null || by is null || cx is null || cy is null ||
            ExactProduct(bx, cy) is not { } left || ExactProduct(by, cx) is not { } right)
            return null;
        return FloatingPointExpansion.Subtract(left, right);
    }

    private static double[]? ExactDifference(double a, double b)
    {
        var (value, error) = FloatingPointExpansion.AddWithResidual(a, -b);
        return double.IsFinite(value) && double.IsFinite(error) ? [error, value] : null;
    }

    private static double[]? ExactProduct(ReadOnlySpan<double> a, ReadOnlySpan<double> b)
    {
        double[] result = [0];
        foreach (var term in b)
        {
            if (!FloatingPointExpansion.TryScale(a, term, out var product))
                return null;
            result = FloatingPointExpansion.Add(result, product);
        }
        return result;
    }

    private static int? ExpansionSign(ReadOnlySpan<double> expansion)
    {
        var sign = 0;
        foreach (var value in expansion)
        {
            if (!double.IsFinite(value))
                return null;
            if (value != 0)
                sign = Math.Sign(value);
        }
        return sign;
    }

    private static int? FilteredSign(double determinant, double permanent, double error) =>
        permanent == 0 ? 0 : Math.Abs(determinant) > permanent * error ? Math.Sign(determinant) : null;

    private static bool InFilterRange(Vector3d point) => InRange(point.X) && InRange(point.Y) && InRange(point.Z);

    private static bool InRange(double value) => value == 0 || Math.Abs(value) is >= 1e-40 and <= 1e40;

    private static double Component(Vector3d point, int axis) => axis == 0 ? point.X : axis == 1 ? point.Y : point.Z;
}
