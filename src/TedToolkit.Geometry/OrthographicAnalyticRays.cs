// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic roots used by solidcore/src/hlr/surface.rs.

namespace TedToolkit.Geometry;

internal readonly record struct OrthographicRayRoot(double Depth, bool Grazing);

internal static class OrthographicAnalyticRays
{
    internal static bool TryFind(ISurface3d surface, Line3d ray, ParameterInterval range,
        Span<OrthographicRayRoot> roots, out int count, CancellationToken cancellationToken)
    {
        count = 0;
        switch (surface)
        {
            case CylinderSurface3d cylinder:
            {
                var p = cylinder.Frame.ToLocal(ray.Origin);
                var d = cylinder.Frame.ToLocal(ray.Direction);
                count = Quadratic(d.X * d.X + d.Y * d.Y, 2 * (p.X * d.X + p.Y * d.Y),
                    p.X * p.X + p.Y * p.Y - cylinder.Radius * cylinder.Radius, roots);
                break;
            }
            case ConeSurface3d cone:
            {
                var p = cone.Frame.ToLocal(ray.Origin);
                var d = cone.Frame.ToLocal(ray.Direction);
                var (sin, cos) = Math.SinCos(cone.HalfAngleRadians);
                // The radius at the ray origin avoids subtracting an arbitrarily distant apex.
                var radius = Math.FusedMultiplyAdd(cone.Slope, p.Z, cone.RadiusAtOrigin);
                var axial = d.Z * sin;
                var radial = radius * cos;
                var cosSquared = cos * cos;
                count = Quadratic((d.X * d.X + d.Y * d.Y) * cosSquared - axial * axial,
                    2 * ((p.X * d.X + p.Y * d.Y) * cosSquared - radial * axial),
                    (p.X * p.X + p.Y * p.Y) * cosSquared - radial * radial, roots);
                var accepted = 0;
                foreach (var root in roots[..count])
                    if (Math.FusedMultiplyAdd(cone.Slope * d.Z, root.Depth, radius) >= 0)
                        roots[accepted++] = root;
                count = accepted;
                break;
            }
            case SphereSurface3d sphere:
            {
                Span<double> parameters = stackalloc double[3];
                if (!new Sphere3d(sphere.Frame.Origin, sphere.Radius).TryIntersectLine(ray, parameters, out count))
                    return false;
                for (var i = 0; i < count; i++)
                    roots[i] = new(parameters[i], count == 1);
                break;
            }
            case TorusSurface3d torus:
                return TryTorus(torus, ray, range, roots, out count, cancellationToken);
            default:
                return false;
        }
        var kept = 0;
        foreach (var root in roots[..count])
            if (range.Contains(root.Depth))
                roots[kept++] = root;
        count = kept;
        return true;
    }

    private static int Quadratic(double a, double b, double c, Span<OrthographicRayRoot> roots)
    {
        if (Math.Abs(a) <= 1e-14 * (1 + Math.Abs(b)))
        {
            if (Math.Abs(b) <= 1e-300)
                return 0;
            roots[0] = new(-c / b, false);
            return 1;
        }
        var band = 1e-12 * (b * b + Math.Abs(a * c));
        var discriminant = Math.FusedMultiplyAdd(-4 * a, c, b * b);
        if (discriminant < -band)
            return 0;
        if (discriminant <= band)
        {
            roots[0] = new(-b / (2 * a), true);
            return 1;
        }
        var q = -.5 * (b + Math.CopySign(Math.Sqrt(discriminant), b));
        var first = q / a;
        var second = c / q;
        roots[0] = new(Math.Min(first, second), false);
        roots[1] = new(Math.Max(first, second), false);
        return 2;
    }

    private static bool TryTorus(TorusSurface3d torus, Line3d ray, ParameterInterval range,
        Span<OrthographicRayRoot> roots, out int count, CancellationToken cancellationToken)
    {
        count = 0;
        var p = torus.Frame.ToLocal(ray.Origin);
        var d = torus.Frame.ToLocal(ray.Direction);
        var major = torus.MajorRadius;
        var minor = torus.MinorRadius;
        var margin = .5 * minor + 1e-9 * major;
        var halfHeight = minor + margin;
        var span = range;
        if (Math.Abs(d.Z) > 1e-300)
        {
            if (!span.TryIntersect(new((-halfHeight - p.Z) / d.Z, (halfHeight - p.Z) / d.Z), out span))
                return true;
        }
        else if (Math.Abs(p.Z) > halfHeight)
            return true;
        if (!WithinRadius(major + halfHeight, out var outer) || !span.TryIntersect(outer, out span))
            return true;

        var hits = new List<OrthographicRayRoot>(4);
        var fine = 1e-3 * minor;
        if (major > halfHeight && WithinRadius(major - halfHeight, out var inner))
        {
            if (!Search(span.Min, Math.Min(span.Max, inner.Min)) || !Search(Math.Max(span.Min, inner.Max), span.Max))
                return false;
        }
        else if (!Search(span.Min, span.Max))
            return false;

        hits.Sort(static (a, b) => a.Depth.CompareTo(b.Depth));
        foreach (var root in hits)
        {
            if (count != 0 && root.Depth - roots[count - 1].Depth <= fine && root.Grazing == roots[count - 1].Grazing)
                continue;
            if (count == roots.Length)
                return false;
            roots[count++] = root;
        }
        return true;

        bool WithinRadius(double radius, out ParameterInterval interval)
        {
            var radialSpeed = double.Hypot(d.X, d.Y);
            if (radialSpeed <= 1e-150)
            {
                interval = new(double.NegativeInfinity, double.PositiveInfinity);
                return double.Hypot(p.X, p.Y) <= radius;
            }
            var x = d.X / radialSpeed;
            var y = d.Y / radialSpeed;
            var distance = Math.Abs(Math.FusedMultiplyAdd(p.X, y, -p.Y * x));
            interval = default;
            if (distance > radius)
                return false;
            var center = -Math.FusedMultiplyAdd(p.X, x, p.Y * y) / radialSpeed;
            var half = CircularLineIntersection.HalfChordLength(radius, distance) / radialSpeed;
            interval = new(center - half, center + half);
            return true;
        }

        double SignedDistance(double t)
        {
            var x = Math.FusedMultiplyAdd(d.X, t, p.X);
            var y = Math.FusedMultiplyAdd(d.Y, t, p.Y);
            var z = Math.FusedMultiplyAdd(d.Z, t, p.Z);
            return double.Hypot(double.Hypot(x, y) - major, z) - minor;
        }

        bool Search(double start, double end)
        {
            if (!(end > start))
                return true;
            var divisions = (int)Math.Clamp(Math.Ceiling((end - start) / (.25 * minor)), 8, 1_000_000);
            var remaining = 1_000_000;
            var previous = start;
            var value = SignedDistance(start);
            for (var i = 1; i <= divisions; i++)
            {
                var next = double.Lerp(start, end, i / (double)divisions);
                var nextValue = SignedDistance(next);
                if (!Visit(previous, next, value, nextValue))
                    return false;
                (previous, value) = (next, nextValue);
            }
            return true;

            bool Visit(double lo, double hi, double a, double b)
            {
                if (--remaining == 0)
                    return false;
                if ((remaining & 255) == 0)
                    cancellationToken.ThrowIfCancellationRequested();
                if (a != 0 && b != 0 && (a < 0) != (b < 0))
                {
                    for (var i = 0; i < 80; i++)
                    {
                        var mid = double.Lerp(lo, hi, .5);
                        if (mid == lo || mid == hi)
                            break;
                        if ((SignedDistance(mid) < 0) == (a < 0))
                            lo = mid;
                        else
                            hi = mid;
                    }
                    hits.Add(new(double.Lerp(lo, hi, .5), false));
                    return true;
                }
                if (Math.Abs(a) + Math.Abs(b) > hi - lo)
                    return true;
                var middle = double.Lerp(lo, hi, .5);
                var center = SignedDistance(middle);
                if (hi - lo <= fine || middle == lo || middle == hi)
                {
                    if (a == 0)
                        AddExact(lo);
                    if (b == 0)
                        AddExact(hi);
                    if (center == 0)
                        AddExact(middle);
                    else if (center > 0 && center <= a && center <= b && lo > start && hi < end &&
                        center < 1e-4 * Math.Max(minor, 1e-9 * major))
                        hits.Add(new(middle, true));
                    return true;
                }
                return Visit(lo, middle, a, center) && Visit(middle, hi, center, b);
            }
        }

        void AddExact(double t)
        {
            var x = Math.FusedMultiplyAdd(d.X, t, p.X);
            var y = Math.FusedMultiplyAdd(d.Y, t, p.Y);
            var z = Math.FusedMultiplyAdd(d.Z, t, p.Z);
            var rho = double.Hypot(x, y);
            var speed = ((rho - major) * ((x * d.X + y * d.Y) / rho) + z * d.Z) / minor;
            hits.Add(new(t, Math.Abs(speed) < 1e-6));
        }
    }
}
