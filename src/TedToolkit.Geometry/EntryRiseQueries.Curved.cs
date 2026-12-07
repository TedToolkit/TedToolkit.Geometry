// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cylinder, sphere, cone, and torus rise solvers in solidcore/src/geom/entry_rise.rs.

namespace TedToolkit.Geometry;

public static partial class EntryRiseQueries
{
    private static double GetCylinderRise(AnalyticSurfaceDefinition.Cylinder cylinder, Point3d foot,
        Vector3d faceNormal, Vector3d normal, double reach)
    {
        const int samples = 64;
        var radius = cylinder.Radius;
        var axis = cylinder.Axis;
        if (!PositiveFinite(radius) || !PositiveFinite(reach) ||
            Unit(Transverse(foot.OffsetFrom(cylinder.Origin), axis)) is not { } u)
            return 0;
        var v = axis.Cross(u);
        var sign = faceNormal.Dot(u) >= 0 ? 1d : -1;
        var nu = normal.Dot(u);
        var nv = normal.Dot(v);
        var na = Math.Abs(normal.Dot(axis));
        var radial = double.Hypot(nu, nv);
        if (!(radial > 1e-9))
            return 0;
        var cos = nu / radial;
        var sin = nv / radial;
        var ratio = reach / radius;
        var min = Math.Max(-1, -sin - ratio);
        var max = Math.Min(1, -sin + ratio);
        if (!(min <= max))
            return 0;

        var bestIndex = 0;
        var best = -1d;
        for (var i = 0; i <= samples; i++)
        {
            var value = At(Station(i));
            if (value > best)
                (bestIndex, best) = (i, value);
        }
        var refined = Maximize(Station(Math.Max(0, bestIndex - 1)), Station(Math.Min(samples, bestIndex + 1)), 40, At);
        return Math.Max(best, Math.Max(refined, At(Math.Clamp(-sin, min, max))));

        double Station(int i) => min + (max - min) * i / samples;
        double At(double t)
        {
            t = Math.Clamp(t, -1, 1);
            var along = t + sin;
            var radiusTerm = radius / radial * (sign * Math.Sqrt(Math.Max(0, 1 - t * t)) - cos);
            var axialTerm = na / radial * Math.Sqrt(Math.Max(0, reach * reach - radius * radius * along * along));
            return Nonnegative(radiusTerm + axialTerm);
        }
    }

    private static double GetSphereRise(AnalyticSurfaceDefinition.Sphere sphere, Point3d foot, Vector3d faceNormal,
        Vector3d normal, double reach)
    {
        var radius = sphere.Radius;
        if (!PositiveFinite(radius) || !PositiveFinite(reach) || Unit(foot.OffsetFrom(sphere.Center)) is not { } outward)
            return 0;
        var cosine = Math.Clamp(faceNormal.Dot(normal), 0, 1);
        var sine = Math.Sqrt(Math.Max(0, 1 - cosine * cosine));
        var ratio = reach / radius;
        var outside = faceNormal.Dot(outward) >= 0;
        var edgeSine = outside ? Math.Max(0, sine - ratio) : Math.Min(1, sine + ratio);
        var edgeCosine = Math.Sqrt(Math.Max(0, 1 - edgeSine * edgeSine));
        return Nonnegative(radius * (outside ? edgeCosine - cosine : cosine - edgeCosine));
    }

    private static double GetConeRise(AnalyticSurfaceDefinition.Cone cone, Point3d foot, Vector3d faceNormal,
        Vector3d normal, double reach, Bounds3d? bounds)
    {
        if (!(cone.HalfAngleRadians > 0 && cone.HalfAngleRadians < Math.PI / 2) || !PositiveFinite(reach))
            return 0;
        var axis = cone.Axis;
        var relative = foot.OffsetFrom(cone.Apex);
        if (Unit(Transverse(relative, axis)) is not { } u)
            return 0;
        var v = axis.Cross(u);
        var (sa, ca) = Math.SinCos(cone.HalfAngleRadians);
        var generator = axis.Scale(ca).Add(u.Scale(sa));
        var t0 = Math.Max(0, relative.Dot(generator));
        var sign = faceNormal.Dot(u.Scale(ca).Subtract(axis.Scale(sa))) >= 0 ? 1d : -1;
        var g0n = generator.Dot(normal);
        var f = generator.Subtract(normal.Scale(g0n)).Scale(t0);
        var constant = f.LengthSquared - reach * reach;
        var cap = bounds is { } box && IsFiniteBox(box)
            ? Math.Max(box.Max.OffsetFrom(cone.Apex).Length, box.Min.OffsetFrom(cone.Apex).Length) + box.Max.OffsetFrom(box.Min).Length
            : t0 + reach * 100;
        var local = Math.Min(Math.PI, 2 * reach / Math.Max(1e-6, t0 * sa));
        var bestTheta = 0d;
        var best = At(0);
        var step = local / 32;
        Scan(-local, local);
        Scan(0, Math.Tau);
        return Math.Max(best, Maximize(bestTheta - step, bestTheta + step, 32, At));

        void Scan(double lo, double hi)
        {
            const int count = 64;
            for (var i = 0; i <= count; i++)
            {
                var theta = lo + (hi - lo) * i / count;
                var height = At(theta);
                if (height > best)
                    (best, bestTheta, step) = (height, theta, (hi - lo) / count);
            }
        }

        double At(double theta)
        {
            var (sin, cos) = Math.SinCos(theta);
            var radial = u.Scale(cos).Add(v.Scale(sin));
            if (radial.Scale(ca).Subtract(axis.Scale(sa)).Scale(sign).Dot(normal) < -1e-9)
                return 0;
            var direction = axis.Scale(ca).Add(radial.Scale(sa));
            var along = direction.Dot(normal);
            var a = Math.Max(0, 1 - along * along);
            var b = direction.Subtract(normal.Scale(along)).Dot(f);
            if (a <= 1e-12)
                return constant <= 0 ? Nonnegative((along > 0 ? cap * along : 0) - t0 * g0n) : 0;
            var discriminant = b * b - a * constant;
            if (discriminant < 0)
                return 0;
            var root = Math.Sqrt(discriminant);
            var lo = Math.Max(0, (b - root) / a);
            var hi = Math.Min(cap, (b + root) / a);
            return hi >= lo ? Nonnegative(Math.Max(lo * along, hi * along) - t0 * g0n) : 0;
        }
    }

    private static double GetTorusRise(AnalyticSurfaceDefinition.Torus torus, Point3d foot, Vector3d faceNormal,
        Vector3d normal, double reach)
    {
        var (major, minor, axis, center) = (torus.MajorRadius, torus.MinorRadius, torus.Axis, torus.Center);
        if (!PositiveFinite(major) || !PositiveFinite(minor) || !PositiveFinite(reach) ||
            Unit(Transverse(foot.OffsetFrom(center), axis)) is not { } u ||
            Unit(foot.OffsetFrom(center.Along(u, major))) is not { } footNormal)
            return 0;
        var v = axis.Cross(u);
        var sign = faceNormal.Dot(footNormal) >= 0 ? 1d : -1;
        var maxSquared = reach * reach + 1e-9;
        var bound = reach + minor + 1e-9;
        var local = Math.Min(Math.PI, 2 * (reach + minor) / major);
        var broadened = Math.Max(local, Math.Acos(Math.Clamp(1 - 2 * (reach + minor) / major, -1, 1)));
        var best = 0d;
        var thetaBest = 0d;
        var phiBest = Math.Atan2(footNormal.Dot(axis), footNormal.Dot(u));
        var thetaStep = local / 16;
        Scan(-local, local);
        Scan(-broadened, broadened);
        Scan(0, Math.Tau);
        var phiStep = Math.Min(reach / minor, Math.PI / 4);
        for (var i = 0; i < 16; i++)
        {
            foreach (var (a, b) in ProbeOffsets(thetaStep, phiStep))
                if (TryEvaluate(thetaBest + a, phiBest + b) is { } height && height > best)
                    (best, thetaBest, phiBest) = (height, thetaBest + a, phiBest + b);
            thetaStep *= .5;
            phiStep *= .5;
        }
        return Nonnegative(best);

        Vector3d Radial(double theta)
        {
            var (sin, cos) = Math.SinCos(theta);
            return u.Scale(cos).Add(v.Scale(sin));
        }

        double? TryEvaluate(double theta, double phi)
        {
            var radial = Radial(theta);
            var (sin, cos) = Math.SinCos(phi);
            var sn = radial.Scale(cos).Add(axis.Scale(sin)).Scale(sign);
            if (sn.Dot(normal) < -1e-9)
                return null;
            var q = center.Along(radial, major + minor * cos).Along(axis, minor * sin);
            var delta = q.OffsetFrom(foot);
            var h = delta.Dot(normal);
            return Math.Max(0, delta.LengthSquared - h * h) <= maxSquared ? h : null;
        }

        void Scan(double lo, double hi)
        {
            for (var i = 0; i <= 32; i++)
            {
                var theta = lo + (hi - lo) * i / 32;
                if (ReadMeridian(theta) is { } found && found.Height > best)
                    (best, thetaBest, phiBest, thetaStep) = (found.Height, theta, found.Parameter, (hi - lo) / 32);
            }
        }

        (double Height, double Parameter)? ReadMeridian(double theta)
        {
            var radial = Radial(theta);
            var pc = center.Along(radial, major).OffsetFrom(foot);
            var along = pc.Dot(normal);
            if (Math.Max(0, pc.LengthSquared - along * along) > bound * bound)
                return null;
            var nr = radial.Dot(normal);
            var nz = axis.Dot(normal);
            var meridian = double.Hypot(nr, nz);
            var bestHeight = -1d;
            var bestPhi = 0d;
            if (meridian <= 1e-12)
            {
                for (var i = 0; i < 32; i++)
                    TryTake(Math.Tau * i / 32);
                return bestHeight >= 0 ? (bestHeight, bestPhi) : null;
            }
            var peak = Math.Atan2(nz, nr) + (sign > 0 ? 0 : Math.PI);
            var across = radial.Scale(nz).Subtract(axis.Scale(nr)).Divide(meridian);
            var sineCenter = pc.Dot(across) / (sign * minor);
            var lo = Math.Max(-1, sineCenter - reach / minor);
            var hi = Math.Min(1, sineCenter + reach / minor);
            if (!(lo <= hi))
                return null;
            var d0 = Math.Asin(lo);
            var d1 = Math.Asin(hi);
            double? first = null;
            var last = 0d;
            for (var i = 0; i <= 32; i++)
            {
                var delta = d0 + (d1 - d0) * i / 32;
                if (TryTake(peak + delta))
                {
                    first ??= delta;
                    last = delta;
                }
            }
            if (first is { } from)
            {
                ReadEdge(sign > 0 ? 0 : d0, from, last);
                if (sign < 0)
                    ReadEdge(d1, from, last);
            }
            return bestHeight >= 0 ? (bestHeight, bestPhi) : null;

            bool TryTake(double phi)
            {
                if (TryEvaluate(theta, phi) is not { } height)
                    return false;
                if (height > bestHeight)
                    (bestHeight, bestPhi) = (height, phi);
                return true;
            }

            void ReadEdge(double target, double from, double to)
            {
                if (from <= target && target <= to)
                    return;
                var inside = Math.Abs(target - from) < Math.Abs(target - to) ? from : to;
                for (var i = 0; i < 16; i++)
                {
                    var mid = .5 * (inside + target);
                    if (TryTake(peak + mid))
                        inside = mid;
                    else
                        target = mid;
                }
            }
        }
    }

    internal static (double U, double V)[] ProbeOffsets(double u, double v) =>
        [(u, 0), (-u, 0), (0, v), (0, -v), (u, v), (-u, -v), (u, -v), (-u, v)];

    private static bool PositiveFinite(double value) => value > 0 && double.IsFinite(value);
}
