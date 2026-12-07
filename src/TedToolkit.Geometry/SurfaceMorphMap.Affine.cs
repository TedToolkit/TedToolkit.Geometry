// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the affine region of SolidCore's deform/surface_map.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class SurfaceMorphMap
{
    /// <summary>Certifies a single affine transform for the entire supplied model-space box.</summary>
    /// <param name="bounds">A finite axis-aligned enclosure of the points to map.</param>
    /// <param name="transform">The affine map on success, or the default mapping.</param>
    /// <returns>True when the deformation is zero or both surfaces are planes and no source point is clamped.</returns>
    public bool TryGetAffineTransform(Bounds3d bounds, out Transform3d transform)
    {
        transform = default;
        var low = bounds.Min;
        var high = bounds.Max;
        if (!low.IsFinite || !high.IsFinite || low.X > high.X || low.Y > high.Y || low.Z > high.Z)
            return false;
        if (_options.Scale == 0)
            return true;
        if (_baseSurface is not PlanarSurface3d source || _targetSurface is not PlanarSurface3d target ||
            !TryReadProjectionGradients(source, out var gradientU, out var gradientV))
            return false;

        var delta = new RoundedVector3d(new(low.X, high.X), new(low.Y, high.Y), new(low.Z, high.Z)) -
            new RoundedVector3d(source.Origin);
        var projectedU = gradientU.Dot(delta);
        var projectedV = gradientV.Dot(delta);
        if (!projectedU.IsFinite || !_baseDomain.U.Contains(projectedU.Low) || !_baseDomain.U.Contains(projectedU.High) ||
            !projectedV.IsFinite || !_baseDomain.V.Contains(projectedV.Low) || !_baseDomain.V.Contains(projectedV.High))
            return false;

        try
        {
            var sourceUv = _baseDomain.Min;
            var anchor = source.Evaluate(sourceUv.X, sourceUv.Y);
            var targetUv = ToTargetParameters(sourceUv);
            var targetAnchor = target.Evaluate(targetUv.X, targetUv.Y);
            var alongU = ToTargetParameters(new(_baseDomain.Max.X, sourceUv.Y));
            var alongV = ToTargetParameters(new(sourceUv.X, _baseDomain.Max.Y));
            var targetU = target.Evaluate(alongU.X, alongU.Y).OffsetFrom(targetAnchor).Divide(_baseDomain.Width);
            var targetV = target.Evaluate(alongV.X, alongV.Y).OffsetFrom(targetAnchor).Divide(_baseDomain.Height);
            var normalChange = default(Vector3d);
            var heightDirection = default(Vector3d);
            if (_options.OffsetMode == SurfaceMorphOffsetMode.NormalToNormal)
            {
                if (!TryGetNormal(source, sourceUv, _options.BaseForward, out var normal) ||
                    !TryGetNormal(target, targetUv, _options.TargetForward, out var targetNormal))
                    return false;
                heightDirection = _directional?.Direction ?? normal;
                normalChange = targetNormal.Subtract(heightDirection);
            }

            var u = Midpoint(gradientU);
            var v = Midpoint(gradientV);
            var x = MapVector(new(1, 0, 0), u.X, v.X);
            var y = MapVector(new(0, 1, 0), u.Y, v.Y);
            var z = MapVector(new(0, 0, 1), u.Z, v.Z);
            var linear = new Transform3d(default, x, y, z);
            var mappedAnchor = anchor.Along(targetAnchor.OffsetFrom(anchor), _options.Scale);
            var origin = mappedAnchor.Along(linear.Transform(anchor.OffsetFrom(default)), -1);
            if (!origin.IsFinite || !x.IsFinite || !y.IsFinite || !z.IsFinite)
                return false;
            transform = new(origin, x, y, z);
            return true;

            Vector3d MapVector(Vector3d direction, double du, double dv)
            {
                var projected = source.AxisU.Scale(du).Add(source.AxisV.Scale(dv));
                var targetVector = targetU.Scale(du).Add(targetV.Scale(dv));
                var height = direction.Subtract(projected).Dot(heightDirection);
                return direction.Add(targetVector.Subtract(projected).Add(normalChange.Scale(height)).Scale(_options.Scale));
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private bool TryReadProjectionGradients(PlanarSurface3d source, out RoundedVector3d u, out RoundedVector3d v)
    {
        u = v = default;
        var uScale = source.AxisU.MaximumMagnitude;
        var vScale = source.AxisV.MaximumMagnitude;
        var x = new RoundedVector3d(source.AxisU) / uScale;
        var y = new RoundedVector3d(source.AxisV) / vScale;
        var normal = x.Cross(y);
        var squared = normal.LengthSquared();
        if (!(squared.Low > 0 && squared.IsFinite))
            return false;
        u = y.Cross(normal) / squared / uScale;
        v = normal.Cross(x) / squared / vScale;
        if (_directional is { } directional)
        {
            var axis = new RoundedVector3d(directional.Direction);
            var dot = normal.Dot(axis);
            if (!dot.IsFinite || dot.Low <= 0 && dot.High >= 0)
                return false;
            u -= normal * (u.Dot(axis) / dot);
            v -= normal * (v.Dot(axis) / dot);
        }
        return u.IsFinite && v.IsFinite;
    }

    private static Vector3d Midpoint(RoundedVector3d vector) => new(
        .5 * vector.X.Low + .5 * vector.X.High,
        .5 * vector.Y.Low + .5 * vector.Y.High,
        .5 * vector.Z.Low + .5 * vector.Z.High);
}
