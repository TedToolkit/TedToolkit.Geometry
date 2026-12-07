// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's deform/surface_map.rs.

namespace TedToolkit.Geometry;

/// <summary>Determines how points' offsets from a base surface follow a target surface.</summary>
public enum SurfaceMorphOffsetMode
{
    /// <summary>Carries the signed height onto the target normal and keeps the tangential residual.</summary>
    NormalToNormal,
    /// <summary>Carries the full spatial offset directly.</summary>
    Translate,
}

/// <summary>Controls point projection, chart correspondence and blending for a surface morph.</summary>
/// <param name="ProjectionDirection">A finite projection direction, or null for closest-point projection.</param>
/// <param name="OffsetMode">How to carry the offset from the projected point.</param>
/// <param name="Scale">The finite blend factor from identity at zero to the full morph at one.</param>
/// <param name="SwapUV">Whether to exchange normalized axes before applying either flip.</param>
/// <param name="FlipU">Whether to reverse the normalized target U direction.</param>
/// <param name="FlipV">Whether to reverse the normalized target V direction.</param>
/// <param name="BaseForward">Whether the logical base normal follows the natural normal.</param>
/// <param name="TargetForward">Whether the logical target normal follows the natural normal.</param>
/// <param name="Tolerance">The finite positive residual tolerance for directional projection.</param>
public sealed record SurfaceMorphOptions(Vector3d? ProjectionDirection = null,
    SurfaceMorphOffsetMode OffsetMode = SurfaceMorphOffsetMode.NormalToNormal, double Scale = 1,
    bool SwapUV = false, bool FlipU = false, bool FlipV = false, bool BaseForward = true, bool TargetForward = true,
    double Tolerance = 1e-6);

/// <summary>Maps spatial points between two parameterized surface rectangles.</summary>
public sealed partial class SurfaceMorphMap
{
    private readonly ISurface3d _baseSurface;
    private readonly ISurface3d _targetSurface;
    private readonly Bounds2d _baseDomain;
    private readonly Bounds2d _targetDomain;
    private readonly SurfaceMorphOptions _options;
    private readonly SurfaceProjector _projector;
    private readonly DirectionalSurface? _directional;

    /// <summary>Creates a reusable surface morph with bounded base and target charts.</summary>
    /// <param name="baseSurface">The surface onto which source points project.</param>
    /// <param name="baseDomain">The finite base rectangle used for projection and normalization.</param>
    /// <param name="targetSurface">The surface to which normalized parameters map.</param>
    /// <param name="targetDomain">The finite target rectangle.</param>
    /// <param name="options">The projection, chart and blend options.</param>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentException">The charts, direction, blend factor or tolerance are invalid.</exception>
    public SurfaceMorphMap(ISurface3d baseSurface, Bounds2d baseDomain, ISurface3d targetSurface,
        Bounds2d targetDomain, SurfaceMorphOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(baseSurface);
        ArgumentNullException.ThrowIfNull(targetSurface);
        ValidateDomain(baseDomain, nameof(baseDomain));
        ValidateDomain(targetDomain, nameof(targetDomain));
        _baseSurface = baseSurface;
        _targetSurface = targetSurface;
        _baseDomain = baseDomain;
        _targetDomain = targetDomain;
        _options = options ?? new();
        if (!double.IsFinite(_options.Scale) || !(_options.Tolerance > 0 && double.IsFinite(_options.Tolerance)) ||
            _options.OffsetMode is not (SurfaceMorphOffsetMode.NormalToNormal or SurfaceMorphOffsetMode.Translate))
            throw new ArgumentException("The offset mode, scale or projection tolerance is invalid.", nameof(options));
        if (_options.ProjectionDirection is { } direction)
        {
            if (!direction.TryNormalizeDirection(out var axis))
                throw new ArgumentException("The projection requires a finite nonzero direction.", nameof(options));
            _directional = new(baseSurface, baseDomain.Midpoint, axis);
        }
        _projector = new SurfaceProjector((ISurface3d?)_directional ?? baseSurface, baseDomain, periodU: null, periodV: null);
    }

    /// <summary>Projects and maps one spatial point.</summary>
    /// <param name="point">The finite point in the base surface's model space.</param>
    /// <param name="mapped">The deformed point on success, or the default value.</param>
    /// <returns>True when the point can be mapped and the result is finite.</returns>
    public bool TryMapPoint(Point3d point, out Point3d mapped)
    {
        mapped = default;
        if (!point.IsFinite)
            return false;
        if (_options.Scale == 0)
        {
            mapped = point;
            return true;
        }

        try
        {
            if (!TryProject(point, out var uv))
                return false;
            var target = ToTargetParameters(uv);
            var basePoint = _baseSurface.Evaluate(uv.X, uv.Y);
            var targetPoint = _targetSurface.Evaluate(target.X, target.Y);
            var displacement = targetPoint.OffsetFrom(basePoint);
            if (_options.OffsetMode == SurfaceMorphOffsetMode.NormalToNormal)
            {
                if (!TryGetNormal(_baseSurface, uv, _options.BaseForward, out var baseNormal) ||
                    !TryGetNormal(_targetSurface, target, _options.TargetForward, out var targetNormal))
                    return false;
                var direction = _directional?.Direction ?? baseNormal;
                var height = point.OffsetFrom(basePoint).Dot(direction);
                displacement = displacement.Add(targetNormal.Subtract(direction).Scale(height));
            }
            var output = point.Along(displacement, _options.Scale);
            if (!output.IsFinite)
                return false;
            mapped = output;
            return true;
        }
        catch (Exception exception) when (exception is ArgumentOutOfRangeException or ArithmeticException)
        {
            return false;
        }
    }

    private bool TryProject(Point3d point, out Point2d uv)
    {
        uv = default;
        if (_directional is null && _baseSurface is PlanarSurface3d plane)
            return TryProjectPlane(plane, point, out uv);
        var projectedPoint = _directional?.Flatten(point) ?? point;
        if (!projectedPoint.IsFinite || !_projector.TryProject(projectedPoint, out var projection) ||
            _directional is not null && projection.Distance > _options.Tolerance)
            return false;
        uv = projection.Parameters;
        return true;
    }

    private bool TryProjectPlane(PlanarSurface3d plane, Point3d target, out Point2d uv)
    {
        uv = default;
        if (SurfaceProjector.ProjectPlaneDisplacement(plane, target.OffsetFrom(plane.Origin)) is not { IsFinite: true } free)
            return false;
        if (_baseDomain.Contains(free))
        {
            uv = free;
            return true;
        }

        var bestDistance = double.PositiveInfinity;
        var best = default(Point2d);
        var (u, v) = (_baseDomain.U, _baseDomain.V);
        Consider(varyU: true, v.Min, u, plane.AxisU);
        Consider(varyU: true, v.Max, u, plane.AxisU);
        Consider(varyU: false, u.Min, v, plane.AxisV);
        Consider(varyU: false, u.Max, v, plane.AxisV);
        uv = best;
        return double.IsFinite(bestDistance);

        void Consider(bool varyU, double fixedParameter, ParameterInterval interval, Vector3d axis)
        {
            var start = varyU ? new Point2d(interval.Min, fixedParameter) : new Point2d(fixedParameter, interval.Min);
            var origin = plane.Evaluate(start.X, start.Y);
            if (!axis.TryGetLengthAndDirection(out var length, out var direction))
                return;
            var varying = interval.Clamp(interval.Min + target.OffsetFrom(origin).Dot(direction) / length);
            var candidate = varyU ? new Point2d(varying, fixedParameter) : new Point2d(fixedParameter, varying);
            var distance = plane.Evaluate(candidate.X, candidate.Y).OffsetFrom(target).Length;
            if (distance < bestDistance)
                (best, bestDistance) = (candidate, distance);
        }
    }

    private Point2d ToTargetParameters(Point2d source)
    {
        var u = Math.Clamp((source.X - _baseDomain.Min.X) / _baseDomain.Width, 0, 1);
        var v = Math.Clamp((source.Y - _baseDomain.Min.Y) / _baseDomain.Height, 0, 1);
        if (_options.SwapUV)
            (u, v) = (v, u);
        return new(_targetDomain.U.Evaluate(_options.FlipU ? 1 - u : u),
            _targetDomain.V.Evaluate(_options.FlipV ? 1 - v : v));
    }

    private static bool TryGetNormal(ISurface3d surface, Point2d parameters, bool forward, out Vector3d normal)
    {
        normal = default;
        var (_, du, dv) = surface.EvaluateWithDerivatives(parameters.X, parameters.Y);
        if (!du.TryNormalizeDirection(out var u) || !dv.TryNormalizeDirection(out var v) ||
            !u.Cross(v).TryNormalizeDirection(out normal))
            return false;
        if (!forward)
            normal = normal.Scale(-1);
        return true;
    }

    private static void ValidateDomain(Bounds2d domain, string name)
    {
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentException("A morph requires finite parameter rectangles with positive spans.", name);
    }

    private sealed class DirectionalSurface : ISurface3d
    {
        private readonly ISurface3d _surface;
        private readonly Point3d _origin;
        private readonly Vector3d _x;
        private readonly Vector3d _y;

        internal DirectionalSurface(ISurface3d surface, Point2d center, Vector3d direction)
        {
            _surface = surface;
            _origin = surface.Evaluate(center.X, center.Y);
            Direction = direction;
            var helper = Math.Abs(direction.X) < .9 ? new Vector3d(1, 0, 0) : new(0, 1, 0);
            var cross = direction.Cross(helper);
            _x = cross.Divide(cross.Length);
            _y = direction.Cross(_x);
        }

        internal Vector3d Direction { get; }

        internal Point3d Flatten(Point3d point) => FlattenVector(point.OffsetFrom(_origin)).AsPoint();

        public Point3d Evaluate(double u, double v) => Flatten(_surface.Evaluate(u, v));

        public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
        {
            var (point, du, dv) = _surface.EvaluateWithDerivatives(u, v);
            return (Flatten(point), FlattenVector(du), FlattenVector(dv));
        }

        private Vector3d FlattenVector(Vector3d vector) => new(vector.Dot(_x), vector.Dot(_y), 0);
    }
}
