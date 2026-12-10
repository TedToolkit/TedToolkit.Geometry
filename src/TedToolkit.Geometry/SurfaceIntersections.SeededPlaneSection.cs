// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's blend/fillet_geom/surface_plane_curve.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A traced surface section with corresponding lifts on the surface and cutting plane.</summary>
/// <param name="Curve">The spatial section from the first contact to the second.</param>
/// <param name="SurfaceParameters">The section in the surface's UV chart.</param>
/// <param name="PlaneParameters">The section in the cutting plane's affine UV chart.</param>
/// <remarks>All curves use the same accumulated chord-length parameter. The UV coordinates of a section
/// crossing a closed seam stay continuous and can extend beyond the working rectangle by a whole period.</remarks>
public sealed record SurfacePlaneSectionTrace(BSplineCurve Curve, BSplineCurve SurfaceParameters, BSplineCurve PlaneParameters);

public static partial class SurfaceIntersections
{
    /// <summary>Traces the transverse section of a surface and an unbounded plane between two supplied contacts.</summary>
    /// <param name="surface">The surface evaluated in its original parameterization.</param>
    /// <param name="surfaceDomain">The finite working rectangle of the surface. A full closed direction can wrap.</param>
    /// <param name="plane">The unbounded cutting plane with its original affine parameterization.</param>
    /// <param name="start">The first point near the crossing.</param>
    /// <param name="end">The second point near the crossing.</param>
    /// <param name="section">The spatial section and synchronized parameter curves on success.</param>
    /// <param name="startDirection">The preferred leaving direction, or null to orient toward the end.</param>
    /// <param name="tolerance">The positive model-space tolerance for the contacts and fit.</param>
    /// <param name="maximumTurnRadians">The positive tangent turn allowed between consecutive march stations.</param>
    /// <param name="cancellationToken">Cancels the trace and fit.</param>
    /// <returns>True when the selected branch reaches the second contact and meets the quarter-point fit tests.</returns>
    /// <exception cref="ArgumentNullException">A support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain, point, direction, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token was canceled.</exception>
    public static bool TryTraceSurfacePlaneSection(ISurface3d surface, Bounds2d surfaceDomain, PlanarSurface3d plane,
        Point3d start, Point3d end, [NotNullWhen(true)] out SurfacePlaneSectionTrace? section,
        Vector3d? startDirection = null, double tolerance = 1e-6, double maximumTurnRadians = .1,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(plane);
        ValidateSectionTolerance(tolerance);
        if (!(surfaceDomain.Width > 0 && double.IsFinite(surfaceDomain.Width) &&
              surfaceDomain.Height > 0 && double.IsFinite(surfaceDomain.Height)))
            throw new ArgumentOutOfRangeException(nameof(surfaceDomain));
        if (surface is BSplineSurface spline)
            spline.ValidateActiveDomain(surfaceDomain, nameof(surfaceDomain));
        if (!start.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(start));
        if (!end.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(end));
        if (!(maximumTurnRadians > 0 && maximumTurnRadians < Math.PI))
            throw new ArgumentOutOfRangeException(nameof(maximumTurnRadians));
        var along = startDirection ?? end.OffsetFrom(start);
        if (startDirection.HasValue && !along.TryNormalizeDirection(out _))
            throw new ArgumentOutOfRangeException(nameof(startDirection));
        cancellationToken.ThrowIfCancellationRequested();
        section = null;
        var chord = end.OffsetFrom(start).Length;
        if (!(chord > 0 && double.IsFinite(chord)))
            return false;

        try
        {
            return new SeededPlaneSection(surface, surfaceDomain, plane, Math.Max(1, chord), tolerance,
                maximumTurnRadians, cancellationToken).TryTrace(start, end, along, chord, out section);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException or NotSupportedException)
        {
            return false;
        }
    }

    internal static bool TryTraceSurfacePlaneSectionWithFixedVEnds(ISurface3d surface, Bounds2d domain, PlanarSurface3d plane,
        Point3d start, Point2d startUv, Point3d end, Point2d endUv, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out SurfacePlaneSectionTrace? section)
    {
        section = null;
        cancellationToken.ThrowIfCancellationRequested();
        var direction = end.OffsetFrom(start);
        var chord = direction.Length;
        if (!(chord > 0 && double.IsFinite(chord) && tolerance > 0 && double.IsFinite(tolerance)) ||
            !domain.Contains(startUv) || !domain.Contains(endUv))
            return false;
        try
        {
            return new SeededPlaneSection(surface, domain, plane, Math.Max(1, chord), tolerance, .1, cancellationToken)
                .TryTraceFixedVEnds(start, startUv, end, endUv, direction, chord, out section);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException or NotSupportedException)
        {
            return false;
        }
    }

    private sealed partial class SeededPlaneSection
    {
        private const int MaximumStations = 100_000;
        private readonly ISurface3d _surface;
        private readonly Bounds2d _domain;
        private readonly PlanarSurface3d _plane;
        private readonly Vector3d _normal;
        private readonly ParameterInterval? _periodU;
        private readonly ParameterInterval? _periodV;
        private readonly SurfaceProjector? _projector;
        private readonly double _scale;
        private readonly double _tolerance;
        private readonly double _turn;
        private readonly CancellationToken _cancellationToken;

        internal SeededPlaneSection(ISurface3d surface, Bounds2d domain, PlanarSurface3d plane, double scale,
            double tolerance, double turn, CancellationToken cancellationToken)
        {
            _surface = surface;
            _domain = domain;
            _plane = plane;
            if (!plane.AxisU.TryNormalizeDirection(out var u) || !plane.AxisV.TryNormalizeDirection(out var v) ||
                !u.Cross(v).TryNormalizeDirection(out _normal))
                throw new ArithmeticException("The plane normal cannot be represented.");
            _scale = scale;
            _tolerance = tolerance;
            _turn = turn;
            _cancellationToken = cancellationToken;
            (_periodU, _periodV) = ReadPeriods(surface, domain, tolerance);
            if (surface is not BSplineSurface)
                _projector = new(surface, domain, _periodU, _periodV);
        }

        private readonly record struct Station(Point2d Uv, Point3d Position, Vector3d Tangent, Vector2d Rate);

        internal bool TryTrace(Point3d start, Point3d end, Vector3d direction, double chord,
            [NotNullWhen(true)] out SurfacePlaneSectionTrace? section)
        {
            section = null;
            return TryContact(start, out var first) && TryContact(end, out var last) &&
                TryMarch(first, last, direction, chord, out section);
        }

        internal bool TryTraceFixedVEnds(Point3d start, Point2d first, Point3d end, Point2d last, Vector3d direction,
            double chord, [NotNullWhen(true)] out SurfacePlaneSectionTrace? section)
        {
            section = null;
            return TryFixedVContact(start, ref first) && TryFixedVContact(end, ref last) &&
                TryMarch(first, last, direction, chord, out section);
        }

        private bool TryFixedVContact(Point3d target, ref Point2d uv)
        {
            // A rail contact owns its V boundary. Correct in U so the first or
            // last station cannot leave the working surface through that boundary.
            if (!(Math.Abs(target.OffsetFrom(_plane.Origin).Dot(_normal)) <= _tolerance) ||
                !(_surface.Evaluate(uv.X, uv.Y).OffsetFrom(target).Length <= _tolerance) ||
                !TryCorrect(ref uv, nearest: false, holdV: true) || !TryMap(uv, out var mapped))
                return false;
            uv = mapped;
            return _surface.Evaluate(uv.X, uv.Y).OffsetFrom(target).Length <= _tolerance;
        }

        private bool TryMarch(Point2d first, Point2d last, Vector3d direction, double chord,
            [NotNullWhen(true)] out SurfacePlaneSectionTrace? section)
        {
            section = null;
            if (!TryStation(first, direction, out var current))
                return false;
            var endPoint = _surface.Evaluate(last.X, last.Y);
            var step = chord / 16;
            var stations = new List<Station> { current };
            for (var attempt = 0; attempt < MaximumStations; attempt++)
            {
                _cancellationToken.ThrowIfCancellationRequested();
                var remaining = endPoint.OffsetFrom(current.Position);
                if (remaining.Length <= 1.5 * step && remaining.Dot(current.Tangent) >= -_tolerance)
                {
                    var aligned = Near(last, current.Uv);
                    if (!TryStation(aligned, current.Tangent, out var finish))
                        return false;
                    if (remaining.Length > 1e-12 * _scale)
                        stations.Add(finish);
                    else if (stations.Count > 1)
                        stations[^1] = finish;
                    return stations.Count > 1 && TryFit(stations, out section);
                }
                var predicted = Step(current.Uv, current.Rate, step);
                if (!TryMap(predicted, out _))
                    return false;
                if (TryCorrect(ref predicted, nearest: false) && TryStation(predicted, current.Tangent, out var next))
                {
                    var turn = Math.Atan2(next.Tangent.Cross(current.Tangent).Length, next.Tangent.Dot(current.Tangent));
                    if (turn <= _turn && next.Position.OffsetFrom(current.Position).Dot(current.Tangent) > 1e-12 * _scale)
                    {
                        stations.Add(next);
                        current = next;
                        if (turn < _turn / 4)
                            step *= 1.5;
                        continue;
                    }
                }
                step /= 2;
                if (step < 1e-9 * _scale)
                    return false;
            }
            return false;
        }

        private bool TryContact(Point3d target, out Point2d uv)
        {
            uv = default;
            if (Math.Abs(target.OffsetFrom(_plane.Origin).Dot(_normal)) > _tolerance)
                return false;
            if (_surface is BSplineSurface spline)
            {
                if (!spline.TryDropPoint(target, out var hit, _domain, SurfacePointDropMode.OnSurface, _tolerance))
                    return false;
                uv = hit.Parameters;
            }
            else
            {
                if (!_projector!.TryProject(target, out var hit, _tolerance))
                    return false;
                uv = hit.Parameters;
            }
            if (!TryCorrect(ref uv, nearest: true) || !TryMap(uv, out var mapped))
                return false;
            uv = mapped;
            return _surface.Evaluate(uv.X, uv.Y).OffsetFrom(target).Length <= _tolerance;
        }

        private bool TryCorrect(ref Point2d uv, bool nearest, bool holdV = false)
        {
            var residualLimit = Math.Min(1e-12 * _scale, _tolerance / 64);
            for (var attempt = 0; attempt < 40; attempt++)
            {
                if (!TryMap(uv, out var mapped))
                    return false;
                var (point, u, v) = _surface.EvaluateWithDerivatives(mapped.X, mapped.Y);
                var signed = point.OffsetFrom(_plane.Origin).Dot(_normal);
                var gu = u.Dot(_normal);
                var gv = v.Dot(_normal);
                var rate = new Vector2d(gu, holdV ? 0 : gv);
                if (nearest)
                {
                    var lu = u.Length;
                    var lv = v.Length;
                    if (!(lu > 0 && lv > 0))
                        return false;
                    var skew = u.Divide(lu).Dot(v.Divide(lv));
                    rate = new((gu / lu - skew * (gv / lv)) / lu, (gv / lv - skew * (gu / lu)) / lv);
                }
                var size = Math.Max(Math.Abs(rate.X), Math.Abs(rate.Y));
                if (!(size > 0 && double.IsFinite(size)))
                    return false;
                rate = new(rate.X / size, rate.Y / size);
                var denominator = rate.X * gu + rate.Y * gv;
                if (!(denominator > 0 && double.IsFinite(denominator) && double.IsFinite(signed)))
                    return false;
                if (Math.Abs(signed) <= residualLimit)
                    return true;
                uv = Step(uv, rate, -signed / denominator);
            }
            return false;
        }

        private bool TryStation(Point2d uv, Vector3d direction, out Station station)
        {
            station = default;
            if (!TryMap(uv, out var mapped))
                return false;
            var (point, u, v) = _surface.EvaluateWithDerivatives(mapped.X, mapped.Y);
            var gu = u.Dot(_normal);
            var gv = v.Dot(_normal);
            var size = Math.Max(Math.Abs(gu), Math.Abs(gv));
            if (!(size > 0 && double.IsFinite(size)))
                return false;
            gu /= size;
            gv /= size;
            var along = u.Scale(gv).Subtract(v.Scale(gu));
            var speed = along.Length;
            if (!(speed > 0 && double.IsFinite(speed)) || !along.TryNormalizeDirection(out var tangent))
                return false;
            var sign = tangent.Dot(direction) < 0 ? -1 : 1;
            station = new(uv, point, tangent.Scale(sign), new(sign * gv / speed, -sign * gu / speed));
            return true;
        }

        private Point2d Near(Point2d uv, Point2d reference) =>
            new(Near(uv.X, reference.X, _periodU), Near(uv.Y, reference.Y, _periodV));

        private static double Near(double value, double reference, ParameterInterval? period) =>
            period is { } p ? value + p.Length * Math.Round((reference - value) / p.Length) : value;

        private bool TryMap(Point2d uv, out Point2d mapped)
        {
            mapped = new(Map(uv.X, _domain.U, _periodU), Map(uv.Y, _domain.V, _periodV));
            return mapped.IsFinite;
        }

        private static double Map(double value, ParameterInterval domain, ParameterInterval? period)
        {
            if (period is { } p && !p.Contains(value))
            {
                var remainder = (value - p.Min) % p.Length;
                return p.Clamp(p.Min + (remainder < 0 ? remainder + p.Length : remainder));
            }
            var slack = 1e-12 * (1 + Math.Max(Math.Abs(domain.Min), Math.Abs(domain.Max)));
            return domain.Contains(value, slack) ? domain.Clamp(value) : double.NaN;
        }

        private static Point2d Step(Point2d point, Vector2d direction, double distance) =>
            new(point.X + direction.X * distance, point.Y + direction.Y * distance);

        private static (ParameterInterval? U, ParameterInterval? V) ReadPeriods(ISurface3d surface, Bounds2d domain, double tolerance) =>
            surface switch
            {
                BSplineSurface spline => (spline.IsClosed(SurfaceParameterAxis.U, domain, tolerance) ? domain.U : null,
                    spline.IsClosed(SurfaceParameterAxis.V, domain, tolerance) ? domain.V : null),
                PeriodicSplineSurface3d periodic => (periodic.IsPeriodicU && domain.U == periodic.DomainU ? domain.U : null,
                    periodic.IsPeriodicV && domain.V == periodic.DomainV ? domain.V : null),
                TorusSurface3d => (Angular(domain.U), Angular(domain.V)),
                CylinderSurface3d or ConeSurface3d or SphereSurface3d => (Angular(domain.U), null),
                PlacedRevolutionSurface3d revolution => revolution.ProfileParameterFirst
                    ? (Profile(domain.U, revolution.ProfilePeriod), Angular(domain.V))
                    : (Angular(domain.U), Profile(domain.V, revolution.ProfilePeriod)),
                _ => (null, null),
            };

        private static ParameterInterval? Angular(ParameterInterval domain) => Profile(domain, Math.Tau);

        private static ParameterInterval? Profile(ParameterInterval domain, double? period) =>
            period is { } length && Math.Abs(domain.Length - length) <= 1e-12 * length ? domain : null;
    }
}
