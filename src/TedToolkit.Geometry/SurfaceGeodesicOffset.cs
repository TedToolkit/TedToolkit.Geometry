// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore/src/curve/geodesic_offset.rs.

namespace TedToolkit.Geometry;

/// <summary>The outcome of a geodesic offset that could not be constructed.</summary>
public enum GeodesicOffsetFailure
{
    /// <summary>No surface foot was found at a guide station.</summary>
    NoSurfaceFoot,
    /// <summary>The surface has no regular tangent plane at a sampled point.</summary>
    SingularSurface,
    /// <summary>The projected guide has no tangent at a station.</summary>
    NoGuideTangent,
    /// <summary>A geodesic crossed a nonperiodic edge of the requested parameter box.</summary>
    OutsideSurfaceDomain,
    /// <summary>Successive integrations reached the step limit without agreeing.</summary>
    IntegrationDidNotConverge,
    /// <summary>The fitted curve exceeded the requested midpoint tolerance at the station limit.</summary>
    FitPastTolerance,
}

/// <summary>Reports a geometric or numerical refusal during an offset.</summary>
public sealed class GeodesicOffsetException : InvalidOperationException
{
    /// <summary>Creates a refusal with a machine-readable reason.</summary>
    public GeodesicOffsetException(GeodesicOffsetFailure reason, string message) : base(message) => Reason = reason;

    /// <summary>Gets the reason the offset was refused.</summary>
    public GeodesicOffsetFailure Reason { get; }
}

/// <summary>A cubic fit to the ends of the geodesics launched from a guide.</summary>
/// <param name="Curve">The fitted curve, in the original guide parameters.</param>
/// <param name="MaximumMidpointError">The largest measured gap to a shot endpoint at a station midpoint.</param>
/// <param name="StationCount">The number of interpolation stations.</param>
public readonly record struct GeodesicOffsetResult(BSplineCurve Curve, double MaximumMidpointError, int StationCount);

/// <summary>Constructs approximate curves at a constant geodesic distance from a guide on a surface.</summary>
public static class SurfaceGeodesicOffset
{
    private const int InitialStationCount = 17;
    private const int MaximumStationCount = 1025;
    private const int InitialStepCount = 16;
    private const int MaximumStepCount = 4096;
    private static readonly ParameterInterval FullTurn = new(0, Math.Tau);

    /// <summary>Fires unit-speed geodesics perpendicular to the projected guide and fits their endpoints.</summary>
    /// <param name="surface">An analytic or spline surface with second partial derivatives.</param>
    /// <param name="domain">The increasing UV box, with wrapping only along axes covering a full period.</param>
    /// <param name="guide">The spatial curve projected onto the surface at each station.</param>
    /// <param name="interval">The finite increasing part of the guide to offset.</param>
    /// <param name="distance">The positive finite arc length of each geodesic in model units.</param>
    /// <param name="side">The left or right side with respect to the natural U-cross-V normal.</param>
    /// <param name="tolerance">The positive finite target for the measured fit deviation in model units.</param>
    /// <param name="cancellationToken">Cancels shooting and refinement.</param>
    /// <returns>The cubic fit and its measured midpoint error, which may exceed tolerance at the station limit.</returns>
    /// <exception cref="ArgumentException">An interval, side, distance, or tolerance is invalid.</exception>
    /// <exception cref="GeodesicOffsetException">A foot, tangent, or successful geodesic shot could not be obtained.</exception>
    /// <exception cref="NotSupportedException">The surface type has no supported second partials.</exception>
    public static GeodesicOffsetResult Create(ISurface3d surface, Bounds2d domain, ICurve3d guide,
        ParameterInterval interval, double distance, CurveOffsetSide side, double tolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(guide);
        if (!IsPositiveFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!IsPositiveFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (side is not (CurveOffsetSide.Left or CurveOffsetSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        if (!IsPositiveFinite(interval.Length) || interval.Min < guide.DomainStart || interval.Max > guide.DomainEnd)
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!IsPositiveFinite(domain.Width) || !IsPositiveFinite(domain.Height))
            throw new ArgumentOutOfRangeException(nameof(domain));
        cancellationToken.ThrowIfCancellationRequested();

        var shot = new Shot(surface, domain, guide, distance, side, tolerance * .1, cancellationToken);
        var stations = new Point3d[InitialStationCount];
        for (var i = 0; i < stations.Length; i++)
            stations[i] = shot.Shoot(interval.Evaluate((double)i / (stations.Length - 1)), i == stations.Length - 1);

        while (true)
        {
            var count = stations.Length;
            var parameters = new double[count];
            for (var i = 0; i < count; i++)
                parameters[i] = interval.Evaluate((double)i / (count - 1));
            var curve = BSplineCurve.Interpolate(stations, parameters);
            var maximumError = 0d;
            var refined = new Point3d[2 * count - 1];
            for (var i = 0; i < count - 1; i++)
            {
                var mid = interval.Evaluate((i + .5) / (count - 1));
                var midpoint = shot.Shoot(mid, false);
                maximumError = Math.Max(maximumError, curve.Evaluate(mid).OffsetFrom(midpoint).Length);
                refined[2 * i] = stations[i];
                refined[2 * i + 1] = midpoint;
            }
            if (maximumError <= tolerance || count == MaximumStationCount)
                return new(curve, maximumError, count);
            refined[^1] = stations[^1];
            stations = refined;
        }
    }

    // solidcore/src/curve/geodesic_offset.rs::geodesic_offset_between. Check the
    // same shooting problem at quarter stations without constructing another fit.
    internal static double GetExtensionQuarterError(ISurface3d surface, Bounds2d domain, ICurve3d guide,
        ParameterInterval interval, double distance, CurveOffsetSide side, double tolerance, GeodesicOffsetResult fit,
        CancellationToken cancellationToken)
    {
        var shot = new Shot(surface, domain, guide, distance, side, tolerance * .1, cancellationToken);
        var worst = 0d;
        var spans = fit.StationCount - 1;
        for (var i = 0; i < spans; i++)
        {
            var a = interval.Evaluate((double)i / spans);
            var b = interval.Evaluate((double)(i + 1) / spans);
            worst = Math.Max(worst, Error(a + .25 * (b - a)));
            worst = Math.Max(worst, Error(a + .75 * (b - a)));
        }
        return worst;

        double Error(double t) => fit.Curve.Evaluate(t).OffsetFrom(shot.Shoot(t, false)).Length;
    }

    private static bool IsPositiveFinite(double value) => value > 0 && double.IsFinite(value);

    private sealed class Shot
    {
        private readonly ISurface3d _surface;
        private readonly ICurve3d _guide;
        private readonly SurfaceProjector _projector;
        private readonly Axis _u;
        private readonly Axis _v;
        private readonly double _distance;
        private readonly double _settle;
        private readonly bool _reverse;
        private readonly OdeIntegrator _integrator;
        private readonly CancellationToken _cancellationToken;

        internal Shot(ISurface3d surface, Bounds2d domain, ICurve3d guide, double distance,
            CurveOffsetSide side, double settle, CancellationToken cancellationToken)
        {
            (_guide, _distance, _settle, _cancellationToken) = (guide, distance, settle, cancellationToken);
            _reverse = side == CurveOffsetSide.Right;
            (_u, _v) = ReadAxes(surface, domain);
            var evaluator = surface is PeriodicSplineSurface3d periodic ? periodic.Spline : surface;
            _projector = evaluator is PlanarSurface3d or CylinderSurface3d or ConeSurface3d or SphereSurface3d or TorusSurface3d
                ? new(evaluator)
                : new(evaluator, domain, _u.Period, _v.Period);
            _surface = evaluator;
            _integrator = new(ReadRate);
        }

        internal Point3d Shoot(double parameter, bool atEnd)
        {
            _cancellationToken.ThrowIfCancellationRequested();
            var source = _guide.EvaluateJet(parameter, atEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!_projector.TryProject(source.Position, out var foot) ||
                !_u.TryPlaceFoot(foot.Parameters.X, out var u) || !_v.TryPlaceFoot(foot.Parameters.Y, out var v))
                throw new GeodesicOffsetException(GeodesicOffsetFailure.NoSurfaceFoot, "No foot was found inside the surface parameter box.");

            var metric = new Metric(ReadJet(u, v, 0, 0));
            if (!source.FirstDerivative.TryNormalizeDirection(out var tangent) ||
                !metric.Normal.Cross(tangent).TryNormalizeDirection(out var across))
                throw new GeodesicOffsetException(GeodesicOffsetFailure.NoGuideTangent, "The guide has no tangent along the surface.");
            var direction = metric.GetParameters(_reverse ? across.Scale(-1) : across);
            ReadOnlySpan<double> start = [u, v, direction.X, direction.Y];
            var last = Integrate(start, InitialStepCount);
            for (var steps = 2 * InitialStepCount; steps <= MaximumStepCount; steps *= 2)
            {
                var next = Integrate(start, steps);
                if (next.OffsetFrom(last).Length <= _settle)
                    return next;
                last = next;
            }
            throw new GeodesicOffsetException(GeodesicOffsetFailure.IntegrationDidNotConverge,
                "The geodesic endpoint did not settle before the step limit.");
        }

        private Point3d Integrate(ReadOnlySpan<double> start, int steps)
        {
            Span<double> state = stackalloc double[4];
            Span<double> rate = stackalloc double[4];
            start.CopyTo(state);
            var step = _distance / steps;
            for (var i = 0; i < steps; i++)
            {
                _ = ReadRate(0, state, rate);
                if (_integrator.AdvanceRungeKutta4(i * step, step, state, rate, state) != OdeIntegrationStatus.Success)
                    throw new GeodesicOffsetException(GeodesicOffsetFailure.IntegrationDidNotConverge,
                        "A geodesic step exceeded finite precision.");
            }
            return ReadJet(state[0], state[1], 0, 0).Position;
        }

        private bool ReadRate(double _, ReadOnlySpan<double> state, Span<double> rate)
        {
            _cancellationToken.ThrowIfCancellationRequested();
            var (a, b) = (state[2], state[3]);
            var jet = ReadJet(state[0], state[1], a, b);
            var q = jet.DerivativeUU.Scale(a * a).Add(jet.DerivativeUV.Scale(2 * a * b)).Add(jet.DerivativeVV.Scale(b * b));
            var acceleration = new Metric(jet).GetParameters(q.Scale(-1));
            (rate[0], rate[1], rate[2], rate[3]) = (a, b, acceleration.X, acceleration.Y);
            return true;
        }

        private SurfaceDerivatives3d ReadJet(double u, double v, double a, double b) =>
            SurfaceDifferentials.EvaluateJet(_surface, new(_u.At(u, a), _v.At(v, b)),
                a < 0 ? SplineKnotSide.Left : SplineKnotSide.Right,
                b < 0 ? SplineKnotSide.Left : SplineKnotSide.Right);
    }

    private static (Axis U, Axis V) ReadAxes(ISurface3d surface, Bounds2d domain)
    {
        var (u, v, periodicU, periodicV) = surface switch
        {
            PeriodicSplineSurface3d spline => (spline.DomainU, spline.DomainV, spline.IsPeriodicU, spline.IsPeriodicV),
            BSplineSurface spline => (spline.ActiveSurfaceBounds.U, spline.ActiveSurfaceBounds.V,
                spline.IsPeriodic(SurfaceParameterAxis.U), spline.IsPeriodic(SurfaceParameterAxis.V)),
            HomogeneousBSplineSurface spline => SplineAxes(new(spline.DomainU.Start, spline.DomainU.End),
                new(spline.DomainV.Start, spline.DomainV.End), SplineClosure.GetClosedAxes(spline)),
            PlacedRevolutionSurface3d revolution => revolution.ProfileParameterFirst
                ? (revolution.ProfileDomain, FullTurn, revolution.ProfilePeriod.HasValue, true)
                : (FullTurn, revolution.ProfileDomain, true, revolution.ProfilePeriod.HasValue),
            LinearExtrusionSurface3d extrusion => (new(extrusion.Profile.DomainStart, extrusion.Profile.DomainEnd), domain.V,
                extrusion.Profile is Circle3d or Ellipse3d || SplineClosure.IsClosed(extrusion.Profile), false),
            CylinderSurface3d or ConeSurface3d => (FullTurn, domain.V, true, false),
            SphereSurface3d => (FullTurn, new ParameterInterval(-Math.PI / 2, Math.PI / 2), true, false),
            TorusSurface3d or ToroidalSurface3d => (FullTurn, FullTurn, true, true),
            PlanarSurface3d => (domain.U, domain.V, false, false),
            _ => throw new NotSupportedException($"Cannot offset a curve on {surface.GetType().Name}."),
        };
        if ((!periodicU && !Covers(u, domain.U)) || (!periodicV && !Covers(v, domain.V)))
            throw new ArgumentOutOfRangeException(nameof(domain), "The box must lie inside the natural domain on open axes.");
        return (new(domain.U, periodicU ? u : null), new(domain.V, periodicV ? v : null));

        static bool Covers(ParameterInterval outer, ParameterInterval inner) => outer.Contains(inner.Min) && outer.Contains(inner.Max);
        static (ParameterInterval, ParameterInterval, bool, bool) SplineAxes(ParameterInterval u, ParameterInterval v,
            (bool U, bool V) periodic) => (u, v, periodic.U, periodic.V);
    }

    private readonly record struct Axis(ParameterInterval Box, ParameterInterval? Period)
    {
        internal bool TryPlaceFoot(double parameter, out double placed)
        {
            placed = Period is { Length: var period } && !Box.Contains(parameter)
                ? Box.Min + PeriodicParameterMath.PositiveRemainder(parameter - Box.Min, period)
                : parameter;
            return Box.Contains(placed);
        }

        internal double At(double parameter, double direction)
        {
            if (!double.IsFinite(parameter) || !Box.Contains(parameter) && !(Period is { } p && Box.IsClosed(p.Length)))
                throw new GeodesicOffsetException(GeodesicOffsetFailure.OutsideSurfaceDomain,
                    "A geodesic left the surface parameter box.");
            if (Period is not { } period)
                return parameter;

            var at = period.Contains(parameter) ? parameter :
                period.Min + PeriodicParameterMath.PositiveRemainder(parameter - period.Min, period.Length);
            if (at == period.Min && direction < 0)
                return period.Max;
            return at == period.Max && direction > 0 ? period.Min : at;
        }
    }

    private readonly struct Metric
    {
        private readonly Vector3d _u;
        private readonly Vector3d _v;
        private readonly double _lengthU;
        private readonly double _lengthV;
        private readonly double _sine;

        internal Metric(SurfaceDerivatives3d jet)
        {
            if (!jet.DerivativeU.TryGetLengthAndDirection(out _lengthU, out _u) ||
                !jet.DerivativeV.TryGetLengthAndDirection(out _lengthV, out _v) ||
                !_u.Cross(_v).TryGetLengthAndDirection(out _sine, out var normal))
                throw new GeodesicOffsetException(GeodesicOffsetFailure.SingularSurface, "The surface tangent plane is singular.");
            Normal = normal;
        }

        internal Vector3d Normal { get; }

        // The dual tangent basis avoids subtracting nearly equal terms of the Gram determinant.
        internal Vector2d GetParameters(Vector3d vector) => new(
            vector.Dot(_v.Cross(Normal)) / _sine / _lengthU,
            vector.Dot(Normal.Cross(_u)) / _sine / _lengthV);
    }
}
