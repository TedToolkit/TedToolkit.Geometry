// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts regular continuation and paired Hermite fitting in intersect/surface_tracer.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Traces the regular spline silhouette branch passing through a supplied parameter point.</summary>
    /// <param name="seed">A parameter point on the silhouette or close enough for local correction.</param>
    /// <param name="projection">The parallel view direction or perspective eye.</param>
    /// <param name="distanceTolerance">The positive model-space deviation allowed at interior span checks.</param>
    /// <param name="angleToleranceRadians">The positive allowed tangent turn between accepted samples, at most π/2.</param>
    /// <param name="branch">The paired spatial and UV splines on success.</param>
    /// <param name="domain">The tracing rectangle, or null for the active surface domain.</param>
    /// <param name="cancellationToken">Cancels the trace.</param>
    /// <returns>True when both ends reach the rectangle or the trace closes.</returns>
    /// <remarks>The chart must have continuous first partials across its interior knots. The step acceptance
    /// uses sampled model-space deviations. The trace can fail at singularities or when it cannot maintain the requested accuracy.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle or a tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public bool TryTraceSilhouetteBranch(Point2d seed, PlaneProjection3d projection, double distanceTolerance,
        double angleToleranceRadians, [NotNullWhen(true)] out SurfaceSilhouetteSegment? branch, Bounds2d? domain = null,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        branch = null;
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        ValidateSilhouetteTraceArguments(bounds, distanceTolerance, angleToleranceRadians);
        if (!bounds.Contains(seed) || !HasContinuousPartials(KnotsU, DegreeU, bounds.U) ||
            !HasContinuousPartials(KnotsV, DegreeV, bounds.V))
            return false;
        try
        {
            var march = new SilhouetteMarch(this, bounds, projection, distanceTolerance,
                Math.Cos(angleToleranceRadians), cancellationToken);
            return march.TryTrace(seed, out branch);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static void ValidateSilhouetteTraceArguments(Bounds2d domain, double distanceTolerance, double angleToleranceRadians)
    {
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        if (!(distanceTolerance > 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        if (!(angleToleranceRadians > 0 && angleToleranceRadians <= Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(angleToleranceRadians));
    }

    private static bool HasContinuousPartials(ReadOnlySpan<double> knots, int degree, ParameterInterval domain)
    {
        for (var start = 0; start < knots.Length;)
        {
            var end = start + 1;
            while (end < knots.Length && knots[end] == knots[start])
                end++;
            if (knots[start] > domain.Min && knots[start] < domain.Max && end - start >= degree)
                return false;
            start = end;
        }
        return true;
    }

    private readonly record struct SilhouetteNode(Point2d Chart, Point2d Uv, SurfaceSilhouetteField Field)
    {
        public SilhouetteNode Reverse() =>
            this with { Field = Field with { Tangent = Field.Tangent.Scale(-1), ParameterTangent = -Field.ParameterTangent } };
    }

    private sealed class SilhouetteMarch(BSplineSurface surface, Bounds2d domain, PlaneProjection3d projection,
        double tolerance, double minimumTangentDot, CancellationToken cancellationToken)
    {
        private const double StartStep = .01;
        private const double MaximumStep = .12;
        private const double MinimumStep = 1e-10;
        private const double RootTolerance = 2e-13;
        private const double ChartRoundoff = 1e-14;
        private const int SpanLimit = 8192;
        private static readonly Bounds2d Unit = new(0, 0, 1, 1);

        internal bool TryTrace(Point2d uv, [NotNullWhen(true)] out SurfaceSilhouetteSegment? branch)
        {
            branch = null;
            return TryReadSeed(uv, StartStep, out var start) && TryTrace(start, out branch);
        }

        internal bool TryReadSeed(Point2d uv, double adjustment, out SilhouetteNode start)
        {
            start = default;
            var seed = ToChart(uv);
            if (!TryRead(seed, out var hint) || !TryDirection(hint, out var direction))
                return false;
            var axis = new Vector2d(-direction.Y, direction.X);
            return TryCorrect(seed, axis, adjustment, out start);
        }

        internal bool TryTrace(SilhouetteNode start, [NotNullWhen(true)] out SurfaceSilhouetteSegment? branch)
        {
            branch = null;
            if (!TryWalk(start, out var forward, out var closed))
                return false;
            if (closed)
                return TryBuild(forward, out branch);
            if (!TryWalk(start.Reverse(), out var backward, out var backwardClosed) || backwardClosed)
                return false;
            backward.Reverse();
            for (var i = 0; i < backward.Count; i++)
                backward[i] = backward[i].Reverse();
            backward.AddRange(forward.Skip(1));
            return TryBuild(backward, out branch);
        }

        private bool TryWalk(SilhouetteNode start, out List<SilhouetteNode> nodes, out bool closed)
        {
            nodes = [start];
            closed = false;
            var step = StartStep;
            while (nodes.Count <= SpanLimit)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var current = nodes[^1];
                if (!TryDirection(current, out var direction))
                    return false;
                var boundary = ReadBoundary(current.Chart, direction);
                if (boundary.Step == 0)
                    return true;
                if (nodes.Count >= 6 && TryClose(start, current, direction, step))
                {
                    nodes.Add(start);
                    closed = true;
                    return true;
                }
                var travel = Math.Min(step, boundary.Step);
                var clipped = travel == boundary.Step;
                var guess = Unit.Clamp(current.Chart.Along(direction, travel));
                var correction = clipped ? boundary.Correction : new Vector2d(-direction.Y, direction.X);
                if (clipped)
                    guess = correction.X == 0 ? new(boundary.Coordinate, guess.Y) : new(guess.X, boundary.Coordinate);
                if (!TryCorrect(guess, correction, travel * .75, out var next) ||
                    !TryAccept(current, ref next, direction, travel * 2, out var deviation))
                {
                    step = travel * .5;
                    if (step < MinimumStep)
                        return false;
                    continue;
                }
                nodes.Add(next);
                if (clipped)
                    return true;
                if (deviation < tolerance / 8 && current.Field.Tangent.Dot(next.Field.Tangent) > (1 + minimumTangentDot) / 2)
                    step = Math.Min(step * 2, MaximumStep);
            }
            return false;
        }

        private bool TryClose(SilhouetteNode start, SilhouetteNode current, Vector2d direction, double step)
        {
            var gap = start.Chart.OffsetFrom(current.Chart);
            var ahead = direction.Dot(gap);
            var across = -direction.Y * gap.X + direction.X * gap.Y;
            return ahead > 0 && ahead <= step && Math.Abs(across) <= ahead * .5 &&
                current.Field.Tangent.Dot(start.Field.Tangent) >= minimumTangentDot &&
                TryAccept(current, ref start, direction, step * 2, out _);
        }

        private bool TryAccept(SilhouetteNode current, ref SilhouetteNode next, Vector2d direction, double maximumTravel,
            out double deviation)
        {
            deviation = 0;
            if (current.Field.Tangent.Dot(next.Field.Tangent) < 0)
                next = next.Reverse();
            var change = next.Chart.OffsetFrom(current.Chart);
            if (!(change.Dot(direction) > 0 && change.Length <= maximumTravel &&
                  current.Field.Tangent.Dot(next.Field.Tangent) >= minimumTangentDot))
                return false;

            var length = next.Field.Point.OffsetFrom(current.Field.Point).Length;
            if (!(length > 0 && double.IsFinite(length)))
                return false;
            var fromSpatial = current.Field.Tangent.Scale(length);
            var toSpatial = next.Field.Tangent.Scale(length);
            var fromUv = Embed(current.Field.ParameterTangent * length);
            var toUv = Embed(next.Field.ParameterTangent * length);
            if (!(fromSpatial.IsFinite && toSpatial.IsFinite && fromUv.IsFinite && toUv.IsFinite))
                return false;
            var spatial = new HermiteCurve3d(current.Field.Point, fromSpatial, next.Field.Point, toSpatial);
            var parameter = new HermiteCurve3d(Embed(current.Uv), fromUv, Embed(next.Uv), toUv);
            for (var index = 1; index <= 5; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var s = index / 6d;
                var p = parameter.Evaluate(s);
                var chart = ToChart(new(p.X, p.Y));
                if (!Unit.Contains(chart, ChartRoundoff) || !TryRead(Unit.Clamp(chart), out var approximate) ||
                    !TryDirection(approximate, out var tangent) ||
                    !TryCorrect(approximate.Chart, new(-tangent.Y, tangent.X), maximumTravel * .25, out var corrected))
                    return false;
                var model = spatial.Evaluate(s);
                var gap = Math.Max(model.OffsetFrom(approximate.Field.Point).Length, model.OffsetFrom(corrected.Field.Point).Length);
                deviation = Math.Max(deviation, gap);
                if (!(deviation <= tolerance))
                    return false;
            }
            return true;
        }

        private bool TryCorrect(Point2d guess, Vector2d axis, double maxAdjustment, out SilhouetteNode node)
        {
            node = default;
            if (!TryRead(guess, out var sample))
                return false;
            var moved = 0d;
            for (var iteration = 0; iteration < 12; iteration++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var residual = Math.Abs(sample.Field.Value);
                var gradient = sample.Field.Gradient;
                var derivative = gradient.X * domain.Width * axis.X + gradient.Y * domain.Height * axis.Y;
                var delta = -sample.Field.Value / derivative;
                if (residual == 0 || residual <= RootTolerance && Math.Abs(delta) <= RootTolerance)
                {
                    node = sample;
                    return sample.Field.Tangent != default;
                }
                if (!double.IsFinite(delta))
                    return false;
                var accepted = false;
                for (var attempt = 0; attempt < 8 && !accepted; attempt++, delta *= .5)
                {
                    var traveled = moved + delta;
                    var candidate = guess.Along(axis, traveled);
                    if (Math.Abs(traveled) <= maxAdjustment && Unit.Contains(candidate, ChartRoundoff) &&
                        TryRead(Unit.Clamp(candidate), out var trial) && Math.Abs(trial.Field.Value) < residual)
                    {
                        accepted = true;
                        moved = traveled;
                        sample = trial;
                    }
                }
                if (!accepted)
                    return false;
            }
            return false;
        }

        private bool TryRead(Point2d chart, out SilhouetteNode sample)
        {
            sample = default;
            var uv = new Point2d(double.Lerp(domain.Min.X, domain.Max.X, chart.X), double.Lerp(domain.Min.Y, domain.Max.Y, chart.Y));
            var sideU = chart.X == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var sideV = chart.Y == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
            if (!surface.TryEvaluateSilhouetteField(uv.X, uv.Y, projection, out var field, sideU, sideV))
                return false;
            sample = new(chart, uv, field);
            return true;
        }

        private bool TryDirection(SilhouetteNode site, out Vector2d direction)
        {
            var velocity = site.Field.ParameterTangent;
            direction = new(velocity.X / domain.Width, velocity.Y / domain.Height);
            var sum = double.Hypot(direction.X, direction.Y);
            if (!(sum > 0 && double.IsFinite(sum)))
                return false;
            direction = new(direction.X / sum, direction.Y / sum);
            return true;
        }

        private static (double Step, double Coordinate, Vector2d Correction) ReadBoundary(Point2d from, Vector2d direction)
        {
            var u = direction.X < 0 ? 0 : 1;
            var v = direction.Y < 0 ? 0 : 1;
            var du = Math.Abs(direction.X) <= ChartRoundoff ? double.PositiveInfinity : (u - from.X) / direction.X;
            var dv = Math.Abs(direction.Y) <= ChartRoundoff ? double.PositiveInfinity : (v - from.Y) / direction.Y;
            return du <= dv ? (du, u, new(0, 1)) : (dv, v, new(1, 0));
        }

        private static bool TryBuild(List<SilhouetteNode> nodes, [NotNullWhen(true)] out SurfaceSilhouetteSegment? branch)
        {
            branch = null;
            if (nodes.Count < 2)
                return false;
            var positions = new Point3d[3 * (nodes.Count - 1) + 1];
            var parameters = new Point2d[positions.Length];
            var knots = new double[positions.Length + 4];
            positions[0] = nodes[0].Field.Point;
            parameters[0] = nodes[0].Uv;
            var offset = 1;
            var at = 0d;
            for (var i = 1; i < nodes.Count; i++)
            {
                var a = nodes[i - 1];
                var b = nodes[i];
                var length = b.Field.Point.OffsetFrom(a.Field.Point).Length;
                if (!(at + length > at && double.IsFinite(at + length)))
                    return false;
                var third = length / 3;
                positions[offset] = a.Field.Point.Along(a.Field.Tangent, third);
                positions[offset + 1] = b.Field.Point.Along(b.Field.Tangent, -third);
                if (!positions[offset].IsFinite || !positions[offset + 1].IsFinite)
                    return false;
                positions[offset + 2] = b.Field.Point;
                parameters[offset] = a.Uv.Along(a.Field.ParameterTangent, third);
                parameters[offset + 1] = b.Uv.Along(b.Field.ParameterTangent, -third);
                if (!(double.IsFinite(parameters[offset].X) && double.IsFinite(parameters[offset].Y) &&
                      double.IsFinite(parameters[offset + 1].X) && double.IsFinite(parameters[offset + 1].Y)))
                    return false;
                parameters[offset + 2] = b.Uv;
                at += length;
                knots.AsSpan(offset + 3, i == nodes.Count - 1 ? 4 : 3).Fill(at);
                offset += 3;
            }
            branch = new(new BSplineCurve(3, positions, knots), new BSplineCurve2d(3, parameters, knots));
            return true;
        }

        private Point2d ToChart(Point2d uv) => new((uv.X - domain.Min.X) / domain.Width, (uv.Y - domain.Min.Y) / domain.Height);
        private static Point3d Embed(Point2d point) => new(point.X, point.Y, 0);
        private static Vector3d Embed(Vector2d vector) => new(vector.X, vector.Y, 0);
    }
}
