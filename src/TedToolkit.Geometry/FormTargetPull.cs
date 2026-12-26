// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_cage/pull.rs::{signed_distance,first_guess,land,step,bracketed}.

namespace TedToolkit.Geometry;

/// <summary>The location of a sample relative to the material of a pull target.</summary>
public enum FormTargetSide
{
    /// <summary>Outside the material or off an open sheet.</summary>
    Outside,
    /// <summary>Inside a solid.</summary>
    Inside,
    /// <summary>On the surface within model tolerance.</summary>
    On,
}

/// <summary>A closest point on the selected faces and the material classification at the query.</summary>
/// <param name="Foot">The exact nearest point supplied by the target.</param>
/// <param name="Side">Which side contains the sample.</param>
/// <param name="Normal">Outward normal, needed on the target or when the offset has no direction.</param>
public readonly record struct FormTargetProbe(Point3d Foot, FormTargetSide Side, Vector3d? Normal = null);

/// <summary>A starting point and an optional line to constrain the pull.</summary>
/// <param name="Point">A surface hit, a first guess or a prior landing.</param>
/// <param name="Direction">A nonzero line direction, or null to follow the distance gradient.</param>
public readonly record struct FormPullStart(Point3d Point, Vector3d? Direction = null);

/// <summary>How a control finished its pull.</summary>
public enum FormPullStatus
{
    /// <summary>The target could not be measured at a required station.</summary>
    Unmeasured,
    /// <summary>The measured distance reached the requested offset.</summary>
    Landed,
    /// <summary>The walk exhausted the model box or its 64 measurements.</summary>
    Missed,
}

/// <summary>One control's landing, in the original selection order.</summary>
/// <param name="Status">The outcome of the walk.</param>
/// <param name="Point">The accepted point, only when the status is Landed.</param>
/// <param name="Distance">The measured signed distance at a landing or the closest approach to the requested offset.</param>
public readonly record struct FormPullResult(FormPullStatus Status, Point3d? Point, double? Distance);

/// <summary>Measures exactly one batch of active positions against the target geometry.</summary>
/// <param name="positions">All points still in flight, in input order.</param>
/// <returns>One probe per point in order, with null for an unavailable measurement.</returns>
public delegate FormTargetProbe?[] FormTargetMeasurement(ReadOnlySpan<Point3d> positions);

/// <summary>Solves signed offsets for Form controls using the current target geometry at each step.</summary>
public static partial class FormTargetPull
{
    private const double Grazing = .05;
    private const double CoordinateLimit = 100_000;
    private const double LongestWay = 350_000;
    private const int MaximumSteps = 64;

    /// <summary>Reads distance and direction from one measurement. Inside distances are negative.</summary>
    /// <returns>Null if the point, foot or required direction is unavailable.</returns>
    public static (double Value, Vector3d Gradient)? SignedDistance(Point3d point, FormTargetProbe probe)
    {
        if (!point.IsFinite || !probe.Foot.IsFinite)
            return null;

        var away = point.OffsetFrom(probe.Foot);
        var length = Math.Sqrt(away.LengthSquared);
        var normal = probe.Normal is { } n ? Unit(n) : null;
        if (probe.Side == FormTargetSide.On)
            return normal is { } outward ? (0, outward) : null;
        var sign = probe.Side switch
        {
            FormTargetSide.Inside => -1,
            FormTargetSide.Outside => 1,
            _ => throw new ArgumentOutOfRangeException(nameof(probe)),
        };
        var gradient = Unit(away)?.Scale(sign) ?? normal;
        return gradient is { } direction ? (sign * length, direction) : null;
    }

    /// <summary>Starts a nearest-point pull on the material side measured next to its foot.</summary>
    /// <param name="point">Original point in model coordinates.</param>
    /// <param name="probe">Nearest point, side near that foot and any outward normal.</param>
    /// <param name="offset">Signed offset from the material in millimeters.</param>
    /// <param name="onTarget">Nonnegative target classification tolerance.</param>
    /// <param name="start">The first station when the start can be formed.</param>
    /// <returns>False when a direction is missing or an input or the result exceeds the Form budget.</returns>
    public static bool TryStartNearest(Point3d point, FormTargetProbe probe, double offset, double onTarget,
        out FormPullStart start)
    {
        start = default;
        if (!Bounded(point) || !Bounded(probe.Foot) || !(Math.Abs(offset) <= 1000) ||
            !(double.IsFinite(onTarget) && onTarget >= 0) || !Enum.IsDefined(probe.Side))
            return false;
        if (offset == 0)
        {
            start = new(probe.Foot);
            return true;
        }

        var delta = point.OffsetFrom(probe.Foot);
        var away = probe.Side != FormTargetSide.On && Math.Sqrt(delta.LengthSquared) > onTarget
            ? Unit(probe.Side == FormTargetSide.Outside ? delta : delta.Scale(-1))
            : probe.Normal is { } n ? Unit(n) : null;
        if (away is not { } direction)
            return false;
        var guess = probe.Foot.Along(direction, offset);
        if (!Bounded(guess))
            return false;
        start = new(guess);
        return true;
    }

    /// <summary>Returns the station to classify between the foot and the original point, if separated.</summary>
    public static Point3d? SideProbe(Point3d point, Point3d foot, double onTarget)
    {
        var delta = point.OffsetFrom(foot);
        var length = Math.Sqrt(delta.LengthSquared);
        if (!double.IsFinite(length) || !double.IsFinite(onTarget) || length <= onTarget)
            return null;
        return foot.Along(delta, Math.Min(Math.Max(16 * onTarget, 1e-6), length) / length);
    }

    /// <summary>Finds the two classification stations in front of and behind a line hit.</summary>
    /// <returns>Null for a degenerate line or nonfinite hit or tolerance.</returns>
    public static (Point3d Ahead, Point3d Behind)? LineProbes(Point3d hit, Vector3d line, double onTarget)
    {
        if (Unit(line) is not { } direction || !hit.IsFinite || !double.IsFinite(onTarget))
            return null;
        var step = Math.Max(16 * onTarget, 1e-6);
        return (hit.Along(direction, step), hit.Along(direction, -step));
    }

    /// <summary>Starts on the side of a solid crossing selected by the sign of the offset.</summary>
    /// <remarks>The classifications correspond to the pair returned by <see cref="LineProbes"/>.</remarks>
    /// <returns>Null for a touch with no identifiable crossing or an unusable line.</returns>
    public static FormPullStart? StartOnSolidLine(Point3d hit, Vector3d line, FormTargetSide ahead,
        FormTargetSide behind, double offset, double onTarget)
    {
        if (LineProbes(hit, line, onTarget) is not { } pair)
            return null;
        if (offset == 0)
            return new(hit, line);
        var want = offset > 0 ? FormTargetSide.Outside : FormTargetSide.Inside;
        var other = offset > 0 ? FormTargetSide.Inside : FormTargetSide.Outside;
        if (ahead == want && behind != want || ahead == FormTargetSide.On && behind == other)
            return new(pair.Ahead, line);
        if (behind == want && ahead != want || behind == FormTargetSide.On && ahead == other)
            return new(pair.Behind, line);
        return null;
    }

    /// <summary>Starts on the original side of a sheet, using its normal for a point on the sheet.</summary>
    /// <returns>Null if neither the point nor the supplied normal picks a side along the line.</returns>
    public static FormPullStart? StartOnSheetLine(Point3d point, Point3d hit, Vector3d line, Vector3d? normal, double onTarget)
    {
        if (LineProbes(hit, line, onTarget) is not { } probe || Unit(line) is not { } direction)
            return null;
        var delta = point.OffsetFrom(hit);
        var along = delta.Dot(direction);
        if (!(Math.Sqrt(delta.LengthSquared) > onTarget && along != 0))
            along = normal is { } n && Unit(n) is { } unit ? unit.Dot(direction) : 0;
        if (along > 0)
            return new(probe.Ahead, line);
        return along < 0 ? new(probe.Behind, line) : null;
    }

    /// <summary>Walks all starts to the requested distance, asking the target for one batch per step.</summary>
    /// <param name="starts">Initial positions and optional lines. At offset zero, supply actual hits.</param>
    /// <param name="offset">Signed target distance in millimeters, between −1000 and 1000.</param>
    /// <param name="tolerance">Positive absolute distance tolerance in model units.</param>
    /// <param name="measure">Reads the nearest foot and side for each active point.</param>
    /// <param name="cancellationToken">Cancels before measuring the next batch.</param>
    /// <returns>One outcome per start. A zero offset accepts the supplied hits without measuring.</returns>
    /// <exception cref="ArgumentException">A station, direction or distance is invalid or the probe count differs.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static FormPullResult[] Land(ReadOnlySpan<FormPullStart> starts, double offset, double tolerance,
        FormTargetMeasurement measure, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(measure);
        if (!(double.IsFinite(tolerance) && tolerance > 0))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(Math.Abs(offset) <= 1000))
            throw new ArgumentOutOfRangeException(nameof(offset));

        var result = new FormPullResult[starts.Length];
        var walks = new PullWalk[starts.Length];
        var positions = new Point3d[starts.Length];
        var active = new int[starts.Length];
        for (var i = 0; i < starts.Length; i++)
        {
            var start = starts[i];
            if (!Bounded(start.Point))
                throw new ArgumentOutOfRangeException(nameof(starts));
            var direction = start.Direction is { } line
                ? Unit(line) ?? throw new ArgumentException("A pull line needs a nonzero direction.", nameof(starts))
                : (Vector3d?)null;
            walks[i] = new(start.Point, direction);
            positions[i] = start.Point;
            active[i] = i;
            if (offset == 0)
                result[i] = new(FormPullStatus.Landed, start.Point, 0);
        }

        var count = offset == 0 ? 0 : starts.Length;
        for (var round = 0; count > 0 && round < MaximumSteps; round++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var samples = measure(positions.AsSpan(0, count));
            if (samples is null || samples.Length != count)
                throw new ArgumentException("Return one probe for each active point.", nameof(measure));
            var pending = 0;
            for (var j = 0; j < count; j++)
            {
                var index = active[j];
                var point = positions[j];
                if (samples[j] is not { } probe || SignedDistance(point, probe) is not { } distance)
                {
                    result[index] = default;
                    continue;
                }

                var miss = offset - distance.Value;
                if (Math.Abs(miss) <= tolerance)
                {
                    result[index] = new(FormPullStatus.Landed, point, distance.Value);
                    continue;
                }
                if (result[index].Distance is not { } best || Math.Abs(miss) < Math.Abs(offset - best))
                    result[index] = new(FormPullStatus.Missed, null, distance.Value);

                var next = walks[index].Advance(miss, distance.Gradient);
                if (Bounded(next))
                {
                    active[pending] = index;
                    positions[pending++] = next;
                }
            }
            count = pending;
        }
        return result;
    }

    private static bool Bounded(Point3d point) => point.IsFinite && point.MaximumMagnitude <= CoordinateLimit;

    private static Vector3d? Unit(Vector3d vector)
    {
        var length = Math.Sqrt(vector.LengthSquared);
        return double.IsFinite(length) && length > 1e-9 ? vector.Divide(length) : null;
    }

    private struct PullWalk(Point3d origin, Vector3d? axis)
    {
        private readonly Point3d _origin = origin;
        private double _station;
        private int _grazed;
        private double _low;
        private double _lowMiss;
        private double _high;
        private double _highMiss = double.NaN;
        private Point3d _current = origin;

        internal Point3d Advance(double miss, Vector3d gradient)
        {
            if (axis is not { } direction)
                return _current = _current.Along(gradient, miss);

            // Until the new endpoint changes the sign, the last measurement
            // just replaces the marching station. A bracket never reopens.
            if (double.IsNaN(_highMiss) && (_lowMiss == 0 || Math.Sign(miss) == Math.Sign(_lowMiss)))
            {
                var slope = direction.Dot(gradient);
                _low = _station;
                _lowMiss = miss;
                var step = slope >= 0 ? miss : -miss;
                if (Math.Abs(slope) >= Grazing)
                {
                    step = miss / slope;
                    _grazed = 0;
                }
                else if (Math.Abs(slope) * LongestWay >= Math.Abs(miss))
                {
                    step *= 1u << Math.Min(_grazed, 31);
                    _grazed++;
                }
                else
                {
                    _grazed = 0;
                }
                _station += step;
            }
            else
            {
                // Keep a fresh measurement at the new endpoint and halve
                // the retained residual on every subsequent Illinois step.
                if (double.IsNaN(_highMiss) || Math.Sign(miss) != Math.Sign(_lowMiss))
                {
                    if (!double.IsNaN(_highMiss))
                        _lowMiss *= .5;
                    _high = _station;
                    _highMiss = miss;
                }
                else
                {
                    _highMiss *= .5;
                    _low = _station;
                    _lowMiss = miss;
                }
                var span = _lowMiss - _highMiss;
                var next = _low + (_high - _low) * (_lowMiss / span);
                _station = (next - _low) * (next - _high) < 0 ? next : (_low + _high) * .5;
            }
            return _origin.Along(direction, _station);
        }
    }
}
