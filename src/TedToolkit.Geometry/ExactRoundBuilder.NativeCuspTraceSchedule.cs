// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the new open trace in intersect/surface_intersector/p4.rs::trace_curve_with.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct NativeCuspTraceTrial(NativeCuspOffsetStation Station, bool Good, bool Clipped,
        bool Boundary, double? Deviation = null, double? Angle = null);

    private readonly record struct NativeCuspTraceTarget(NativeCuspOffsetStation Station, bool Done);

    private delegate bool ComputeNativeCuspTraceStep(NativeCuspOffsetStation start, double step, out NativeCuspTraceTrial trial);
    private delegate NativeCuspTraceTarget TestNativeCuspTraceTarget(NativeCuspOffsetStation from, NativeCuspOffsetStation next);

    // The first point is the C6 crossing with the oriented cusp-start derivatives.
    // ComputeNextPoint supplies native rail checks, clipping and any changed tangent.
    // TestPoint owns the held through/end geometry. The ordinary two Cone supports
    // do not take the sphere-only snapped span enclosure.
    private static bool TryTraceNativeCuspStations(NativeCuspOffsetStation start, double tolerance, double angleTolerance,
        ComputeNativeCuspTraceStep computeNextPoint, TestNativeCuspTraceTarget testPoint, CancellationToken cancellationToken,
        [NotNullWhen(true)] out List<NativeCuspOffsetStation>? stations)
    {
        const int maxTries = 4096;
        const int maxPoints = 5000;
        const double stepFactor = 1.5;
        const double stepFloor = 100 * NativeCuspTraceZero;
        stations = null;
        var traced = new List<NativeCuspOffsetStation> { start with { Parameter = 0 } };
        var step = 0.0;
        var deviation = 0.0;
        var angle = 0.0;
        for (var count = 0; count < maxPoints; count++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var at = traced[^1];
            if (Math.Abs(step) < NativeCuspTraceZero)
                step = 100 * tolerance;
            if (!ReadNext(at, step, out var trial) || trial.Boundary && step < 100 * tolerance)
                return false;

            var shrank = false;
            var tries = 0;
            while (!trial.Good)
            {
                if (++tries > maxTries)
                    return false;
                step /= stepFactor;
                if (step < stepFloor || !ReadNext(at, step, out trial))
                    return false;
                shrank = true;
            }

            var target = testPoint(at, trial.Station);
            if (target.Done || target.Station.Parameter != trial.Station.Parameter)
            {
                traced.Add(target.Station);
                if (target.Done)
                {
                    stations = traced;
                    return true;
                }
                continue;
            }

            if (!trial.Clipped && !shrank && (trial.Deviation ?? deviation) < tolerance / 8 &&
                (trial.Angle ?? angle) < angleTolerance / 4)
            {
                var previousParameter = trial.Station.Parameter;
                tries = 0;
                while (trial.Good && !trial.Clipped)
                {
                    if (++tries > maxTries)
                        return false;
                    step *= stepFactor;
                    if (!ReadNext(at, step, out trial))
                    {
                        trial = trial with { Good = false };
                        break;
                    }
                    if (!trial.Good)
                        continue;
                    var parameter = trial.Station.Parameter;
                    if (parameter <= previousParameter + NativeCuspTraceZero)
                    {
                        trial = trial with { Good = false };
                        break;
                    }
                    previousParameter = parameter;
                    target = testPoint(at, trial.Station);
                    if (target.Done)
                    {
                        traced.Add(target.Station);
                        stations = traced;
                        return true;
                    }
                    trial = trial with { Station = target.Station };
                    if (target.Station.Parameter != parameter)
                        break;
                }
                if (!trial.Good)
                {
                    step /= stepFactor;
                    if (!ReadNext(at, step, out trial))
                        return false;
                }
            }

            if (step < stepFloor || trial.Station.Center.OffsetFrom(at.Center).Length <
                stepFloor * (1 + at.Center.MaximumMagnitude))
                return false;

            target = testPoint(at, trial.Station);
            traced.Add(target.Station);
            if (target.Done)
            {
                stations = traced;
                return true;
            }
        }
        return false;

        bool ReadNext(NativeCuspOffsetStation at, double requested, out NativeCuspTraceTrial next)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!computeNextPoint(at, requested, out next))
                return false;
            if (next.Deviation.HasValue)
                deviation = next.Deviation.Value;
            if (next.Angle.HasValue)
                angle = next.Angle.Value;
            return true;
        }
    }
}
