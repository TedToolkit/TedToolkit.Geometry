// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p9.rs::make_edge_in_face_with_vu and
// topology/edgeuse/p3.rs::trim_raise_distance for the two transition occurrences.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static double ReadNativeCuspTransitionRailZone(BSplineCurve curve, ParameterInterval interval,
        BSplineSurface owner, SurfaceCurveDrop drop, double fit, double bodyTolerance, bool projectedInFace,
        CancellationToken cancellationToken)
    {
        var distance = drop.MaximumSampledDistance;
        var deviation = drop.MaximumSampledDeviation;
        var combined = Math.Sqrt(distance * distance + deviation * deviation);
        var stored = Math.Max(fit, bodyTolerance);

        // The inserted boss rail uses the distance returned by the face projection.
        if (projectedInFace)
            return Math.Max(stored, Math.Max(combined, 2 * distance));

        // The earlier round recreates its UV trim. Its proposed raise covers the
        // distance and the approximation deviation, then applies the native trim proof.
        var proposed = 2 * combined;
        if (stored >= proposed)
            return stored;
        const double boundFloor = .001;
        if (!curve.TryBoundTrimImageGap(drop.Trace.ParameterCurve, owner, out var bound, interval, interval,
                owner.ActiveSurfaceBounds, boundFloor * fit, .5 * stored, cancellationToken))
            return proposed;
        if (bound > proposed)
            return bound < 1000 * bodyTolerance ? bound : proposed;
        if (bound >= combined)
            return proposed;

        // The other occurrence is the already certified skin boundary. Its
        // gap is within the stored zone, so only the edge evaluation slack remains.
        var lowered = Math.Max(stored, 2 * bound);
        var size = 0d;
        foreach (var point in curve.ControlPoints)
            size = Math.Max(size, point.MaximumMagnitude);
        var minWeight = 1d;
        var maxWeight = 1d;
        if (!curve.Weights.IsEmpty)
        {
            minWeight = double.PositiveInfinity;
            maxWeight = 0;
            foreach (var weight in curve.Weights)
            {
                minWeight = Math.Min(minWeight, weight);
                maxWeight = Math.Max(maxWeight, weight);
            }
        }
        var epsilon = double.BitIncrement(1d) - 1d;
        var pointError = 16d * (2 * curve.Degree + 2) * epsilon * size * (maxWeight / minWeight);
        var required = (bound + pointError * Math.Sqrt(3d)) * (1d + 4d * epsilon);
        return required <= lowered ? lowered : proposed;
    }
}
