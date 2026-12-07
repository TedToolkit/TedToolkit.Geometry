// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts smgu_CircleCircleApproxMaxGap in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct Circle3d
{
    /// <summary>Samples 45 points on this circle and returns the largest of their distances to the other circle.</summary>
    /// <param name="other">The target circle for nearest-point distances.</param>
    /// <param name="gap">The sampled distance, its point on this circle, and the corresponding nearest point on the other circle.</param>
    /// <returns>False when the calculation cannot produce finite results.</returns>
    /// <remarks>Sample angles use the frame determined by this circle's normal. Reversing the query may change the distance.</remarks>
    public bool TryEstimateMaximumGapTo(Circle3d other,
        out (double Distance, Point3d Sample, Point3d Closest) gap)
    {
        gap = default;
        if (!Frame3d.TryCreateFromStep(Center, Frame.ZAxis, default, out var source) ||
            !Frame3d.TryCreateFromStep(other.Center, other.Frame.ZAxis, default, out var target))
            return false;

        const int sampleCount = 45;
        var centerOffset = Center.OffsetFrom(other.Center);
        var bestDistance = -1d;
        var bestSample = default(Point3d);
        var bestClosest = default(Point3d);
        for (var i = 0; i < sampleCount; i++)
        {
            var (sin, cos) = Math.SinCos(i * (Math.Tau / sampleCount));
            var offset = source.XAxis.Scale(Radius * cos).Add(source.YAxis.Scale(Radius * sin));
            var local = target.ToLocal(centerOffset.Add(offset));
            var radial = double.Hypot(local.X, local.Y);
            var distance = double.Hypot(radial - other.Radius, local.Z);
            if (!double.IsFinite(distance))
                return false;
            if (distance <= bestDistance)
                continue;

            var closest = radial == 0 ? new Point2d(other.Radius, 0) :
                new Point2d(other.Radius * (local.X / radial), other.Radius * (local.Y / radial));
            bestSample = Center.Along(offset, 1);
            bestClosest = target.EvaluatePlane(closest);
            bestDistance = distance;
        }

        if (!bestSample.IsFinite || !bestClosest.IsFinite)
            return false;
        gap = (bestDistance, bestSample, bestClosest);
        return true;
    }
}
