// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/procedural_sweep/path.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class ProceduralPathSweepSurface3d
{
    private static double BoundRadialError(BSplineCurve section, Circle3d circle)
    {
        var center = new RoundedVector3d(circle.Center);
        var normal = new RoundedVector3d(circle.Frame.ZAxis);
        var numerator = new RoundedVector3d[3];
        Span<RoundedInterval> weights = stackalloc RoundedInterval[3];
        var weightScale = section.Weights.IsEmpty ? 1 : Math.Max(section.Weights[0],
            Math.Max(section.Weights[1], section.Weights[2]));
        var minimum = 1d;
        for (var i = 0; i < numerator.Length; i++)
        {
            var radius = new RoundedVector3d(section.ControlPoints[i]) - center;
            numerator[i] = (radius - normal * radius.Dot(normal)) / circle.Radius;
            weights[i] = (RoundedInterval)ReadWeight(section.Weights, i) / weightScale;
            minimum = Math.Min(minimum, weights[i].Low);
        }

        // Enclose |N|² - W² in degree-four Bernstein form, where the radial vector is N/W.
        ReadOnlySpan<int> quadratic = [1, 2, 1];
        ReadOnlySpan<int> quartic = [1, 4, 6, 4, 1];
        var maximum = 0d;
        for (var k = 0; k < quartic.Length; k++)
        {
            var coefficient = default(RoundedInterval);
            for (var i = Math.Max(0, k - 2); i <= Math.Min(2, k); i++)
            {
                var j = k - i;
                var factor = (RoundedInterval)(quadratic[i] * quadratic[j]) / quartic[k];
                coefficient += factor * weights[i] * weights[j] * (numerator[i].Dot(numerator[j]) - 1);
            }
            maximum = Math.Max(maximum, coefficient.Magnitude);
        }

        // |length - 1| <= |length² - 1|, and W stays above its smallest positive control.
        return ((RoundedInterval)maximum / ((RoundedInterval)minimum).Square()).High;
    }

    private static bool TryBuildForm(BSplineCurve profile, BSplineCurve[] sections, PathSpan[] spans,
        List<double> breaks, [NotNullWhen(true)] out BSplineSurface? form, out double deviation)
    {
        form = null;
        deviation = 0;
        var degree = sections[0].Degree;
        var size = profile.ControlPoints.Length;
        var rows = checked(sections.Length * degree + 1);
        var points = new Point3d[checked(rows * size)];
        var rational = !profile.Weights.IsEmpty || Array.Exists(sections, static section => !section.Weights.IsEmpty);
        var weights = rational ? new double[points.Length] : [];
        var knots = new double[rows + degree + 1];
        var offset = 0;
        for (var i = 0; i < breaks.Count; i++)
        {
            var multiplicity = degree + (i == 0 || i == breaks.Count - 1 ? 1 : 0);
            knots.AsSpan(offset, multiplicity).Fill(breaks[i]);
            offset += multiplicity;
        }

        var reach = 0d;
        foreach (var point in profile.ControlPoints)
            reach = Math.Max(reach, new RoundedVector3d(point).Length().High);

        var lastWeight = 1d;
        var minimumWeight = 1d;
        var maximumWeight = 1d;
        var coordinateScale = 0d;
        for (var i = 0; i < sections.Length; i++)
        {
            var section = sections[i];
            var span = spans[i];
            if (span.Circle is { } circle)
                coordinateScale = Math.Max(coordinateScale, circle.Center.OffsetFrom(default).Length + circle.Radius);
            var seam = 0d;
            var firstWeight = ReadWeight(section.Weights, 0);
            var startWeight = lastWeight;
            for (var j = 0; j <= degree; j++)
            {
                var pathPoint = section.ControlPoints[j];
                var pathWeight = ReadWeight(section.Weights, j) / firstWeight * startWeight;
                lastWeight = pathWeight;
                coordinateScale = Math.Max(coordinateScale, pathPoint.OffsetFrom(default).Length);
                for (var k = 0; k < size; k++)
                {
                    var index = (i * degree + j) * size + k;
                    var local = profile.ControlPoints[k].OffsetFrom(default);
                    var point = pathPoint.Along(span.Place(local, pathPoint, affine: true), 1);
                    if (!point.IsFinite)
                        return false;
                    if (i > 0 && j == 0)
                    {
                        seam = Math.Max(seam, (new RoundedVector3d(point) - new RoundedVector3d(points[index])).Length().High);
                        continue;
                    }
                    points[index] = point;
                    if (!rational)
                        continue;
                    var weight = pathWeight * ReadWeight(profile.Weights, k);
                    if (!(weight > 0 && double.IsFinite(weight)))
                        return false;
                    weights[index] = weight;
                    minimumWeight = Math.Min(minimumWeight, weight);
                    maximumWeight = Math.Max(maximumWeight, weight);
                }
            }
            deviation = Math.Max(deviation, ((RoundedInterval)reach * span.RadialError + seam).High);
        }

        // Include SolidCore's forward-error floor, with additional allowance for extraction,
        // the profile basis, accumulated shared-row weight scaling, and rational evaluation.
        var evaluationError = CertifiedGeometry.Gamma(96 + 16 * profile.Degree + 16 * sections.Length) *
            (coordinateScale + reach) * 4 * (maximumWeight / minimumWeight);
        deviation = Math.BitIncrement(deviation + evaluationError);
        if (!double.IsFinite(deviation))
            return false;
        form = new(degree, profile.Degree, points, knots, profile.Knots, weights);
        return true;
    }

    private static double ReadWeight(ReadOnlySpan<double> weights, int index) => weights.IsEmpty ? 1 : weights[index];
}
