// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cut_curves and rung_off_support in SolidCore's blend/foot_blend.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The three boundary curves of one transverse cut through a weld.</summary>
/// <param name="Station">The root and the two toes of the cut.</param>
/// <param name="FirstSupportCurve">The curve from the root to the first toe.</param>
/// <param name="SecondSupportCurve">The curve from the root to the second toe.</param>
/// <param name="Section">The transverse weld face curve from the first toe to the second.</param>
/// <param name="MaximumSampleDeviation">The largest sampled distance of either support curve from its support.</param>
public sealed record WeldBeadTransverseCut(WeldBeadStation Station, BSplineCurve FirstSupportCurve,
    BSplineCurve SecondSupportCurve, BSplineCurve Section, double MaximumSampleDeviation);

public sealed partial class WeldBeadStationEvaluator
{
    /// <summary>Fits two support curves in the station plane and constructs the section between their toes.</summary>
    /// <param name="parameter">The station in the joint leader's domain.</param>
    /// <param name="firstLeg">The first toe's distance from the root.</param>
    /// <param name="secondLeg">The second toe's distance from the root.</param>
    /// <param name="sagitta">The signed arc height above the chord.</param>
    /// <param name="tolerance">The positive model-space limit on the sampled distance to the supports.</param>
    /// <param name="cut">The three boundary curves on success.</param>
    /// <param name="failure">The station, support or fitting stage that failed.</param>
    /// <returns>True when both transverse curves meet the sampled support tolerance.</returns>
    public bool TryCreateTransverseCut(double parameter, double firstLeg, double secondLeg, double sagitta, double tolerance,
        [NotNullWhen(true)] out WeldBeadTransverseCut? cut, out WeldBeadStationFailure failure)
    {
        cut = null;
        failure = new(WeldBeadStationRefusal.Fit);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        if (!TryEvaluateLocalSection(parameter, firstLeg, secondLeg, sagitta, out var local, out failure))
            return false;
        var station = local.Station;
        for (var count = 4; count <= 64; count *= 2)
        {
            var firstPoints = new Point3d[count + 1];
            var secondPoints = new Point3d[count + 1];
            firstPoints[0] = secondPoints[0] = station.Root;
            firstPoints[^1] = station.First.Point;
            secondPoints[^1] = station.Second.Point;
            for (var i = 1; i < count; i++)
            {
                var share = i / (double)count;
                if (!TryEvaluate(parameter, firstLeg * share, secondLeg * share, out var slice, out failure, station))
                    return false;
                firstPoints[i] = slice.First.Point;
                secondPoints[i] = slice.Second.Point;
            }
            try
            {
                var first = BSplineCurve.Interpolate(firstPoints, parameterization: SplineInterpolationParameterization.ChordLength);
                var second = BSplineCurve.Interpolate(secondPoints, parameterization: SplineInterpolationParameterization.ChordLength);
                var error = Math.Max(_first.MeasureCurveDeviation(first, 2 * count),
                    _second.MeasureCurveDeviation(second, 2 * count));
                if (error <= tolerance)
                {
                    cut = new(station, first, second, local.Section!, error);
                    failure = default;
                    return true;
                }
            }
            catch (ArgumentException)
            {
                break;
            }
            catch (ArithmeticException)
            {
                continue;
            }
        }
        failure = new(WeldBeadStationRefusal.Fit);
        return false;
    }
}
