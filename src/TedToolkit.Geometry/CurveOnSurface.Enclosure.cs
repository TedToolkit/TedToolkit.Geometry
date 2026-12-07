// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCrvOnSurf::CalculateBoundingBox and the spline control-polygon bounds, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents approximate spatial and tangent bounds of a curve on a surface.</summary>
/// <param name="AxisAligned">The world-coordinate box.</param>
/// <param name="Oriented">The box in a basis fitted to the selected control polygon or samples.</param>
/// <param name="TangentDirections">The polar box of control-edge or sampled tangent directions.</param>
/// <param name="MaximumSampledDeviation">The spline fit's observed deviation, or null for a sampling fallback.</param>
public readonly record struct CurveOnSurfaceEnclosure(
    Bounds3d AxisAligned, PseudoBox3d Oriented, PolarBox3d TangentDirections, double? MaximumSampledDeviation);

public sealed partial class CurveOnSurface
{
    /// <summary>Estimates positional and tangent-direction bounds on a closed curve subinterval.</summary>
    /// <param name="interval">A closed subinterval of the curve's natural domain, or null for the full domain.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the spline or fallback samples.</param>
    /// <param name="fitOptions">The spline fitting options, or null to fit at corresponding parameters.</param>
    /// <returns>The approximate boxes and the measured deviation of the fitted spline when available.</returns>
    /// <remarks>
    /// The spline path bounds its control hulls on the requested interval. If fitting fails, tessellation of the
    /// original trace supplies the bounds. Both are estimates of the composed curve. A singleton interval returns
    /// its one-sided position and tangent with zero deviation.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The interval, tolerance, or fitting options are invalid.</exception>
    /// <exception cref="ArithmeticException">The trace or its bounds exceed the supported numerical range.</exception>
    public CurveOnSurfaceEnclosure GetApproximateEnclosure(ParameterInterval? interval = null, double tolerance = 5e-6,
        CurveApproximationOptions? fitOptions = null)
    {
        var range = ValidateBreakInterval(interval);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        fitOptions ??= new(MatchParameterization: true);
        CurveApproximation.ValidateOptions(fitOptions);
        if (range.Min == range.Max)
        {
            var (point, derivative) = EvaluateFitBoundary(range.Min, SplineKnotSide.Right);
            var single = new CurveEnclosureAccumulator();
            single.IncludePosition(point);
            single.IncludeTangent(derivative);
            return Assemble(single, 0);
        }

        CurveApproximationResult fit;
        try
        {
            fit = this.ApproximateAsSpline(tolerance, [range.Min, range.Max], fitOptions);
        }
        catch (ArithmeticException)
        {
            return EncloseTraceSamples(range, tolerance);
        }

        var spline = (BSplineCurve)fit.Curve;
        var accumulator = new CurveEnclosureAccumulator(ChooseEnclosureBasis(spline.ControlPoints));
        spline.VisitControlHulls(range, reversed: false, accumulator.Include);
        return Assemble(accumulator, fit.MaximumSampledDeviation);
    }

    private CurveOnSurfaceEnclosure EncloseTraceSamples(ParameterInterval range, double tolerance)
    {
        var samples = this.Tessellate(new(ChordHeight: tolerance, AngleRadians: Math.PI / 90, MinimumSegments: 12), range);
        var points = Array.ConvertAll(samples, sample => sample.Point);
        var accumulator = new CurveEnclosureAccumulator(ChooseEnclosureBasis(points));
        foreach (var sample in samples)
        {
            accumulator.IncludePosition(sample.Point);
            accumulator.IncludeTangent(sample.Derivative);
        }
        foreach (var site in ReadBreakSites())
        {
            var parameter = site.Break.Parameter;
            if (range.Min < parameter && parameter < range.Max)
                accumulator.IncludeTangent(EvaluateFitBoundary(parameter, SplineKnotSide.Left).Derivative);
        }
        return Assemble(accumulator, null);
    }

    private static CurveOnSurfaceEnclosure Assemble(CurveEnclosureAccumulator accumulator, double? deviation) =>
        new(accumulator.AxisAligned, accumulator.Oriented, accumulator.TangentDirections, deviation);

    private static PseudoBox3d ChooseEnclosureBasis(ReadOnlySpan<Point3d> points)
    {
        if (points.Length < 2)
            return PseudoBox3d.Empty;
        // Select a large triangle from at most seven controls, including both endpoints.
        Span<ScaledVector3d> samples = stackalloc ScaledVector3d[Math.Min(points.Length, 7)];
        for (var i = 0; i < samples.Length; i++)
        {
            var point = points[(int)((long)i * (points.Length - 1) / (samples.Length - 1))];
            samples[i] = ScaledVector3d.From(new(point.X, point.Y, point.Z));
        }
        var largestArea = default(ScaledNumber);
        var longestLength = default(ScaledNumber);
        var longest = default(ScaledVector3d);
        var first = default(ScaledVector3d);
        var second = default(ScaledVector3d);
        for (var i = 0; i < samples.Length - 1; i++)
            for (var j = i + 1; j < samples.Length; j++)
            {
                var edge = samples[j].Subtract(samples[i]);
                var length = edge.Dot(edge);
                if (!length.MagnitudeWithin(longestLength))
                    (longestLength, longest) = (length, edge);
                for (var k = j + 1; k < samples.Length; k++)
                {
                    var other = samples[k].Subtract(samples[i]);
                    var area = edge.Cross(other);
                    var squared = area.Dot(area);
                    if (!squared.MagnitudeWithin(largestArea))
                    {
                        largestArea = squared;
                        (first, second) = other.Dot(other).MagnitudeWithin(length) ? (edge, other) : (other, edge);
                    }
                }
            }
        if (longestLength.IsZero)
            return PseudoBox3d.Empty;
        return largestArea.IsZero
            ? CurveEnclosureAccumulator.MakeBasis(longest.Unit(longestLength.SquareRoot()), default)
            : CurveEnclosureAccumulator.MakeBasis(first.Unit(first.Length), second.Unit(second.Length));
    }
}
