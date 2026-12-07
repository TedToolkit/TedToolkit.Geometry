// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curvature_of and curve_comb in SolidCore's query/continuity.rs.

namespace TedToolkit.Geometry;

/// <summary>A position and the curvature vector based there.</summary>
/// <param name="Point">The model-space position.</param>
/// <param name="Curvature">The curvature vector in inverse model units. Its magnitude is the curvature.</param>
public readonly record struct CurvatureSample3d(Point3d Point, Vector3d Curvature);

/// <summary>Evaluates and samples curvature vectors on spatial curves.</summary>
public static class CurvatureQueries
{
    /// <summary>Evaluates the curvature vector of a curve at a single parameter.</summary>
    /// <param name="curve">The curve to evaluate.</param>
    /// <param name="parameter">A finite parameter in the curve's domain.</param>
    /// <returns>The curvature sample, or null if the tangent vanishes or the result is nonfinite.</returns>
    /// <remarks>Uses the span starting at an interior knot and the in-domain limit at an endpoint.</remarks>
    public static CurvatureSample3d? GetCurvature(this ICurve3d curve, double parameter)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));

        var jet = curve.EvaluateJet(parameter, SplineKnotSide.Right);
        var tangent = jet.FirstDerivative;
        var speedSquared = tangent.LengthSquared;
        if (!(speedSquared > 0))
            return null;

        var curvature = tangent.Cross(jet.SecondDerivative).Cross(tangent).Scale(1 / (speedSquared * speedSquared));
        return CreateSample(jet.Position, curvature);
    }

    /// <summary>Samples the curvature vector at equally spaced parameters along a curve.</summary>
    /// <param name="curve">The curve to sample.</param>
    /// <param name="interval">A finite sampling interval on the curve.</param>
    /// <param name="sampleCount">The requested number of stations before singular samples are omitted.</param>
    /// <param name="isClosed">Whether to omit the duplicated end station and include the start once.</param>
    /// <returns>Samples in parameter order. An open interval includes both ends when at least two stations are requested.</returns>
    public static CurvatureSample3d[] SampleCurvature(this ICurve3d curve, ParameterInterval interval, int sampleCount,
        bool isClosed = false)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (interval.IsInitial || interval.HasNegativeLength || !double.IsFinite(interval.Length))
            throw new ArgumentOutOfRangeException(nameof(interval));
        return Sample(sampleCount, isClosed, fraction => curve.GetCurvature(interval.Evaluate(fraction)));
    }

    internal static CurvatureSample3d? CreateSample(Point3d point, Vector3d curvature) =>
        point.IsFinite && curvature.IsFinite ? new(point, curvature) : null;

    internal static CurvatureSample3d[] Sample(int sampleCount, bool isClosed, Func<double, CurvatureSample3d?> evaluate)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(sampleCount);
        var steps = isClosed ? sampleCount : Math.Max(sampleCount - 1, 1);
        var samples = new List<CurvatureSample3d>();
        for (var i = 0; i < sampleCount; i++)
        {
            if (evaluate((double)i / steps) is { } sample)
                samples.Add(sample);
        }
        return samples.ToArray();
    }
}
