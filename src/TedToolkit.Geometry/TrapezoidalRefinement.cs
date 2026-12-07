// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmIntegrator::Trapazoid, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents successive composite trapezoidal estimates over an oriented interval.</summary>
/// <remarks>Use a separate instance for each concurrently refined integral.</remarks>
public sealed class TrapezoidalRefinement
{
    private const int MaximumStage = 65;
    private readonly ScalarIntegrand _evaluate;
    private readonly double _start;
    private readonly double _end;
    private double _estimate;

    /// <summary>Creates a refinement sequence for a finite oriented interval.</summary>
    /// <param name="evaluate">The integrand.</param>
    /// <param name="start">The starting endpoint.</param>
    /// <param name="end">The finishing endpoint. It may be less than <paramref name="start"/>.</param>
    /// <exception cref="ArgumentNullException">The evaluator is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval width is nonfinite.</exception>
    public TrapezoidalRefinement(ScalarIntegrand evaluate, double start, double end)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        if (!double.IsFinite(end - start))
            throw new ArgumentOutOfRangeException(nameof(end));

        _evaluate = evaluate;
        _start = start;
        _end = end;
    }

    /// <summary>Gets the number of successfully completed refinements.</summary>
    public int Stage { get; private set; }

    /// <summary>Refines the estimate by adding the samples at the midpoints of the previous rule.</summary>
    /// <param name="estimate">The new estimate on success, or zero on failure.</param>
    /// <returns>The refinement outcome. The first stage samples the endpoints.</returns>
    /// <remarks>
    /// An unsuccessful refinement preserves the sequence. The number of new samples doubles at
    /// each stage after the second and is tracked as a 64-bit count. Evaluator exceptions propagate.
    /// </remarks>
    public OdeIntegrationStatus Refine(out double estimate)
    {
        estimate = 0.0;
        if (Stage >= MaximumStage)
            return OdeIntegrationStatus.StepLimitExceeded;

        var width = _end - _start;
        double nextEstimate;
        if (Stage == 0)
        {
            if (!Evaluate(_start, out var first) || !Evaluate(_end, out var last))
                return OdeIntegrationStatus.EvaluationFailed;
            nextEstimate = 0.5 * width * (first + last);
        }
        else
        {
            var samples = 1UL << (Stage - 1);
            var spacing = width / samples;
            var parameter = _start + 0.5 * spacing;
            var sum = 0.0;
            for (ulong i = 0; i < samples; i++, parameter += spacing)
            {
                if (!Evaluate(parameter, out var value))
                    return OdeIntegrationStatus.EvaluationFailed;
                sum += value;
            }
            nextEstimate = 0.5 * (_estimate + width * sum / samples);
        }
        if (!double.IsFinite(nextEstimate))
            return OdeIntegrationStatus.EvaluationFailed;

        estimate = _estimate = nextEstimate;
        Stage++;
        return OdeIntegrationStatus.Success;
    }

    private bool Evaluate(double parameter, out double value)
    {
        value = 0.0;
        return double.IsFinite(parameter) && _evaluate(parameter, out value) && double.IsFinite(value);
    }
}
