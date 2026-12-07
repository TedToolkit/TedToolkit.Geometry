// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmODEIntegrator::ModifiedMidpointStep, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class OdeIntegrator
{
    /// <summary>Advances the system by a signed interval using the modified midpoint method.</summary>
    /// <param name="parameter">The starting parameter.</param>
    /// <param name="step">The total signed change in the parameter.</param>
    /// <param name="substeps">The number of equal substeps, greater than zero.</param>
    /// <param name="state">The state at the starting parameter.</param>
    /// <param name="derivative">The precomputed derivative at the starting parameter.</param>
    /// <param name="destination">The destination with space for every state component.</param>
    /// <returns>The step outcome. A failure preserves the destination.</returns>
    /// <remarks>The destination may overlap the inputs. Evaluator exceptions propagate.</remarks>
    public OdeIntegrationStatus AdvanceModifiedMidpoint(double parameter, double step, int substeps, ReadOnlySpan<double> state,
        ReadOnlySpan<double> derivative, Span<double> destination)
    {
        if (substeps <= 0 || destination.Length < state.Length || !IsValidStep(parameter, step, state, derivative))
            return OdeIntegrationStatus.InvalidInput;

        var workspace = new double[checked(3 * state.Length)];
        return AdvanceModifiedMidpoint(parameter, step, substeps, state, derivative, destination, workspace);
    }

    /// <summary>Runs a modified midpoint step with three nonoverlapping workspace vectors.</summary>
    internal OdeIntegrationStatus AdvanceModifiedMidpoint(double parameter, double step, int substeps, ReadOnlySpan<double> state,
        ReadOnlySpan<double> derivative, Span<double> destination, Span<double> workspace)
    {
        var size = state.Length;
        var previous = workspace[..size];
        var current = workspace.Slice(size, size);
        var slope = workspace.Slice(2 * size, size);
        var spacing = step / substeps;
        state.CopyTo(previous);
        for (var i = 0; i < size; i++)
            current[i] = state[i] + spacing * derivative[i];
        parameter += spacing;
        if (!Evaluate(parameter, current, slope))
            return OdeIntegrationStatus.EvaluationFailed;

        var doubleSpacing = 2.0 * spacing;
        for (var substep = 1; substep < substeps; substep++)
        {
            for (var i = 0; i < size; i++)
            {
                var next = previous[i] + doubleSpacing * slope[i];
                previous[i] = current[i];
                current[i] = next;
            }
            parameter += spacing;
            if (!Evaluate(parameter, current, slope))
                return OdeIntegrationStatus.EvaluationFailed;
        }

        for (var i = 0; i < size; i++)
            slope[i] = 0.5 * (previous[i] + current[i] + spacing * slope[i]);
        if (!AllFinite(slope))
            return OdeIntegrationStatus.EvaluationFailed;

        slope.CopyTo(destination);
        return OdeIntegrationStatus.Success;
    }
}
