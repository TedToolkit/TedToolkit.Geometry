// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts OdeOptions in mass/integrator.rs.

namespace TedToolkit.Geometry;

/// <summary>Controls adaptive Cash–Karp integration over an interval.</summary>
/// <param name="relativeTolerance">The finite positive tolerance applied to scaled error.</param>
/// <param name="initialStep">The initial step magnitude. Its sign follows the integration direction.</param>
/// <param name="minimumStep">The solver stops before the endpoint if the next suggested step is at or below
/// this magnitude. A negative value disables the check.</param>
/// <param name="componentScale">Optional lower bounds for error scales, one per component.</param>
/// <param name="quadrature">Uses the fifth divided difference as a second error estimate. Enable only when
/// derivatives do not depend on the state.</param>
/// <param name="sampleRounding">Optional finite nonnegative absolute error bounds for each component's
/// derivative samples. Steps accepted within these bounds contribute uncertainty to the final integral.</param>
/// <param name="errorScaleRate">An optional finite nonnegative estimate of integral size per parameter
/// unit. A step uses its share of this size plus its own state increment to scale its error.</param>
public readonly ref struct OdeIntegrationOptions(double relativeTolerance, double initialStep, double minimumStep = 0,
    ReadOnlySpan<double> componentScale = default, bool quadrature = false, ReadOnlySpan<double> sampleRounding = default,
    double? errorScaleRate = null)
{
    /// <summary>Gets the relative tolerance applied to the scaled error.</summary>
    public double RelativeTolerance { get; } = relativeTolerance;

    /// <summary>Gets the initial step magnitude.</summary>
    public double InitialStep { get; } = initialStep;

    /// <summary>Gets the minimum permitted magnitude of the next step before reaching the endpoint.</summary>
    public double MinimumStep { get; } = minimumStep;

    /// <summary>Gets the optional lower bounds for the component scales.</summary>
    public ReadOnlySpan<double> ComponentScale { get; } = componentScale;

    /// <summary>Gets whether to use the independent quadrature error estimate.</summary>
    public bool Quadrature { get; } = quadrature;

    /// <summary>Gets the optional absolute rounding bounds on each component's derivative samples.</summary>
    public ReadOnlySpan<double> SampleRounding { get; } = sampleRounding;

    /// <summary>Gets the optional error scale per unit of parameter.</summary>
    public double? ErrorScaleRate { get; } = errorScaleRate;
}
