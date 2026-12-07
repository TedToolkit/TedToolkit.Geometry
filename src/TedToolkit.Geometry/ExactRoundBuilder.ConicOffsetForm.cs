// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the exact normal-offset evaluator from surface/procedural_blend/offset.rs::exact_offset.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Builds a certified rational spline form of a plane-cylinder conic round offset in its authored chart.</summary>
    /// <param name="definition">The constant-radius conic round with a quadratic spline leader.</param>
    /// <param name="form">The source spline with one quadratic section span across the round.</param>
    /// <param name="distance">The finite signed displacement along the form's U-by-V normal.</param>
    /// <param name="offsetForm">The rational form on success, in the source parameter rectangle.</param>
    /// <param name="deviationBound">The certified maximum model-space error against the exact normal offset on success.</param>
    /// <param name="tolerance">The finite positive deviation limit and minimum remaining ball radius.</param>
    /// <param name="cancellationToken">Cancels construction and certification.</param>
    /// <returns>True when the form and its aligned local orientation are certified throughout the chart.</returns>
    /// <remarks>The output is an untrimmed spline with a pointwise error bound and local orientation proof on each knot cell.</remarks>
    /// <exception cref="ArgumentNullException">The definition or form is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryCreateExactConicRoundOffsetForm(ExactRoundFaceLabel definition, BSplineSurface form, double distance,
        [NotNullWhen(true)] out BSplineSurface? offsetForm, out double deviationBound, double tolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(definition);
        ArgumentNullException.ThrowIfNull(form);
        RoundOffsetSupports.Validate(distance, tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        offsetForm = null;
        deviationBound = 0;
        if (definition.Class != ExactRoundClass.Conic || definition.NetKind != ExactRoundNetKind.BSpline ||
            (definition.First.Kind, definition.Second.Kind) is not
                ((BlendSupportKind.Plane, BlendSupportKind.Cylinder) or (BlendSupportKind.Cylinder, BlendSupportKind.Plane)))
            return false;

        try
        {
            var (movedRadius, _) = ReadExactRoundOffsetRadius(definition, form, distance, tolerance);
            if (movedRadius <= tolerance)
                return false;
            if (distance == 0)
            {
                if (form.CheckOffsetRegularity(0, cancellationToken: cancellationToken).Status != SurfaceOffsetRegularity.Regular)
                    return false;
                offsetForm = form;
                return true;
            }

            var leader = definition.Leader switch
            {
                BSplineCurve spline => spline.ToHomogeneousCurve(),
                HomogeneousBSplineCurve homogeneous => homogeneous,
                _ => null,
            };
            var ratio = movedRadius / definition.Radius;
            return leader is not null && ratio > 0 && double.IsFinite(ratio) &&
                form.TryBuildCertifiedConicOffset(leader, definition.LeaderMap, ratio, distance, tolerance, cancellationToken,
                    out offsetForm, out deviationBound);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }
}
