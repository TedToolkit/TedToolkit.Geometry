// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the closed Follow portion of solidcore-ops/src/sweep.rs::curve_sweep.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Tries a closed curve sweep using the first authored profile loop as material.</summary>
    /// <param name="profile">One closed straight-edged loop, optionally followed by a strictly nested or enclosing straight-edged loop.</param>
    /// <param name="path">The directed ranges of a certified planar tangent chain of lines and circular turns.</param>
    /// <param name="swept">The checked portable solid on success, or <see langword="null"/> on refusal.</param>
    /// <param name="placements">The first loop's motions at the first, middle, and final curve samples on success.</param>
    /// <param name="route">The curve construction or exact segmented retry used on success.</param>
    /// <param name="modelTolerance">The positive finite tolerance for construction and geometric checks.</param>
    /// <param name="cancellationToken">Cancels section preparation, Boolean subtraction, and publication.</param>
    /// <returns>True when the sweep produces a nonempty, Full-valid solid.</returns>
    /// <remarks>The section follows the path. The joined-spline sweep is attempted first. A second loop subtracts its
    /// own closed tube from the first loop's tube, preserving profile order. An enclosing second loop removes all material.
    /// Both tubes use the same construction route. The exact segmented retry requires the sampled curve placements to be available.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">A supplied curve record or range is invalid, or the section passes a proved corner limit.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TrySweepClosedCurve(ReadOnlySpan<CurveRecord> profile, ReadOnlySpan<SweepCurveRange> path,
        [NotNullWhen(true)] out BrepRecord? swept, out SweepPathPlacements placements, out SweepRoute route,
        double modelTolerance = 1e-5, CancellationToken cancellationToken = default)
    {
        swept = null;
        placements = default;
        route = default;
        if (!(modelTolerance > 0 && double.IsFinite(1000 * modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        cancellationToken.ThrowIfCancellationRequested();
        var curves = new List<ICurve3d>(path.Length);
        foreach (var range in path)
        {
            cancellationToken.ThrowIfCancellationRequested();
            curves.AddRange(CurveOperations.CreateSweepCurves(range.Curve, range.Start, range.End));
        }
        if (BrepPrimitives.TryCreateAuthoredClosedCurveSweep(ReadSweepSection(profile), curves.ToArray(), modelTolerance,
                cancellationToken) is not { } result)
            return false;

        var record = BrepConverter.ToRecordWithRadialUses(result.Body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        cancellationToken.ThrowIfCancellationRequested();
        swept = record;
        placements = result.Placements;
        route = result.Route;
        return true;
    }
}
