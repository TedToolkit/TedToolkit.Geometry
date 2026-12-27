// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exposes solidcore-ops/src/surface_cvs/edit.rs::edit_faces on portable bodies.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Refits selected spline faces in a portable body and reports the affected seams.</summary>
    /// <param name="body">The portable source. Use its face indices for the requests.</param>
    /// <param name="requests">Target degrees and spans for each selected face, in reporting order.</param>
    /// <param name="maximumDeviation">Positive finite limit on the certified distance in model units.</param>
    /// <param name="keep">Optional limits for preserving the original continuity order through G2.</param>
    /// <param name="cancellationToken">Cancels fitting, assembly and seam measurements.</param>
    /// <returns>The accepted record with radial uses, bounds and edit report. A distance or continuity
    /// refusal returns null for the body and report and retains the proposed bounds in input order.
    /// A measured continuity loss also identifies the first affected edge.</returns>
    /// <remarks>Face and edge IDs index the source record. The topology and fitting constraints of
    /// <see cref="Brep.RefitSplineFacesWithReport"/> apply.</remarks>
    public static (BrepRecord? Body, double[] DeviationBounds, BrepRefitContinuityLoss? Loss, BrepRefitReport? Report)
        RefitSplineFaces(BrepRecord body, ReadOnlySpan<BrepFaceRefitPlan> requests, double maximumDeviation,
            BrepRefitContinuityLimits? keep = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body);
        var fit = source.RefitSplineFacesWithReport(requests, maximumDeviation, keep, cancellationToken);
        var result = fit.Body is null ? null : BrepConverter.ToRecordWithRadialUses(fit.Body);
        return (result, fit.DeviationBounds, fit.Loss, fit.Report);
    }
}
