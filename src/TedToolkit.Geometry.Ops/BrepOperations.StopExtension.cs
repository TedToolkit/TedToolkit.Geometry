// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/stop.rs::stop_extension.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The stopped portable sheet and the input extension face ID for each resulting face.</summary>
/// <param name="Body">The retained sheet with radial edge uses.</param>
/// <param name="FaceSources">The face IDs in the input extension, in result record order.</param>
public sealed record BrepStopExtensionRecordResult(BrepRecord Body, ImmutableArray<BrepFaceId> FaceSources);

public static partial class BrepOperations
{
    /// <summary>Stops a portable rectangular extension at the bounded faces of a tool.</summary>
    /// <param name="extension">The input rectangle after extending one side on its original affine chart.</param>
    /// <param name="original">The rectangle before extension.</param>
    /// <param name="inside">Finite points inside the original sheet.</param>
    /// <param name="tool">The body or sheet furnishing the stopping faces.</param>
    /// <param name="tolerance">The optional finite positive imprint tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels conversion and the stopping operation.</param>
    /// <returns>The retained portable sheet and its face origins, or null if the extension does not stop.</returns>
    /// <inheritdoc cref="Brep.StopExtension" path="/exception"/>
    public static BrepStopExtensionRecordResult? StopExtension(BrepRecord extension, BrepRecord original,
        ReadOnlySpan<Point3d> inside, BrepRecord tool, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var longSheet = BrepConverter.ToKernel(extension, validateTopology: true);
        var shortSheet = BrepConverter.ToKernel(original, validateTopology: true);
        var cutter = BrepConverter.ToKernel(tool, validateTopology: true);
        var stopped = longSheet.StopExtension(shortSheet, inside, cutter, tolerance, cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        return stopped is null ? null : new(BrepConverter.ToRecordWithRadialUses(stopped.Body), stopped.FaceSources);
    }
}
