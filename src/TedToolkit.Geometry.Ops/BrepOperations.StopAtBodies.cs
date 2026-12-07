// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/stop.rs::stop_at_bodies.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The retained portable walls and the original wall face ID for each resulting face.</summary>
/// <param name="Body">The retained wall record with radial edge uses.</param>
/// <param name="FaceSources">The source wall face IDs in result record order.</param>
public sealed record BrepStopAtBodiesRecordResult(BrepRecord Body, ImmutableArray<BrepFaceId> FaceSources);

public static partial class BrepOperations
{
    /// <summary>Stops a record of straight swept walls at the first bounded tool faces in their way.</summary>
    /// <param name="walls">The affine wall sheet with explicit straight boundaries.</param>
    /// <param name="bodies">The tool body or sheet records in imprint order.</param>
    /// <param name="starts">The finite points matching corners at the start of the wall chains.</param>
    /// <param name="along">The finite, nonzero sweep direction.</param>
    /// <param name="tolerance">The optional finite positive imprint tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels conversion, imprinting, side proofs, or removal.</param>
    /// <returns>The retained portable walls and their face sources, or null when no wall face is divided.</returns>
    /// <inheritdoc cref="Brep.StopAtBodies" path="/exception"/>
    public static BrepStopAtBodiesRecordResult? StopAtBodies(BrepRecord walls, ReadOnlySpan<BrepRecord> bodies,
        ReadOnlySpan<Point3d> starts, Vector3d along, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (bodies.Length > Brep.MaximumStopBodies)
            throw new ArgumentException("Supply at most 10,000 stopping bodies.", nameof(bodies));
        var wall = BrepConverter.ToKernel(walls, validateTopology: true);
        var tools = new Brep[bodies.Length];
        for (var i = 0; i < tools.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            tools[i] = BrepConverter.ToKernel(bodies[i], validateTopology: true);
        }
        var result = wall.StopAtBodies(tools, starts, along, tolerance, cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        return result is null ? null : new(BrepConverter.ToRecordWithRadialUses(result.Body), result.FaceSources);
    }
}
