// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable facade in solidcore-ops/src/sweep/controlled.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Portable orientation, twist, scale and guide inputs for a capped controlled sweep.</summary>
/// <param name="Transport">How the section orientation follows the path.</param>
/// <param name="UpDirection">The orientation direction for upright transport.</param>
/// <param name="TwistRadians">The signed twist in radians from start to end.</param>
/// <param name="EndScale">The transverse scale at the final section.</param>
/// <param name="Rails">Up to two portable guide curves.</param>
/// <param name="RailFit">How the guide chord scales the section.</param>
public sealed record ControlledSweepOptionsRecord(SweepTransport Transport = SweepTransport.Follow,
    Coordinate3 UpDirection = default, double TwistRadians = 0, double EndScale = 1, ImmutableArray<CurveRecord> Rails = default,
    RailFit RailFit = RailFit.Scale);

/// <summary>A swept solid and the face provenance in its portable topology.</summary>
/// <param name="Body">The swept B-rep.</param>
/// <param name="StartCaps">The starting cap face IDs in the output record.</param>
/// <param name="EndCaps">The final cap face IDs in the output record.</param>
/// <param name="Walls">The wall face IDs and their authored profile indices.</param>
/// <param name="StationCount">The number of interpolated sections.</param>
public sealed record ControlledSweepRecordResult(BrepRecord Body, ImmutableArray<BrepFaceId> StartCaps,
    ImmutableArray<BrepFaceId> EndCaps, ImmutableArray<ControlledSweepWall> Walls, int StationCount);

public static partial class BrepOperations
{
    /// <summary>Sweeps a closed section along a controlled open path and reports where each output face came from.</summary>
    /// <param name="profile">The portable spatial curves of the authored section.</param>
    /// <param name="profileNormal">The section plane normal.</param>
    /// <param name="path">The measured open path of analytic pieces.</param>
    /// <param name="options">The portable transport, twist, scale and rail options.</param>
    /// <param name="modelTolerance">The positive finite model distance for matching section endpoints.</param>
    /// <param name="cancellationToken">Cancels station placement and skin interpolation.</param>
    /// <returns>The swept record with cap and wall provenance.</returns>
    /// <seealso cref="BrepPrimitives.CreateControlledSweep"/>
    public static ControlledSweepRecordResult SweepControlled(ReadOnlySpan<CurveRecord> profile, Coordinate3 profileNormal,
        SweepStationPath path, ControlledSweepOptionsRecord? options = null, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        options ??= new();
        var (x, y, z) = options.UpDirection;
        var laws = new SweepStationOptions(options.Transport, new(x, y, z), options.TwistRadians, options.EndScale,
            Rails: options.Rails.IsDefaultOrEmpty ? [] : [.. options.Rails.Select(CurveConverter.ToKernel)], RailFit: options.RailFit);
        var result = BrepPrimitives.CreateControlledSweep(ReadSweepSection(profile),
            new(profileNormal.X, profileNormal.Y, profileNormal.Z), path, laws, modelTolerance, cancellationToken);
        return new(BrepConverter.ToRecordWithRadialUses(result.Body), result.StartCaps, result.EndCaps, result.Walls, result.StationCount);
    }
}
