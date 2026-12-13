// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts loft, loft_sheet, and sweep_stations in solidcore-ops/src/sweep.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>An uncapped portable loft and the original input curves traced to each face.</summary>
/// <param name="Body">The portable sheet topology and geometry.</param>
/// <param name="FaceSources">Sorted input curve indices in section order for each face in record order.</param>
public sealed record LoftSheetRecordResult(BrepRecord Body, ImmutableArray<ImmutableArray<int>> FaceSources);

public static partial class BrepOperations
{
    /// <summary>Interpolates a portable sheet or capped solid through bounded section records.</summary>
    /// <param name="sections">The curves of each section in loft order.</param>
    /// <param name="degree">The loft direction degree from one through three.</param>
    /// <param name="capEnds">Whether to require a solid with planar caps.</param>
    /// <param name="modelTolerance">The positive distance for joining curves and sewing faces.</param>
    /// <param name="cancellationToken">Cancels conversion and construction.</param>
    /// <returns>The portable loft body.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateLoft" path="/exception"/>
    public static BrepRecord Loft(ReadOnlySpan<ImmutableArray<CurveRecord>> sections, int degree = 3, bool capEnds = true,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        var curves = ReadLoftRecords(sections, cancellationToken);
        var body = TryLoftPlanarSides(curves, degree, capEnds, modelTolerance, cancellationToken) ??
            BrepPrimitives.CreateLoft(curves, degree, capEnds, modelTolerance, cancellationToken);
        return BrepConverter.ToRecord(body);
    }

    /// <summary>Interpolates an uncapped portable loft with its face-to-curve provenance.</summary>
    /// <param name="sections">The curves of each section. Every section supplies the same number of curves.</param>
    /// <param name="degree">The loft direction degree from one through three.</param>
    /// <param name="modelTolerance">The positive distance for joining curves and sewing faces.</param>
    /// <param name="cancellationToken">Cancels conversion and construction.</param>
    /// <returns>The portable sheet body and the source curve indices of its faces.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateLoftSheet" path="/exception"/>
    public static LoftSheetRecordResult LoftSheet(ReadOnlySpan<ImmutableArray<CurveRecord>> sections, int degree = 3,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        var result = BrepPrimitives.CreateLoftSheet(ReadLoftRecords(sections, cancellationToken), degree,
            modelTolerance, cancellationToken);
        return new(BrepConverter.ToRecord(result.Body), result.FaceSources);
    }

    /// <summary>Interpolates a portable body through explicitly transformed copies of a profile.</summary>
    /// <param name="profile">The bounded portable curves in authored model coordinates.</param>
    /// <param name="stations">Two through 4096 regular affine station transforms.</param>
    /// <param name="ends">The requested end treatment.</param>
    /// <param name="modelTolerance">The positive distance for joining curves and sewing faces.</param>
    /// <param name="cancellationToken">Cancels conversion and construction.</param>
    /// <returns>The portable sweep body.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateStationSweep" path="/exception"/>
    public static BrepRecord SweepStations(ReadOnlySpan<CurveRecord> profile, ReadOnlySpan<Transform3d> stations,
        StationSweepEnds ends = StationSweepEnds.Capped, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToRecord(BrepPrimitives.CreateStationSweep(ReadSweepSection(profile), stations, ends,
            modelTolerance, cancellationToken));
    }

    private static ImmutableArray<ICurve3d>[] ReadLoftRecords(ReadOnlySpan<ImmutableArray<CurveRecord>> sections,
        CancellationToken cancellationToken)
    {
        var result = new ImmutableArray<ICurve3d>[sections.Length];
        for (var i = 0; i < result.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            result[i] = [.. ReadSweepSection(sections[i].AsSpan())];
        }
        return result;
    }
}
