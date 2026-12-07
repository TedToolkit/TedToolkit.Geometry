// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts continuity_report in SolidCore's solidcore-ops/src/continuity.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The geometric order reached at every measured station, subject to the supplied tolerances.</summary>
public enum SeamContinuityOrder
{
    /// <summary>Coinciding projected positions.</summary>
    G0,
    /// <summary>Matching oriented normals.</summary>
    G1,
    /// <summary>Matching cross-seam normal curvature.</summary>
    G2,
    /// <summary>Matching first arc-length derivatives of normal curvature.</summary>
    G3,
    /// <summary>Matching second arc-length derivatives of normal curvature.</summary>
    G4,
}

/// <summary>The caller's finite nonnegative limits for the five measured differences.</summary>
/// <param name="Gap">Maximum distance between the feet in model units.</param>
/// <param name="NormalAngleRadians">Maximum angle between the oriented normals in radians.</param>
/// <param name="CurvatureJump">Maximum curvature jump in inverse model units.</param>
/// <param name="CurvatureChangeJump">Maximum jump of the first arc-length curvature derivative.</param>
/// <param name="CurvatureChangeRateJump">Maximum jump of the second arc-length curvature derivative.</param>
public readonly record struct SeamContinuityTolerances(double Gap, double NormalAngleRadians,
    double CurvatureJump, double CurvatureChangeJump, double CurvatureChangeRateJump);

/// <summary>The zero-based index of the first worst station for each measured difference.</summary>
public readonly record struct SeamWorstStations(int Gap, int NormalAngle, int CurvatureJump, int CurvatureChangeJump, int CurvatureChangeRateJump);

/// <summary>Sampled seam measurements and the independent whole-edge tangency certificate, when available.</summary>
/// <param name="Edge">The edge in record order.</param>
/// <param name="Stations">The stations that supplied a measurement.</param>
/// <param name="WorstStations">The first station attaining the largest value for each of G0 through G4.</param>
/// <param name="OrderAtStations">The highest consecutive order passing all tolerances, or null when the gap fails.</param>
/// <param name="WholeEdgeTangency">The whole-edge G1 decision and its evidence, or null when unavailable.</param>
public sealed record SeamContinuityReport(BrepEdgeId Edge, ReadOnlyMemory<SeamContinuityStation> Stations,
    SeamWorstStations WorstStations, SeamContinuityOrder? OrderAtStations, BrepEdgeTangencyResult? WholeEdgeTangency);

/// <summary>Measured seams in record order and selected seams lacking a usable station.</summary>
public sealed record BrepContinuityReport(ReadOnlyMemory<SeamContinuityReport> Seams, ReadOnlyMemory<BrepEdgeId> Unmeasured);

public static partial class BrepOperations
{
    /// <summary>Measures edge continuity in a portable body and obtains whole-edge tangency decisions.</summary>
    /// <param name="record">The B-rep record containing the seams.</param>
    /// <param name="stationCount">The number of stations per edge, between 3 and 257 inclusive.</param>
    /// <param name="tolerances">The limits for each measured difference.</param>
    /// <param name="edges">The selected seam IDs. An empty selection visits every seam between two distinct faces.</param>
    /// <param name="cancellationToken">A token that cancels work between edges and during tangency certification.</param>
    /// <returns>The measured seams and the IDs whose stations could not be measured.</returns>
    /// <remarks>An angle tolerance at least π still grades the samples. Whole-edge certification accepts angles below π.</remarks>
    public static BrepContinuityReport GetContinuityReport(BrepRecord record, int stationCount, SeamContinuityTolerances tolerances,
        ReadOnlySpan<BrepEdgeId> edges = default, CancellationToken cancellationToken = default)
    {
        Span<double> limits = stackalloc double[5];
        ReadContinuityLimits(stationCount, tolerances, limits);
        cancellationToken.ThrowIfCancellationRequested();

        return MeasureSeamContinuity(BrepConverter.ToKernel(record), stationCount, edges, limits, cancellationToken);
    }

    private static BrepContinuityReport MeasureSeamContinuity(Brep body, int stationCount, ReadOnlySpan<BrepEdgeId> edges,
        ReadOnlySpan<double> limits, CancellationToken cancellationToken)
    {
        var all = edges.IsEmpty;
        var selected = all ? Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index))
            : edges.ToArray().Distinct().OrderBy(edge => edge.Index);
        var seams = new List<SeamContinuityReport>();
        var unmeasured = new List<BrepEdgeId>();
        foreach (var edge in selected)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (body.GetOutwardSeamFaceUses(edge) is not { } pair)
            {
                if (!all)
                    throw new ArgumentException("Every selected edge must join two distinct faces.", nameof(edges));
                continue;
            }
            var normalAngleTolerance = limits[1];
            var tangency = normalAngleTolerance < Math.PI
                ? body.GetEdgeTangency(edge, normalAngleTolerance, cancellationToken)
                : null;
            var stations = body.SampleEdgeContinuity(edge, pair.First, pair.Second, stationCount);
            if (stations.Length == 0)
                unmeasured.Add(edge);
            else
                seams.Add(GradeSeam(edge, stations, limits, tangency));
        }
        return new(seams.ToArray(), unmeasured.ToArray());
    }

    private static void ReadContinuityLimits(int stationCount, SeamContinuityTolerances tolerances, Span<double> limits)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(stationCount, 3);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(stationCount, 257);
        limits[0] = tolerances.Gap;
        limits[1] = tolerances.NormalAngleRadians;
        limits[2] = tolerances.CurvatureJump;
        limits[3] = tolerances.CurvatureChangeJump;
        limits[4] = tolerances.CurvatureChangeRateJump;
        foreach (var limit in limits)
            if (!(limit >= 0 && double.IsFinite(limit)))
                throw new ArgumentOutOfRangeException(nameof(tolerances));
    }

    private static SeamContinuityReport GradeSeam(BrepEdgeId edge, SeamContinuityStation[] stations,
        ReadOnlySpan<double> limits, BrepEdgeTangencyResult? tangency)
    {
        Span<int> worst = stackalloc int[5];
        Span<double> maximum = stackalloc double[5];
        Span<double> values = stackalloc double[5];
        worst.Clear();
        ReadDifferences(stations[0].Measure, maximum);
        for (var i = 1; i < stations.Length; i++)
        {
            ReadDifferences(stations[i].Measure, values);
            for (var order = 0; order < values.Length; order++)
                if (values[order] > maximum[order])
                {
                    worst[order] = i;
                    maximum[order] = values[order];
                }
        }
        SeamContinuityOrder? grade = null;
        for (var order = 0; order < maximum.Length && maximum[order] <= limits[order]; order++)
            grade = (SeamContinuityOrder)order;

        return new(edge, stations, new(worst[0], worst[1], worst[2], worst[3], worst[4]), grade, tangency);

        static void ReadDifferences(SeamContinuityMeasure measure, Span<double> target)
        {
            target[0] = measure.Gap;
            target[1] = measure.NormalAngleRadians;
            target[2] = measure.CurvatureJump;
            target[3] = measure.CurvatureChangeJump;
            target[4] = measure.CurvatureChangeRateJump;
        }
    }
}
