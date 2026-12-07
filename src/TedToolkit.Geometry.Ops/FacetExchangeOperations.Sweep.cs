// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact sweep planning in SolidCore's faceted_exchange/sweep.rs. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Prepares the exact straight prism profile and signed sweep interval.</summary>
    /// <param name="extrusion">The source extrusion, including the provenance of analytical rings.</param>
    /// <param name="coordinateLimit">The maximum magnitude allowed along each parent-coordinate axis.</param>
    /// <param name="circleSamples">The expected analytical circle sample count. Zero keeps all rings polygonal.</param>
    /// <param name="plan">The exact sweep description on success.</param>
    /// <param name="refusal">The reason no plan was produced, or <see cref="FacetSweepRefusalRecord.None"/>.</param>
    /// <exception cref="ArgumentNullException"><paramref name="extrusion"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="circleSamples"/> is negative.</exception>
    public static bool TryPlanPrism(FacetProfileExtrusionRecord extrusion, double coordinateLimit, int circleSamples,
        [NotNullWhen(true)] out FacetSweepPlanRecord? plan, out FacetSweepRefusalRecord refusal)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(circleSamples);
        refusal = (FacetSweepRefusalRecord)FacetSweepPlanning.Prism(ReadExtrusion(extrusion), coordinateLimit, circleSamples,
            out var prepared);
        plan = prepared is null ? null : WriteSweep(prepared);
        return plan is not null;
    }

    /// <summary>Groups straight opening profiles by their paired sweep planes in first occurrence order.</summary>
    /// <param name="host">The extrusion whose end faces determine flush extension.</param>
    /// <param name="openings">The candidate openings in source order.</param>
    /// <param name="circleSamples">The expected analytical circle sample count. Zero keeps all rings polygonal.</param>
    /// <param name="plans">The signed sweep plans, each in the frame of its first opening.</param>
    /// <param name="refusal">The first invalid opening reason, or <see cref="FacetSweepRefusalRecord.None"/>.</param>
    /// <remarks>Small gaps at host end faces are extended past the face. An opening whose ring collapses may leave an empty slab.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="host"/>, <paramref name="openings"/> or an opening is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="circleSamples"/> is negative.</exception>
    public static bool TryPlanOpeningSlabs(FacetProfileExtrusionRecord host, IEnumerable<FacetProfileExtrusionRecord> openings,
        int circleSamples, out ImmutableArray<FacetSweepPlanRecord> plans, out FacetSweepRefusalRecord refusal)
    {
        ArgumentNullException.ThrowIfNull(openings);
        ArgumentOutOfRangeException.ThrowIfNegative(circleSamples);
        refusal = (FacetSweepRefusalRecord)FacetSweepPlanning.OpeningSlabs(ReadExtrusion(host), openings.Select(ReadExtrusion),
            circleSamples, out var prepared);
        plans = [.. prepared.Select(WriteSweep)];
        return refusal == FacetSweepRefusalRecord.None;
    }

    private static FacetSweepPlanRecord WriteSweep(FacetSweepPlan plan) =>
        new(new(Write(plan.Frame.Origin), Write(plan.Frame.X.AsPoint()), Write(plan.Frame.Y.AsPoint())),
            plan.Start, plan.End, [.. plan.Regions.Select(r => new FacetSweepRegionRecord(WriteRing(r.Outer), [.. r.Holes.Select(WriteRing)]))]);

    private static FacetSweepRingRecord WriteRing(FacetSweepRing ring) => ring switch
    {
        FacetSweepRing.Circle circle => new FacetSweepRingRecord.Circle(new(circle.Center.X, circle.Center.Y),
            circle.Radius, circle.CounterClockwise),
        FacetSweepRing.Polygon polygon => new FacetSweepRingRecord.Polygon([.. polygon.Corners.Select(p => new Coordinate2(p.X, p.Y))]),
        _ => throw new InvalidOperationException("Unrecognized facet sweep boundary."),
    };
}
