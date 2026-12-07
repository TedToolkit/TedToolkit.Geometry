// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Represents the exact sweep plans in SolidCore's faceted_exchange/sweep.rs. See NOTICE.

using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>The origin and two unit in-plane axes of a planned source sweep.</summary>
public readonly record struct FacetSweepFrameRecord(Coordinate3 Origin, Coordinate3 XAxis, Coordinate3 YAxis);

/// <summary>An oriented source boundary for exact prism reconstruction.</summary>
[JsonPolymorphic(TypeDiscriminatorPropertyName = "kind")]
[JsonDerivedType(typeof(FacetSweepRingRecord.Circle), "circle")]
[JsonDerivedType(typeof(FacetSweepRingRecord.Polygon), "polygon")]
public abstract record FacetSweepRingRecord
{
    /// <summary>A whole circle validated against its original analytical provenance.</summary>
    public sealed record Circle(Coordinate2 Center, double Radius, bool CounterClockwise) : FacetSweepRingRecord;

    /// <summary>The retained source polygon corners in oriented boundary order.</summary>
    public sealed record Polygon(ImmutableArray<Coordinate2> Corners) : FacetSweepRingRecord;
}

/// <summary>A counterclockwise outer ring and clockwise holes.</summary>
public sealed record FacetSweepRegionRecord(FacetSweepRingRecord Outer, ImmutableArray<FacetSweepRingRecord> Holes);

/// <summary>Profiles swept along the frame normal between two signed distances from its origin.</summary>
public sealed record FacetSweepPlanRecord(FacetSweepFrameRecord Frame, double Start, double End,
    ImmutableArray<FacetSweepRegionRecord> Regions);

/// <summary>The reason why a source sweep could not be prepared.</summary>
public enum FacetSweepRefusalRecord
{
    /// <summary>The plan was produced.</summary>
    None,
    /// <summary>The host sweep lacks a usable direction perpendicular to its profile.</summary>
    Oblique,
    /// <summary>The host depth does not exceed the minimum positive depth.</summary>
    NoDepth,
    /// <summary>The host placement cannot supply an orthonormal profile frame.</summary>
    InvalidFrame,
    /// <summary>A swept host corner exceeds the design coordinate limit.</summary>
    OutsideDesign,
    /// <summary>The host profile does not enclose a usable region.</summary>
    EmptyProfile,
    /// <summary>An opening lacks a usable direction perpendicular to its profile.</summary>
    ObliqueOpening,
    /// <summary>An opening placement cannot supply an orthonormal profile frame.</summary>
    InvalidOpeningFrame,
}
