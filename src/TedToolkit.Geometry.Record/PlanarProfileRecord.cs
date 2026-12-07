// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/profile.rs.

using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>Represents a portable directed planar boundary segment.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(ProfileLineRecord), "line")]
[JsonDerivedType(typeof(ProfileArcRecord), "arc")]
[JsonDerivedType(typeof(ProfileConicRecord), "conic")]
[JsonDerivedType(typeof(ProfileBezierRecord), "bezier")]
public abstract record ProfileSegmentRecord;

/// <summary>Stores a directed line between two profile coordinates.</summary>
public sealed record ProfileLineRecord(Coordinate2 Start, Coordinate2 End) : ProfileSegmentRecord;

/// <summary>Stores a circle center, radius, and signed angular interval in radians.</summary>
public sealed record ProfileArcRecord(Coordinate2 Center, double Radius, double StartAngleRadians,
    double SweepRadians) : ProfileSegmentRecord;

/// <summary>Stores the controls and middle weight of a rational quadratic.</summary>
public sealed record ProfileConicRecord(Coordinate2 Start, Coordinate2 Apex, Coordinate2 End,
    double Weight) : ProfileSegmentRecord;

/// <summary>Stores the ordered controls of a polynomial Bézier, including a cubic.</summary>
public sealed record ProfileBezierRecord(ImmutableArray<Coordinate2> Controls) : ProfileSegmentRecord;

/// <summary>Stores the segments of a planar boundary in traversal order.</summary>
public sealed record PlanarProfileLoopRecord(ImmutableArray<ProfileSegmentRecord> Segments);

/// <summary>Stores an oriented outer loop and the clockwise loops subtracted from it.</summary>
public sealed record PlanarProfileRegionRecord(PlanarProfileLoopRecord Outer, ImmutableArray<PlanarProfileLoopRecord> Holes)
{
    /// <summary>Gets the ordered hole loops.</summary>
    public ImmutableArray<PlanarProfileLoopRecord> Holes { get; init; } = Holes.IsDefault ? [] : Holes;
}

/// <summary>Stores the exact spatial support curve and its forward traversal interval.</summary>
public sealed record PlacedProfileCurveRecord(CurveRecord Curve, TrimIntervalRecord Interval);
