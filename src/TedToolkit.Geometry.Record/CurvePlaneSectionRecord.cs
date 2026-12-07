// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts PlaneSection and PlanePart in solidcore-record/src/curve_query.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>Represents the isolated points and coplanar parts of a free curve section.</summary>
/// <param name="IsInPlane">Whether coplanar parts cover the entire requested interval.</param>
/// <param name="Points">Isolated intersections in curve order, in the supplied plane's local coordinates.</param>
/// <param name="InPlane">Coplanar parts in curve order, with their original parameters and positions.</param>
/// <remarks>A whole coplanar interval has empty collections. A miss has empty collections and <see cref="IsInPlane"/> is false.</remarks>
public sealed record CurvePlaneSectionRecord(bool IsInPlane, ImmutableArray<Coordinate2> Points,
    ImmutableArray<CurvePlanePartRecord> InPlane);

/// <summary>Represents a continuous part of a free curve lying in the section plane.</summary>
/// <param name="Interval">The closed interval in the original curve record's parameter units.</param>
/// <param name="Start">The original spatial point at the first parameter.</param>
/// <param name="End">The original spatial point at the last parameter.</param>
public readonly record struct CurvePlanePartRecord(TrimIntervalRecord Interval, Coordinate3 Start, Coordinate3 End);
