// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/hole_stacks.rs.

using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>The tolerances and opening filters for a portable hole stack query.</summary>
/// <param name="TouchingTolerance">The greatest axial gap allowed between layers.</param>
/// <param name="AxisTolerance">The greatest transverse offset allowed in one line of holes.</param>
/// <param name="IncludeSlots">Whether obround openings count.</param>
/// <param name="DiameterRanges">Inclusive diameter or slot-width ranges. An empty array accepts every size.</param>
public readonly record struct HoleStackOptionsRecord(double TouchingTolerance, double AxisTolerance, bool IncludeSlots = true,
    [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)] ImmutableArray<TrimIntervalRecord> DiameterRanges = default);

/// <summary>An obround slot with its end-to-end length and transverse unit direction.</summary>
public readonly record struct HoleStackSlotRecord(double Length, Coordinate3 Along);

/// <summary>The axial interval of a body layer relative to the stack start and the smallest opening in it.</summary>
public readonly record struct HoleStackLayerRecord(int Body, double Diameter, TrimIntervalRecord AxialSpan, HoleStackSlotRecord? Slot);

/// <summary>An ordered stack of openings through touching bodies.</summary>
public sealed record HoleStackRecord(Coordinate3 Axis, Coordinate3 Start, Coordinate3 End, double Grip,
    ImmutableArray<HoleStackLayerRecord> Layers);

/// <summary>An opening outside the stacks, with its entry and depth in the query direction.</summary>
public readonly record struct UnstackedBoreRecord(int Body, Coordinate3 Entry, Coordinate3 Axis, double Diameter, double Depth,
    HoleStackSlotRecord? Slot);

/// <summary>The portable stacks and remaining bores in a set of bodies.</summary>
public sealed record HoleStackResultRecord(ImmutableArray<HoleStackRecord> Stacks, ImmutableArray<UnstackedBoreRecord> Unstacked);
