// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/tube_cope.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>The endpoint, stock axis, section axes, and straight length of a portable tube end.</summary>
public readonly record struct TubeCopeTerminalRecord(Coordinate3 Origin, Coordinate3 Axis, Coordinate3 SectionX, Coordinate3 SectionY, double Length);

/// <summary>A portable mating cylinder with its outside radius and existing end cut depths.</summary>
public readonly record struct TubeCopeMateRecord(Coordinate3 Origin, Coordinate3 Axis, double Radius, double Length,
    double CopedStart = 0, double CopedEnd = 0);

/// <summary>The coordinate bounds of a swept portion of the tube.</summary>
public readonly record struct TubeCopeBoundsRecord(Coordinate3 Min, Coordinate3 Max);

/// <summary>The snapped origin of the mating cylinder and the cut depth in model units.</summary>
public readonly record struct TubeCopeFitRecord(Coordinate3 SnappedOrigin, double Depth);

/// <summary>The axis and radius of a mating support through the tube endpoint.</summary>
public readonly record struct TubeCopeSupportRecord(Coordinate3 Axis, double Radius);

/// <summary>A portable retained cut, including the terminal, outside radius, mate supports, and depth.</summary>
public sealed record TubeCopeDefinitionRecord(TubeCopeTerminalRecord End, double Radius, ImmutableArray<TubeCopeSupportRecord> Mates, double Depth);

/// <summary>A portable geometric development of the outside cut, from seam to seam.</summary>
public sealed record TubeCopeTemplateRecord(ImmutableArray<Coordinate2> Points, Coordinate3 SeamDirection, double Circumference, double OuterDiameter);
