// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/round_face.rs and the seat in shaft_spline.rs.

namespace TedToolkit.Geometry.Record;

/// <summary>A cylindrical wall with a unit axis direction, a radius, and two signed end stations.</summary>
public readonly record struct CylindricalFaceRecord(Coordinate3 AxisPoint, Coordinate3 AxisDirection, double Radius, double Start,
    double End);

/// <summary>The cross product length of two line directions and the distance from the line origin to the axis.</summary>
public readonly record struct RoundFaceAxisGapRecord(double Lean, double Distance);

/// <summary>The full chord length and the chord's cross product length with the axis direction.</summary>
public readonly record struct RoundFaceChordGapRecord(double Length, double Lean);

/// <summary>A placement at a cylindrical wall's end, its inward sign, length and reference point.</summary>
public readonly record struct RoundFaceSeatRecord(FrameRecord Frame, double Inward, double Room, Coordinate3 ReferencePoint);

/// <summary>A body's inward bounds and largest transverse coordinate magnitude in the seat frame.</summary>
public readonly record struct RoundFaceExtentRecord(double Low, double High, double Across);

/// <summary>Portable geometric observations of the end of a cylindrical wall.</summary>
public readonly record struct RoundFaceEndRecord(bool Free, bool Open, bool CanRunOut, double Through, bool Step,
    double NeckRadius, double EndLength, double RimRadius, bool IsConical);

/// <summary>A circular slab in the seat's plane, with its signed levels along the plane normal.</summary>
public readonly record struct RoundFaceGrowBlockRecord(FrameRecord Frame, double Radius, double From, double To);
