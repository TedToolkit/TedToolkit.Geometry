// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the geometry values of a SolidCore weld bead section. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>Stores the measurements of a weld bead section at its reference wedge.</summary>
/// <param name="Chord">The distance between the rails.</param>
/// <param name="FirstToeAngleRadians">The chord's angle to the first support.</param>
/// <param name="SecondToeAngleRadians">The chord's angle to the second support.</param>
/// <param name="ConcaveLimit">The open sagitta magnitude on the concave side.</param>
/// <param name="ConvexLimit">The open sagitta magnitude on the convex side.</param>
/// <param name="ConvexOverhangLimit">The convex sagitta at which the arc starts to overhang a toe.</param>
/// <param name="Throat">The nominal throat of the section.</param>
/// <param name="Area">The enclosed transverse area.</param>
public readonly record struct WeldBeadSectionMeasureRecord(double Chord, double FirstToeAngleRadians, double SecondToeAngleRadians,
    double ConcaveLimit, double ConvexLimit, double ConvexOverhangLimit, double Throat, double Area);

/// <summary>Stores the exact circular arc of a weld bead section and its rational control row.</summary>
/// <param name="Frame">The circle's center and oriented XY axes.</param>
/// <param name="Radius">The circle radius.</param>
/// <param name="SweepRadians">The positive sweep from angle zero.</param>
/// <param name="Controls">The five Cartesian controls, with the middle one shared by the two spans.</param>
/// <param name="Weights">The corresponding five rational weights.</param>
public sealed record WeldBeadArcRecord(FrameRecord Frame, double Radius, double SweepRadians,
    ImmutableArray<Coordinate3> Controls, ImmutableArray<double> Weights);
