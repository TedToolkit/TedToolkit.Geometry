// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Crossing in solidcore-record/src/curve_query.rs.

namespace TedToolkit.Geometry.Record;

/// <summary>A pair of points where two free curves meet in space or in an orthographic projection.</summary>
/// <param name="A">The parameter in the first curve's record chart.</param>
/// <param name="B">The parameter in the second curve's record chart.</param>
/// <param name="OnA">The original spatial point on the first curve.</param>
/// <param name="OnB">The original spatial point on the second curve.</param>
public readonly record struct CurveCrossingRecord(double A, double B, Coordinate3 OnA, Coordinate3 OnB);
