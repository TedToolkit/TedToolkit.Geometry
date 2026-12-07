// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts CurveRayPoint in solidcore-record/src/curve_query.rs.

namespace TedToolkit.Geometry.Record;

/// <summary>A point on a free curve and the closest point on a forward ray.</summary>
/// <remarks>Positions use the portable <see cref="Coordinate3"/> representation.</remarks>
/// <param name="Parameter">The curve parameter in the record's chart.</param>
/// <param name="Point">The closest point found on the curve.</param>
/// <param name="PointOnRay">The closest point on the forward ray, possibly its origin.</param>
/// <param name="Distance">The distance between the two points in model units, as found by the query.</param>
public readonly record struct CurveRayPointRecord(double Parameter, Coordinate3 Point, Coordinate3 PointOnRay, double Distance);
