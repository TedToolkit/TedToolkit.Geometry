// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts CurvePoint in solidcore-record/src/curve_query.rs.

namespace TedToolkit.Geometry.Record;

/// <summary>Represents the nearest point found on a free curve.</summary>
/// <param name="Parameter">The parameter in the source curve record's chart.</param>
/// <param name="Point">The model-space position on the curve.</param>
/// <param name="Distance">The distance to the target in model units, as measured by the query.</param>
public readonly record struct CurvePointRecord(double Parameter, Coordinate3 Point, double Distance);
