// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts doc/src/tspline_surface.rs::Definition and doc/src/forms/placement.rs::Placement.

using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>The local editable T-spline and its rigid placement in a component.</summary>
/// <param name="LocalCage">The original grid and frame controls in local coordinates.</param>
/// <param name="Origin">Component position of the local grid origin.</param>
/// <param name="XAxis">Component direction of increasing local X.</param>
/// <param name="YAxis">Component direction of increasing local Y.</param>
/// <param name="ZAxis">The supplied normal, retained independently to reproduce its authored rounding.</param>
[JsonUnmappedMemberHandling(JsonUnmappedMemberHandling.Disallow)]
public sealed record TSplineSheetDefinitionRecord(
    [property: JsonRequired] TSplineSurfaceRecord LocalCage,
    [property: JsonRequired] Coordinate3 Origin,
    [property: JsonRequired] Coordinate3 XAxis,
    [property: JsonRequired] Coordinate3 YAxis,
    [property: JsonRequired] Coordinate3 ZAxis);
