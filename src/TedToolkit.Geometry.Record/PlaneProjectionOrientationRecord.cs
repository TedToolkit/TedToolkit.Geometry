// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the plane relationship record in solidcore-record/src/projection.rs.

using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>Represents the orientation of one sketch plane's orthogonal projection onto another.</summary>
/// <param name="IsParallel">Whether the two plane normals are parallel within the orientation tolerance.</param>
/// <param name="IsEdgeOn">Whether the projected plane has only roundoff width.</param>
/// <param name="ReversesOrientation">Whether the projection reverses the sign of an oriented area.</param>
public readonly record struct PlaneProjectionOrientationRecord(
    [property: JsonPropertyName("parallel")] bool IsParallel,
    [property: JsonPropertyName("edge_on")] bool IsEdgeOn,
    [property: JsonPropertyName("flip")] bool ReversesOrientation);
