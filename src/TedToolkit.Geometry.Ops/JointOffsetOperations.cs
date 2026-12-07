// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/joint_offset.rs.

namespace TedToolkit.Geometry.Ops;

/// <summary>Provides the joint lateral offset queries.</summary>
public static class JointOffsetOperations
{
    /// <inheritdoc cref="JointOffsets.GetAxes"/>
    public static (Vector3d X, Vector3d Y) GetAxes(Vector3d normal) => JointOffsets.GetAxes(normal);

    /// <inheritdoc cref="JointOffsets.GetMap"/>
    public static JointOffsetMap GetMap(Transform3d attachment, double sign = 1) => JointOffsets.GetMap(attachment, sign);
}
