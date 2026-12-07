// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/member_turn.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The outcome of finding a turn that makes a member side parallel to a line.</summary>
public enum ParallelTurnStatus
{
    /// <summary>The requested turn was determined.</summary>
    Success,
    /// <summary>The normal is outside the side tolerance from being perpendicular to the axis.</summary>
    NotASide,
    /// <summary>A direction is too short or nonfinite.</summary>
    NotALine,
    /// <summary>The line is already parallel to the axis, so the turn is indeterminate.</summary>
    AlongAxis,
}

/// <summary>Operations on the directions of a member and a target line.</summary>
public static class MemberOperations
{
    /// <summary>Finds the nearest rotation of a side that makes it parallel to the target line.</summary>
    /// <param name="axis">The oriented member axis.</param>
    /// <param name="faceNormal">The normal of the selected side.</param>
    /// <param name="line">The target line direction, in either sense.</param>
    /// <param name="radians">The turn in (-π/2, π/2] on success.</param>
    /// <returns>The outcome of the orientation and tolerance checks.</returns>
    public static ParallelTurnStatus GetParallelTurn(Coordinate3 axis, Coordinate3 faceNormal, Coordinate3 line, out double radians)
    {
        radians = 0;
        if (!MemberOrientation.TryMeasureParallelTurn(Read(axis), Read(faceNormal), Read(line), out var measure))
            return ParallelTurnStatus.NotALine;
        if (measure.NormalAlongAxis > 1e-6)
            return ParallelTurnStatus.NotASide;
        if (measure.LineOffAxis < 1e-9)
            return ParallelTurnStatus.AlongAxis;
        radians = measure.Turn;
        return ParallelTurnStatus.Success;

        static Vector3d Read(Coordinate3 value) => new(value.X, value.Y, value.Z);
    }
}
