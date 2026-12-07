// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/member_turn.rs and Vec3::square_turn in geom/vector3d.rs.

namespace TedToolkit.Geometry;

/// <summary>Measurements for turning a flat side of a member parallel to a line.</summary>
/// <param name="Turn">The nearest signed rotation in radians about the axis.</param>
/// <param name="NormalAlongAxis">The absolute dot product of the unit normal and axis.</param>
/// <param name="LineOffAxis">The unsigned angle in radians between the line and the axis.</param>
public readonly record struct MemberTurnMeasure(double Turn, double NormalAlongAxis, double LineOffAxis);

/// <summary>Measures rotation about the longitudinal axis of a member.</summary>
public static class MemberOrientation
{
    /// <summary>Measures the turn that makes the side perpendicular to its normal parallel to a line.</summary>
    /// <param name="axis">The oriented longitudinal direction.</param>
    /// <param name="faceNormal">The normal to the member side.</param>
    /// <param name="line">The direction of the target line, in either sense.</param>
    /// <param name="measure">The turn in (-π/2, π/2] and the two alignment measurements on success.</param>
    /// <returns>True when the vectors have usable finite directions.</returns>
    /// <remarks>The turn is zero when the line or normal is close enough to the axis to leave it indeterminate.</remarks>
    public static bool TryMeasureParallelTurn(Vector3d axis, Vector3d faceNormal, Vector3d line, out MemberTurnMeasure measure)
    {
        measure = default;
        if (!axis.TryGetLengthAndDirection(out var axisLength, out var unitAxis) || axisLength < Line3d.EffectiveZero ||
            !faceNormal.TryGetLengthAndDirection(out var normalLength, out var unitNormal) || normalLength < Line3d.EffectiveZero ||
            !line.TryGetLengthAndDirection(out var lineLength, out var unitLine) || lineLength < Line3d.EffectiveZero)
            return false;
        var normalAlong = Math.Min(1, Math.Abs(unitNormal.Dot(unitAxis)));
        var target = unitAxis.Cross(unitLine);
        var lineOff = Math.Atan2(target.Length, Math.Abs(unitAxis.Dot(unitLine)));
        var turn = 0d;
        if (lineOff >= 1e-9 && normalAlong <= 1 - 1e-9)
        {
            var start = unitAxis.Cross(unitNormal).Cross(unitAxis);
            turn = Math.Atan2(unitAxis.Dot(start.Cross(target)), start.Dot(target));
            if (turn > Math.PI / 2)
                turn -= Math.PI;
            else if (turn <= -Math.PI / 2)
                turn += Math.PI;
        }
        measure = new(turn, normalAlong, lineOff);
        return true;
    }
}
