// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public readonly partial record struct Vector3d
{
    /// <summary>Gets the axis and angle of the least turn from this vector to a target direction.</summary>
    /// <param name="target">The direction to turn toward.</param>
    /// <param name="axis">The unit axis on success.</param>
    /// <param name="angleRadians">The turn from zero to π radians on success, subject to floating-point range.</param>
    /// <returns>True when both vectors have finite components and a nonzero computed length.</returns>
    /// <remarks>The axis follows the cross product when its length exceeds 1e-9. Near parallel directions use a deterministic fallback.</remarks>
    public bool TryGetLeastTurnTo(Vector3d target, out Vector3d axis, out double angleRadians)
    {
        // SolidCore geom/vector3d.rs::Vec3::least_turn_to uses the raw squared lengths.
        axis = default;
        angleRadians = 0;
        if (!IsFinite || !target.IsFinite || Math.Sqrt(LengthSquared) == 0 || Math.Sqrt(target.LengthSquared) == 0)
            return false;

        var cross = Cross(target);
        var crossLength = Math.Sqrt(cross.LengthSquared);
        angleRadians = DeterministicAtan2.Evaluate(crossLength, Dot(target));
        if (IsTurnAxis(crossLength))
        {
            axis = cross.Divide(crossLength);
            return true;
        }

        var cardinal = Math.Abs(X) < 0.9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        var perpendicular = Cross(cardinal);
        var length = Math.Sqrt(perpendicular.LengthSquared);
        axis = IsTurnAxis(length) ? perpendicular.Divide(length) : new(0, 0, 1);
        return true;

        static bool IsTurnAxis(double length) => length > 1e-9 && double.IsFinite(length);
    }
}
