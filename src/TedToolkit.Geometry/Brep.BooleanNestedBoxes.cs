// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the difference side selection and nested void flags in boolean/merge/p4.rs.
// See mass/integrator/properties.rs::a_shelled_box_is_measured_in_one_pass_square_or_turned.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // The six outward axial half-spaces certify strict containment. There are
    // two uncut shells, so no new intersection curves or face samples are needed.
    private Brep? TrySubtractNestedBox(Brep tool, double zone, CancellationToken cancellationToken)
    {
        if (_faces.Length != 6 || tool._faces.Length != 6)
            return null;

        try
        {
            if (!ReadBoxBounds(this, out var outer) || !ReadBoxBounds(tool, out var inner))
                return null;
            var clearance = 2 * Math.Max(zone, Math.Max(Tolerance, tool.Tolerance));
            for (var i = 0; i < 3; i++)
            {
                if (!Separated(PerimeterCoordinate(outer.Min, i), PerimeterCoordinate(inner.Min, i)) ||
                    !Separated(PerimeterCoordinate(inner.Max, i), PerimeterCoordinate(outer.Max, i)))
                    return null;
            }

            // The cutter's former material side now faces the bounded void.
            // Keep its opposite side in the material, after the outer shell.
            var pair = BrepStitcher.Compose([this, tool]);
            var outside = new BrepFaceUse[_faces.Length];
            var inside = new BrepFaceUse[tool._faces.Length];
            for (var i = 0; i < outside.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                outside[i] = ReadOutwardFaceUse(new(i));
                var wall = tool.ReadOutwardFaceUse(new(i));
                inside[i] = new(new(_faces.Length + wall.Face.Index), !wall.IsReversed);
            }
            var result = BuildNestedWall(pair, outside, [inside], zone, cancellationToken);
            return result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ? result : null;

            bool Separated(double low, double high) => Math.BitIncrement(low + clearance) < high;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        bool ReadBoxBounds(Brep body, out Bounds3d bounds)
        {
            bounds = default;
            if (body._shells.Length != 2 || body._regions.Length != 2 ||
                body._vertices.Length != 8 || body._edges.Length != 12 || body._loops.Length != 6 ||
                body._vertices.Any(v => v.MassAttribute.HasValue || v.Tolerance != 0) ||
                body._edges.Any(e => e.MassAttribute.HasValue || e.Tolerance != 0) ||
                body._faces.Any(f => f.MassAttribute.HasValue || f.Tolerance != 0 || f.Plane is null) ||
                body._loops.Any(loop => loop.TrimCount != 4))
                return false;

            // The box reader checks every corner, directed edge and UV line.
            // Its six distinct signed normals are exactly coordinate unit vectors.
            var (origin, resolution) = body.ReadPlanarCellFrame(0, zone);
            return ExactRoundBuilder.HasRectangularChamferTopology(body, new(0), resolution) &&
                body.TryReadFacePerimeterBox(origin, resolution, cancellationToken, out _, out bounds);
        }
    }
}
