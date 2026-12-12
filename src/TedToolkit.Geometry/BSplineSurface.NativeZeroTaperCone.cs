// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the zero-taper labelled cone in surface/implicit.rs::recognise and
// surface/cone/p2.rs::is_nurb_surface_cone_on.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal CylinderSurface3d? RecognizeNativeZeroTaperCone()
    {
        if (_weights.Length == 0 || DegreeU + DegreeV != 3)
            return null;

        var angularU = DegreeU == 2;
        var knots = angularU ? _knotsU : _knotsV;
        for (var start = 0; start < knots.Length;)
        {
            var next = start + 1;
            while (next < knots.Length && knots[next] == knots[start])
                next++;
            var multiplicity = start == 0 || next == knots.Length ? 3 : 2;
            if (next - start != multiplicity)
                return null;
            start = next;
        }

        // SolidCore leaves an authored Cone classified as a cone when both row
        // radii agree and the half angle is zero. Use the certified parallel
        // rulings and radial enclosure for its equivalent managed equation.
        return RecognizeParallelRuledCylinder(angularU);
    }
}
