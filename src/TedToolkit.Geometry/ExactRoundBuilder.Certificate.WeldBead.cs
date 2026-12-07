// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact order-zero bead's cylinder certification from SolidCore. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool CertifyWeldBeadNet(ExactRoundFaceLabel definition, BSplineSurface form, Support first,
        Support second, Line3d spine, Point3d firstFoot, Point3d secondFoot)
    {
        if (definition.NetKind is not (ExactRoundNetKind.Cylinder or ExactRoundNetKind.BSpline) ||
            definition.Chamfer is not { } rails ||
            !WeldBeadSection.TryCreate(rails, definition.Sagitta, out _, out _) ||
            !TryReadSpine(first with { Offset = 0 }, second with { Offset = 0 }, spine.Origin, out var root))
            return false;
        var outward = firstFoot.Midpoint(secondFoot).OffsetFrom(root.Origin);
        if (!WeldBeadGeometry.TryCreateArc(firstFoot, secondFoot, spine.Direction, outward, definition.Sagitta, out var arc))
            return false;
        return form.LiesOnAnalyticSupport(new CylinderSurface3d(arc.Circle.Frame, arc.Circle.Radius));
    }
}
