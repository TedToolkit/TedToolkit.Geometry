// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the torus support offset in surface/torus.rs and the wall subtraction in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record ClosedRingTorus(TorusFaceLabel Label, TorusSurface3d Support, SplineSheetSide[] Sides);

    private ClosedRingTorus? ReadClosedRingTorus(double tolerance)
    {
        if (_faces.Length != 1 || _edges.Length != 2 || _vertices.Length != 1)
            return null;
        var face = _faces[0];
        if (face.SurfaceLabel is not TorusFaceLabel label || !(label.MajorRadius > label.MinorRadius && label.MinorRadius > 0) ||
            TryReadOffsetSplineSides(face) is not { } sides)
            return null;
        var support = new TorusSurface3d(label.Frame, label.MajorRadius, label.MinorRadius);
        if (!face.Surface.LiesOnAnalyticSupport(support) ||
            sides[0].Trim.Edge != sides[2].Trim.Edge || sides[1].Trim.Edge != sides[3].Trim.Edge ||
            sides[0].Trim.Edge is null || sides[1].Trim.Edge is null || sides[0].Trim.Edge == sides[1].Trim.Edge)
            return null;
        foreach (var edge in _edges)
        {
            if (edge.StartVertex != new BrepVertexId(0) || edge.EndVertex != edge.StartVertex ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spline ||
                !spline.TryReadOffsetCircle(tolerance, out _, out var sweep) || sweep != Math.Tau)
                return null;
        }
        return new(label, support, sides);
    }

    private Brep MoveClosedRingTorus(ClosedRingTorus torus, double radius, double tolerance)
    {
        var support = torus.Support;
        RequireRegularRingTorusOffset(support.MajorRadius, support.MinorRadius, radius, tolerance);
        var face = _faces[0];
        var form = OffsetToroidalForm(face.NurbsForm, support, radius, hasSeam: true, rectangularBoundary: true, out _);
        return ReplaceRegularOffsetChart(form, torus.Label with { MinorRadius = radius }, torus.Sides).WithTolerance(tolerance);
    }

    private static void RequireRegularRingTorusOffset(double majorRadius, double minorRadius, double radius, double tolerance)
    {
        if (!(radius > tolerance))
            throw new InvalidOperationException("The inward offset consumes the toroidal cavity.");
        if (!double.IsFinite(radius) || radius == minorRadius)
            throw new ArithmeticException("The toroidal offset is below coordinate resolution.");
        if (!(majorRadius - radius > tolerance))
            throw new NotSupportedException("A regular ring-torus offset must stay clear of the axis.");
    }

    private Brep ShellRingTorus(ClosedRingTorus torus, double thickness, double tolerance, CancellationToken cancellationToken)
    {
        var moved = MoveClosedRingTorus(torus, torus.Support.MinorRadius + thickness, tolerance);
        var (outer, inner) = thickness > 0 ? (moved, this) : (this, moved);
        var outerUse = outer.ReadOutwardFaceUse(new(0));
        var innerUse = inner.ReadOutwardFaceUse(new(0));
        var pair = BrepStitcher.Compose([outer, inner]);
        return BuildClosedSheetWall(pair, outerUse, new(new(1), !innerUse.IsReversed), tolerance, cancellationToken);
    }
}
