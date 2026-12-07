// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the shaped end's section net in SolidCore's blend/foot_blend.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class WeldBeadSection
{
    /// <summary>Builds the exposed section surface of a tapered or rounded end on a straight joint.</summary>
    /// <param name="joint">The full joint whose endpoints correspond to fractions zero and one.</param>
    /// <param name="firstSupport">The direction into the first support from the joint.</param>
    /// <param name="secondSupport">The direction into the second support from the joint.</param>
    /// <param name="ramp">A nonempty tapered or rounded end in joint fractions, such as a ramp from <see cref="TryPlanStraightEndZones"/>.</param>
    /// <param name="surface">The section surface on success. U is the end's surface station and V runs from the first toe to the second.</param>
    /// <param name="tolerance">Positive absolute tolerance for interpolating a rounded end, in model units.</param>
    /// <returns>True when the supports, end zone and tolerance admit a section surface.</returns>
    public bool TryCreateStraightEndFace(LineSegment3d joint, Vector3d firstSupport, Vector3d secondSupport,
        WeldBeadEndRamp ramp, [NotNullWhen(true)] out BSplineSurface? surface, double tolerance = .01)
    {
        surface = null;
        var tipAtLowEnd = ramp.TipParameter < ramp.FullSectionParameter;
        var start = Math.Min(ramp.TipParameter, ramp.FullSectionParameter);
        var end = Math.Max(ramp.TipParameter, ramp.FullSectionParameter);
        if (ramp.Shape == WeldBeadEnd.Square || !(start >= 0 && start < end && end <= 1) ||
            !(tolerance > 0 && double.IsFinite(tolerance)) ||
            !joint.End.OffsetFrom(joint.Start).TryUnitize(out var along) ||
            !TryProjectSupport(firstSupport, along, out var first) ||
            !TryProjectSupport(secondSupport, along, out var second))
            return false;
        var angle = Math.Atan2(first.Cross(second).Length, first.Dot(second));
        if (Math.Abs(angle - Rails.WedgeAngleRadians) > 1e-9)
            return false;

        var fullRoot = joint.Evaluate(ramp.FullSectionParameter);
        var tip = joint.Evaluate(ramp.TipParameter);
        return WeldBeadGeometry.TryCreateSectionCurve(fullRoot, fullRoot.Along(first, _first),
                fullRoot.Along(second, _second), along, Sagitta, out var fullSection) &&
            TryCreateEndFaceNet(fullSection, fullRoot, tip, start, end, tipAtLowEnd, ramp.Shape, tolerance, out surface);
    }

    private static bool TryProjectSupport(Vector3d support, Vector3d along, out Vector3d projected) =>
        support.Subtract(along.Scale(along.Dot(support))).TryUnitize(out projected);

    private static bool TryCreateEndFaceNet(BSplineCurve section, Point3d root, Point3d tip, double start, double end,
        bool tipAtLowEnd, WeldBeadEnd shape, double tolerance, [NotNullWhen(true)] out BSplineSurface? surface)
    {
        surface = null;
        var width = section.ControlPoints.Length;
        var axial = root.OffsetFrom(tip);
        if (!tip.IsFinite || !axial.IsFinite || !(axial.Length > 0))
            return false;

        var degree = shape == WeldBeadEnd.Taper ? 1 : 3;
        var pieces = 1;
        if (shape == WeldBeadEnd.Round)
        {
            var radialReach = 0d;
            foreach (var control in section.ControlPoints)
                radialReach = Math.Max(radialReach, control.OffsetFrom(root).Length);

            // Cubic Hermite error is bounded by the fourth derivative times the
            // angular interval to the fourth power divided by 384.
            var needed = Math.PI / 2 * Math.Sqrt(Math.Sqrt((axial.Length + radialReach) / 384 / tolerance));
            const int maximumPieces = 4 << 9;
            if (!(needed <= maximumPieces))
                return false;
            pieces = Math.Max(1, (int)Math.Ceiling(needed));
        }
        var points = new Point3d[(degree * pieces + 1) * width];
        var weights = section.Weights.IsEmpty ? [] : new double[points.Length];
        var knots = new double[degree * (pieces + 1) + 2];
        knots.AsSpan(0, degree + 1).Fill(start);
        knots.AsSpan(knots.Length - degree - 1).Fill(end);
        for (var piece = 1; piece < pieces; piece++)
            knots.AsSpan(degree * piece + 1, degree).Fill(start + (end - start) * piece / pieces);

        if (shape == WeldBeadEnd.Taper)
        {
            points.AsSpan(tipAtLowEnd ? 0 : width, width).Fill(tip);
            section.ControlPoints.CopyTo(points.AsSpan(tipAtLowEnd ? width : 0, width));
        }
        else
        {
            var angleStep = Math.CopySign(Math.PI / (2 * pieces), tipAtLowEnd ? 1 : -1);
            for (var piece = 0; piece < pieces; piece++)
            {
                var a = AngleAt(piece);
                var b = AngleAt(piece + 1);
                var (sinA, cosA) = Trig(a);
                var (sinB, cosB) = Trig(b);
                var offset = 3 * piece * width;
                for (var v = 0; v < width; v++)
                {
                    var radial = section.ControlPoints[v].OffsetFrom(root);
                    var p = Station(sinA, cosA, radial, section.ControlPoints[v]);
                    var q = Station(sinB, cosB, radial, section.ControlPoints[v]);
                    points[offset + v] = p;
                    points[offset + width + v] = p.Along(axial.Scale(sinA).Add(radial.Scale(cosA)), angleStep / 3);
                    points[offset + 2 * width + v] = q.Along(axial.Scale(sinB).Add(radial.Scale(cosB)), -angleStep / 3);
                    points[offset + 3 * width + v] = q;
                }
            }
        }
        for (var row = 0; row < points.Length && weights.Length != 0; row += width)
            section.Weights.CopyTo(weights.AsSpan(row, width));
        try
        {
            surface = new(degree, section.Degree, points, knots, section.Knots, weights);
            return true;
        }
        catch (ArgumentException)
        {
            return false;
        }

        double AngleAt(int index) =>
            (Math.PI / 2) * ((tipAtLowEnd ? index : pieces - index) / (double)pieces);

        Point3d Station(double sin, double cos, Vector3d radial, Point3d full) =>
            cos == 1 ? tip : sin == 1 ? full : tip.Along(axial, 1 - cos).Along(radial, sin);

        static (double Sin, double Cos) Trig(double angle) =>
            angle == 0 ? (0, 1) : angle == Math.PI / 2 ? (1, 0) : Math.SinCos(angle);
    }
}
