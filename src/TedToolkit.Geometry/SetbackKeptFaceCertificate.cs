// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the mixed-convexity kept-face test in SolidCore's blend/blend_setback/saddle.rs.

namespace TedToolkit.Geometry;

internal static class SetbackKeptFaceCertificate
{
    private readonly record struct BoundaryLine(Point3d Point, Vector3d Tangent, double Orientation);

    private readonly record struct Piece(BernsteinTensor AfterRail, BernsteinTensor BeforeRail,
        BernsteinTensor? SpringCross, BernsteinTensor? BaseTangent, int Depth);

    internal static bool IsClear(BSplineSurface[] patches, SetbackBezierNet[] nets, int face,
        Vector3d normal, Point3d vertex, double tolerance)
    {
        var count = nets.Length / 2;
        var previous = (face + count - 1) % count;
        var after = patches[face];
        var before = patches[previous];
        var railAfter = ReadLine(after.EvaluateJet(0, 0));
        var railBefore = ReadLine(before.EvaluateJet(0, 1));
        var baseLine = ReadLine(after.EvaluateJet(1, 0));
        var acrossAfter = ReadCrossSign(after.EvaluateJet(.5, 0));
        var acrossBefore = -ReadCrossSign(before.EvaluateJet(.5, 1));
        if (railAfter.Orientation == 0 || railBefore.Orientation == 0 || baseLine.Orientation == 0 ||
            acrossAfter == 0 || acrossBefore == 0)
            return false;

        // On a reflex face the kept region reaches past either rail. On
        // other faces it only reaches the region past both rails.
        var reflex = railAfter.Orientation * Side(railBefore.Point, railAfter.Point, railAfter.Tangent) > 0;
        for (var i = 0; i < nets.Length; i++)
        {
            var net = nets[i];
            var springSign = i == face ? acrossAfter : i == previous ? acrossBefore : 0;
            var spring = springSign != 0 ? SetbackPatchConvexity.ReadNormalNumerator(net, normal).Scale(springSign) : null;
            var root = new Piece(ReadLineField(net, railAfter, normal, tolerance), ReadLineField(net, railBefore, normal, tolerance),
                spring, i == count + face ? ReadLineField(net, baseLine, normal, tolerance) : null,
                SetbackPatchConvexity.GraphSubdivisionDepth);
            if (!Certify(root, reflex, springAtLowV: i == face))
                return false;
        }
        return true;

        BoundaryLine ReadLine(SurfaceDerivatives3d jet) =>
            new(jet.Position, jet.DerivativeU, ReadSign(Side(vertex, jet.Position, jet.DerivativeU)));

        double ReadCrossSign(SurfaceDerivatives3d jet) =>
            ReadSign(jet.DerivativeU.Cross(vertex.OffsetFrom(jet.Position)).Dot(normal));

        double Side(Point3d point, Point3d origin, Vector3d tangent) => point.OffsetFrom(origin).Cross(tangent).Dot(normal);
    }

    private static bool Certify(Piece root, bool reflex, bool springAtLowV)
    {
        var stack = new Stack<Piece>();
        stack.Push(root);
        while (stack.TryPop(out var piece))
        {
            var after = AllAtLeast(piece.AfterRail, strict: false);
            var before = AllAtLeast(piece.BeforeRail, strict: false);
            var outside = reflex ? after && before : after || before;
            if (outside || (piece.SpringCross is { } spring && AllAtLeast(spring, strict: true)) ||
                (piece.BaseTangent is { } tangent && AllAtLeast(tangent, strict: false)))
                continue;
            if (piece.Depth == 0)
                return false;

            var afterParts = piece.AfterRail.SplitFour();
            var beforeParts = piece.BeforeRail.SplitFour();
            var springParts = piece.SpringCross?.SplitFour();
            var baseParts = piece.BaseTangent?.SplitFour();
            for (var i = 0; i < afterParts.Length; i++)
            {
                var touchesSpring = (i % 2 == 0) == springAtLowV;
                stack.Push(new(afterParts[i], beforeParts[i], touchesSpring ? springParts?[i] : null,
                    i == 3 ? baseParts?[i] : null, piece.Depth - 1));
            }
        }
        return true;
    }

    private static BernsteinTensor ReadLineField(SetbackBezierNet net, BoundaryLine line, Vector3d normal, double tolerance)
    {
        var controls = net.Controls;
        var origin = line.Point.OffsetFrom(default);
        var coefficients = new double[controls.Length];
        for (var i = 0; i < coefficients.Length; i++)
        {
            var h = controls[i];
            var offset = h.Numerator.Subtract(origin.Scale(h.Weight));
            coefficients[i] = line.Orientation * offset.Cross(line.Tangent).Dot(normal) + tolerance * h.Weight;
        }
        return new(net.DegreeU, net.DegreeV, coefficients);
    }

    private static bool AllAtLeast(BernsteinTensor tensor, bool strict)
    {
        foreach (var coefficient in tensor.Controls)
            if (!(strict ? coefficient > 0 : coefficient >= 0))
                return false;
        return true;
    }

    private static double ReadSign(double value) => value > 0 ? 1 : value < 0 ? -1 : 0;
}
