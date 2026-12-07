// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the crease fitting in SolidCore's develop/bead.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    private const double BeadCreaseTolerance = 1e-7;
    private const double BeadCreaseRefusalTolerance = 1e-4;
    private const int MaximumBeadCreasePieces = 512;

    private enum BeadCreaseParameter { Miter, FlankAngle, RampAngle, Height }

    private static bool TryTraceBeadCrease(BeadSkinProfile flank, BeadSkinProfile ramp, double halfWidth,
        double endExpansion, double low, double high, out Point3d[] controls, out double deviation)
    {
        var flankPiece = flank.PieceAt((low + high) / 2);
        var rampPiece = ramp.PieceAt((low + high) / 2);
        var parameter = SelectParameter(flankPiece, rampPiece);
        var start = ParameterAt(low);
        var end = ParameterAt(high);
        var span = end - start;
        var derivativeStep = Math.Max(Math.Abs(span), 1e-12) * 1e-5;
        for (var pieces = 2; ; pieces *= 2)
        {
            controls = new Point3d[3 * pieces + 1];
            deviation = 0;
            var first = At(start);
            var firstTangent = Derivative(start);
            controls[0] = first;
            for (var i = 0; i < pieces; i++)
            {
                var a = AtPiece(i);
                var b = AtPiece(i + 1);
                var last = At(b);
                var lastTangent = Derivative(b);
                var step = (b - a) / 3;
                var p1 = first.Along(firstTangent, step);
                var p2 = last.Along(lastTangent, -step);
                controls[3 * i + 1] = p1;
                controls[3 * i + 2] = p2;
                controls[3 * i + 3] = last;
                for (var j = 1; j <= 3; j++)
                {
                    var fraction = j / 4d;
                    deviation = Math.Max(deviation,
                        EvaluateCreaseCubic(first, p1, p2, last, fraction).OffsetFrom(At(AtPiece(i + fraction))).Length);
                }
                first = last;
                firstTangent = lastTangent;
            }
            if (deviation <= BeadCreaseTolerance || pieces == MaximumBeadCreasePieces)
                return double.IsFinite(deviation) && deviation <= BeadCreaseRefusalTolerance;

            double AtPiece(double position) => start + span * position / pieces;
        }

        double ParameterAt(double height) => parameter switch
        {
            BeadCreaseParameter.Miter or BeadCreaseParameter.FlankAngle => flankPiece.AngleAt(height),
            BeadCreaseParameter.RampAngle => rampPiece.AngleAt(height),
            _ => height,
        };

        Vector3d Derivative(double station) => At(station + derivativeStep).OffsetFrom(At(station - derivativeStep))
            .Scale(.5 / derivativeStep);

        Point3d At(double station)
        {
            switch (parameter)
            {
                case BeadCreaseParameter.Miter:
                    var equalArc = flankPiece.AtAngle(station);
                    var delta = equalArc.X - flankPiece.Center.X;
                    return new(-halfWidth + equalArc.X, -endExpansion + rampPiece.Center.X + delta, equalArc.Y);
                case BeadCreaseParameter.FlankAngle:
                    var onFlank = flankPiece.AtAngle(station);
                    return new(-halfWidth + onFlank.X, -endExpansion + rampPiece.RunAt(onFlank.Y), onFlank.Y);
                case BeadCreaseParameter.RampAngle:
                    var onRamp = rampPiece.AtAngle(station);
                    return new(-halfWidth + flankPiece.RunAt(onRamp.Y), -endExpansion + onRamp.X, onRamp.Y);
                default:
                    return new(-halfWidth + flankPiece.RunAt(station), -endExpansion + rampPiece.RunAt(station), station);
            }
        }
    }

    private static BeadCreaseParameter SelectParameter(BeadProfilePiece flank, BeadProfilePiece ramp)
    {
        if (flank.IsArc && ramp.IsArc && Math.Abs(flank.Radius - ramp.Radius) < 1e-12 &&
            Math.Abs(flank.Center.Y - ramp.Center.Y) < 1e-12)
            return BeadCreaseParameter.Miter;
        if (ramp.IsArc)
            return BeadCreaseParameter.RampAngle;
        return flank.IsArc ? BeadCreaseParameter.FlankAngle : BeadCreaseParameter.Height;
    }

    private static Point3d EvaluateCreaseCubic(Point3d a, Point3d b, Point3d c, Point3d d, double fraction)
    {
        var v = 1 - fraction;
        var ab = v * v * v;
        var bb = 3 * v * v * fraction;
        var cb = 3 * v * fraction * fraction;
        var db = fraction * fraction * fraction;
        return new(a.X * ab + b.X * bb + c.X * cb + d.X * db,
            a.Y * ab + b.Y * bb + c.Y * cb + d.Y * db, a.Z * ab + b.Z * bb + c.Z * cb + d.Z * db);
    }
}
