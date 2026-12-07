// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the side and ramp profiles in SolidCore's develop/bead.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    private readonly record struct BeadProfilePiece(Point2d First, Point2d Last, Point2d Center = default,
        double Radius = 0, double StartAngle = 0, double EndAngle = 0)
    {
        internal bool IsArc => Radius > 0;

        internal Point2d Evaluate(double fraction) => IsArc
            ? AtAngle(StartAngle + (EndAngle - StartAngle) * fraction)
            : First.Along(Last.OffsetFrom(First), fraction);

        internal Point2d AtAngle(double angle)
        {
            var (sin, cos) = Math.SinCos(angle);
            return Center.Along(new(cos, sin), Radius);
        }

        internal double AngleAt(double height)
        {
            var angle = Math.Asin(Math.Clamp((height - Center.Y) / Radius, -1, 1));
            return Math.Cos((StartAngle + EndAngle) / 2) >= 0 ? angle : Math.PI - angle;
        }

        internal double RunAt(double height) => IsArc
            ? AtAngle(AngleAt(height)).X
            : First.X + (height - First.Y) * (Last.X - First.X) / (Last.Y - First.Y);

        internal Vector2d Tangent(double fraction)
        {
            if (!IsArc)
                return Last.OffsetFrom(First);
            var sweep = EndAngle - StartAngle;
            var (sin, cos) = Math.SinCos(StartAngle + sweep * fraction);
            return new(-sin * Radius * sweep, cos * Radius * sweep);
        }
    }

    private sealed class BeadSkinProfile
    {
        private BeadSkinProfile(BeadProfilePiece[] pieces, double[] heights, double crownRun)
        {
            Pieces = pieces;
            Heights = heights;
            CrownRun = crownRun;
        }

        internal BeadProfilePiece[] Pieces { get; }
        internal double[] Heights { get; }
        internal double CrownRun { get; }
        internal double Base => Heights[0];
        internal double Crown => Heights[3];

        internal static BeadSkinProfile Create(SheetBeadSection section, double thickness, double angle, bool raised)
        {
            var (depth, _, _, radiusBase, radiusCrown, _) = section;
            var outerCrown = radiusCrown + thickness;
            var half = Math.Tan(angle / 2);
            var crownRun = radiusBase * half + depth / Math.Tan(angle) + outerCrown * half;
            var baseHeight = raised ? 0 : -thickness;
            var crownHeight = raised ? depth : depth - thickness;
            var baseRadius = raised ? radiusBase : radiusBase + thickness;
            var crownRadius = raised ? outerCrown : radiusCrown;
            var (sin, cos) = Math.SinCos(angle);
            var flange = new Point2d(baseRadius * sin, radiusBase - baseRadius * cos);
            var rampEnd = new Point2d(crownRun - crownRadius * sin, depth - outerCrown + crownRadius * cos);
            BeadProfilePiece baseBend = new(new(0, baseHeight), flange, new(0, radiusBase),
                baseRadius, -Math.PI / 2, -Math.PI / 2 + angle);
            BeadProfilePiece side = new(flange, rampEnd);
            BeadProfilePiece crownBend = new(rampEnd, new(crownRun, crownHeight), new(crownRun, depth - outerCrown),
                crownRadius, Math.PI / 2 + angle, Math.PI / 2);
            return new([baseBend, side, crownBend], [baseHeight, flange.Y, crownBend.Evaluate(0).Y, crownHeight], crownRun);
        }

        internal BeadProfilePiece PieceAt(double height) =>
            height < Heights[1] - 1e-12 ? Pieces[0] : height < Heights[2] - 1e-12 ? Pieces[1] : Pieces[2];
    }
}
