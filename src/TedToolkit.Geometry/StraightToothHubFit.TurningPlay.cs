// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic turning-contact queries in solidcore/src/teeth/straight.rs.

namespace TedToolkit.Geometry;

public readonly partial record struct StraightToothHubFit
{
    /// <summary>Measures how far the centred hub can turn about the shaft before touching, in radians.</summary>
    public double MeasureTurningPlay(StraightSplineShaftProfile shaft) => MeasureTurningPlay(shaft.GetProfile());

    /// <summary>Measures how far the centred serrated hub can turn about the shaft before touching, in radians.</summary>
    public double MeasureTurningPlay(SerrationShaftProfile shaft) => MeasureTurningPlay(shaft.GetProfile());

    internal double MeasureTurningPlay(StraightToothProfile shaft)
    {
        var pair = CreatePair(shaft, 1e-3 * (1 + shaft.Major));
        var fixedPieces = NearbyPieces(pair.First.Outline).ToArray();
        var turningPieces = NearbyPieces(pair.Second.Outline).ToArray();
        return FirstTouch(fixedPieces, turningPieces, pair.CycleAngle)
            ?? throw new StraightToothException(StraightToothRefusal.TurnsFreely);
    }

    private static IEnumerable<ToothOutlinePiece> NearbyPieces(ToothOutline outline)
    {
        // For small counts this covers the whole ring. Otherwise two neighbouring teeth per side suffice within one pitch.
        var first = outline.ToothCount < 5 ? 0 : -2;
        var end = outline.ToothCount < 5 ? outline.ToothCount : 3;
        for (var i = first; i < end; i++)
            foreach (var piece in outline.ToothPieces)
                yield return piece.Rotate(outline.PitchAngle * i);
    }

    private static double? FirstTouch(ToothOutlinePiece[] fixedPieces, ToothOutlinePiece[] turningPieces, double limit)
    {
        var size = fixedPieces.Concat(turningPieces).Max(piece => Math.Max(Length(piece.Start), Length(piece.End)));
        var within = 1e-9 * Math.Max(1, size);
        double? best = null;
        CheckCorners(turningPieces, fixedPieces, 1);
        CheckCorners(fixedPieces, turningPieces, -1);
        CheckRoundsAgainstLines(turningPieces, fixedPieces, 1);
        CheckRoundsAgainstLines(fixedPieces, turningPieces, -1);
        foreach (var moving in turningPieces.OfType<ToothOutlinePiece.Arc>())
        {
            if (!(Length(moving.Center) > within && moving.Radius > 0))
                continue;
            foreach (var stationary in fixedPieces.OfType<ToothOutlinePiece.Arc>())
            {
                CheckRoundPair(moving, stationary, stationary.Radius + moving.Radius, outward: true);
                CheckRoundPair(moving, stationary, Math.Abs(stationary.Radius - moving.Radius), stationary.Radius > moving.Radius);
            }
        }
        return best;

        bool CanImprove(double turn) => turn <= limit && (!best.HasValue || turn < best.Value);

        void CheckCorners(ToothOutlinePiece[] moving, ToothOutlinePiece[] stationary, double sense)
        {
            foreach (var source in moving)
            {
                Check(source.Start);
                Check(source.End);
            }
            void Check(Point2d corner)
            {
                foreach (var piece in stationary)
                {
                    var turns = piece switch
                    {
                        ToothOutlinePiece.Line line when TryGetLine(line, out var normal, out var level) => OntoLine(corner, sense, normal, level),
                        ToothOutlinePiece.Arc arc => OntoCircle(corner, sense, arc.Center, arc.Radius),
                        _ => [],
                    };
                    foreach (var turn in turns)
                        if (CanImprove(turn) && IsWithin(piece, ToothOutline.Rotate(corner, sense * turn), within))
                            best = turn;
                }
            }
        }

        void CheckRoundsAgainstLines(ToothOutlinePiece[] moving, ToothOutlinePiece[] stationary, double sense)
        {
            foreach (var arc in moving.OfType<ToothOutlinePiece.Arc>())
            {
                if (!(Length(arc.Center) > within && arc.Radius > 0))
                    continue;
                foreach (var line in stationary.OfType<ToothOutlinePiece.Line>())
                    if (TryGetLine(line, out var normal, out var level))
                    {
                        CheckLevel(level + arc.Radius);
                        CheckLevel(level - arc.Radius);

                        void CheckLevel(double near)
                        {
                            foreach (var turn in OntoLine(arc.Center, sense, normal, near))
                            {
                                if (!CanImprove(turn))
                                    continue;
                                var turnedCenter = ToothOutline.Rotate(arc.Center, sense * turn);
                                var point = turnedCenter.Along(normal, level - normal.Dot(turnedCenter.OffsetFrom(default)));
                                if (IsWithin(line, point, within) && IsWithin(arc, ToothOutline.Rotate(point, -sense * turn), within))
                                    best = turn;
                            }
                        }
                    }
            }
        }

        void CheckRoundPair(ToothOutlinePiece.Arc moving, ToothOutlinePiece.Arc stationary, double reach, bool outward)
        {
            if (!(reach > 0))
                return;
            foreach (var turn in OntoCircle(moving.Center, 1, stationary.Center, reach))
            {
                if (!CanImprove(turn))
                    continue;
                var between = ToothOutline.Rotate(moving.Center, turn).OffsetFrom(stationary.Center);
                var distance = double.Hypot(between.X, between.Y);
                if (!(distance > 0))
                    continue;
                var point = stationary.Center.Along(between, (outward ? stationary.Radius : -stationary.Radius) / distance);
                if (IsWithin(stationary, point, within) && IsWithin(moving, ToothOutline.Rotate(point, -turn), within))
                    best = turn;
            }
        }
    }

    private static IEnumerable<double> OntoLine(Point2d point, double sense, Vector2d normal, double level)
    {
        var radius = Length(point);
        return radius > 0 ? TurnsTo(point, sense, Math.Atan2(normal.Y, normal.X), level / radius) : [];
    }

    private static IEnumerable<double> OntoCircle(Point2d point, double sense, Point2d center, double sameCircleRadius)
    {
        var radius = Length(point);
        var centerRadius = Length(center);
        return radius > 0 && centerRadius > 1e-12 * (1 + radius)
            ? TurnsTo(point, sense, Math.Atan2(center.Y, center.X),
                (radius * radius + centerRadius * centerRadius - sameCircleRadius * sameCircleRadius) / (2 * radius * centerRadius))
            : [];
    }

    private static IEnumerable<double> TurnsTo(Point2d point, double sense, double towards, double ratio)
    {
        if (!(Math.Abs(ratio) <= 1 + 1e-12))
            yield break;
        var from = Math.Atan2(point.Y, point.X);
        var half = Math.Acos(Math.Clamp(ratio, -1, 1));
        yield return Wrap(sense * (towards + half - from));
        yield return Wrap(sense * (towards - half - from));

        static double Wrap(double angle)
        {
            var turn = ToothOutline.PositiveModulo(angle, Math.Tau);
            return turn > Math.Tau - 1e-12 ? 0 : turn;
        }
    }

    private static bool TryGetLine(ToothOutlinePiece.Line line, out Vector2d normal, out double level)
    {
        var tangent = line.To.OffsetFrom(line.From);
        var length = double.Hypot(tangent.X, tangent.Y);
        if (!(length > 0))
        {
            normal = default;
            level = 0;
            return false;
        }
        normal = new(tangent.Y / length, -tangent.X / length);
        level = normal.Dot(line.From.OffsetFrom(default));
        return true;
    }

    private static bool IsWithin(ToothOutlinePiece piece, Point2d point, double within)
    {
        if (piece is ToothOutlinePiece.Line line)
        {
            var tangent = line.To.OffsetFrom(line.From);
            var length = double.Hypot(tangent.X, tangent.Y);
            if (!(length > 0))
                return Length(new(point.X - line.From.X, point.Y - line.From.Y)) <= within;
            var offset = point.OffsetFrom(line.From).Dot(tangent) / length;
            return offset >= -within && offset <= length + within;
        }
        if (piece is not ToothOutlinePiece.Arc arc)
            return false;
        var radial = point.OffsetFrom(arc.Center);
        if (!(arc.Radius > within))
            return double.Hypot(radial.X, radial.Y) <= arc.Radius + within;
        var angularSlack = within / arc.Radius;
        var sense = double.IsNegative(arc.Sweep) ? -1 : 1;
        var travel = ToothOutline.PositiveModulo((Math.Atan2(radial.Y, radial.X) - arc.StartAngle) * sense, Math.Tau);
        return travel <= Math.Abs(arc.Sweep) + angularSlack || travel >= Math.Tau - angularSlack;
    }

    private static double Length(Point2d point) => double.Hypot(point.X, point.Y);
}
