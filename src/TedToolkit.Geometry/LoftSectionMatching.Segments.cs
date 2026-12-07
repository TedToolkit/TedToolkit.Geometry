// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the length, nearest-point, tangent, and cut routines in solidcore/src/sweep/loft_sections.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class LoftSectionMatching
{
    private sealed class LoftMeasuredSegment
    {
        private const int ChordCount = 8;
        private readonly BSplineCurve? _spline;
        private readonly Point2d[]? _chords;

        internal LoftMeasuredSegment(PlanarProfileSegment geometry, double length, bool cacheChords = true)
        {
            Geometry = geometry;
            Length = length;
            if (geometry is ProfileLine or ProfileArc)
                return;
            _spline = (BSplineCurve)PlanarProfilePlacement.Lift(geometry, Frame3d.Identity).Curve;
            if (cacheChords)
            {
                _chords = new Point2d[ChordCount + 1];
                for (var i = 0; i < _chords.Length; i++)
                    _chords[i] = Sample((double)i / ChordCount).Point;
            }
        }

        internal PlanarProfileSegment Geometry { get; }
        internal double Length { get; }

        internal (Point2d Point, Vector2d Derivative) Sample(double parameter)
        {
            if (Geometry is ProfileLine line)
            {
                var chord = line.End.OffsetFrom(line.Start);
                return (line.Start.Along(chord, parameter), chord);
            }
            if (Geometry is ProfileArc arc)
            {
                var (sin, cos) = Math.SinCos(arc.StartAngleRadians + arc.SweepRadians * parameter);
                return (arc.Center.Along(new(cos, sin), arc.Radius), new Vector2d(-sin, cos) * (arc.Radius * arc.SweepRadians));
            }
            var (point, derivative) = _spline!.EvaluateWithDerivative(parameter);
            return (new(point.X, point.Y), Vector2d.FromXY(derivative));
        }

        internal Vector2d Tangent(bool atEnd)
        {
            if (UnitLoftVector(Sample(atEnd ? 1 : 0).Derivative) is { } tangent)
                return tangent;
            if (_spline is { } curve)
            {
                var controls = curve.ControlPoints;
                var end = atEnd ? controls[^1] : controls[0];
                for (var i = 1; i < controls.Length; i++)
                {
                    var adjacent = atEnd ? controls[^(i + 1)] : controls[i];
                    var chord = atEnd ? end.OffsetFrom(adjacent) : adjacent.OffsetFrom(end);
                    if (UnitLoftVector(Vector2d.FromXY(chord)) is { } limiting)
                        return limiting;
                }
            }
            return UnitLoftVector(Geometry.End.OffsetFrom(Geometry.Start)) ?? new Vector2d(1, 0);
        }

        internal double Nearest(Point2d p)
        {
            if (Geometry is ProfileLine line)
                return Fraction(line.Start, line.End);
            if (Geometry is ProfileArc arc)
            {
                var width = Math.Abs(arc.SweepRadians);
                var q = p.OffsetFrom(arc.Center);
                if (!(width > 0) || q.LengthSquared == 0)
                    return .5;
                var along = PositiveTurn((Math.Atan2(q.Y, q.X) - arc.StartAngleRadians) * Math.Sign(arc.SweepRadians));
                return along <= width ? along / width : Math.Tau - along < along - width ? 0 : 1;
            }
            var chords = _chords!;
            var best = double.PositiveInfinity;
            var parameter = 0d;
            for (var k = 0; k < ChordCount; k++)
            {
                var a = chords[k];
                var b = chords[k + 1];
                var fraction = Fraction(a, b);
                var gap = p.DistanceTo(a.Along(b.OffsetFrom(a), fraction));
                if (gap < best)
                    (best, parameter) = (gap, (k + fraction) / ChordCount);
            }
            return parameter;

            double Fraction(Point2d a, Point2d b)
            {
                var chord = b.OffsetFrom(a);
                var share = chord.Dot(p.OffsetFrom(a)) / chord.LengthSquared;
                return double.IsFinite(share) ? Math.Clamp(share, 0, 1) : 0;
            }
        }

        internal double LengthTo(double parameter) => _spline is null ? Length * parameter :
            IntegrateLoftSegment(Geometry, default, _spline, parameter).Length;

        internal double ParameterAtLength(double distance)
        {
            if (!(Length > 0))
                return .5;
            var share = distance / Length;
            if (_spline is null || !(share > 0 && share < 1))
                return share;
            var lo = 0d;
            var hi = 1d;
            var t = share;
            for (var i = 0; i < 100; i++)
            {
                var error = LengthTo(t) - distance;
                if (!double.IsFinite(error))
                    return share;
                if (Math.Abs(error) <= 1e-12 * Length)
                    return t;
                if (error > 0)
                    hi = t;
                else
                    lo = t;
                var speed = Sample(t).Derivative.Length;
                var candidate = speed > 0 ? t - error / speed : double.NaN;
                var next = candidate > lo && candidate < hi ? candidate : (lo + hi) / 2;
                if (next == t)
                    break;
                t = next;
            }
            return t;
        }

        internal PlanarProfileSegment Extract(double first, double last)
        {
            if (Geometry is ProfileLine)
                return new ProfileLine(Geometry.Evaluate(first), Geometry.Evaluate(last));
            if (Geometry is ProfileArc arc)
                return arc with { StartAngleRadians = arc.StartAngleRadians + first * arc.SweepRadians,
                    SweepRadians = (last - first) * arc.SweepRadians };
            // Extract from the authored Bézier each time. Renormalizing the end weights
            // of a conic subspan changes its parameter and would move a later cut.
            var slice = _spline!.Extract(new(first, last));
            var controls = ImmutableArray.CreateBuilder<Point2d>(slice.ControlPoints.Length);
            foreach (var p in slice.ControlPoints)
                controls.Add(new(p.X, p.Y));
            if (Geometry is ProfileConic)
            {
                var weights = slice.Weights;
                var middle = weights.IsEmpty ? 1 : weights[1] / (Math.Sqrt(weights[0]) * Math.Sqrt(weights[2]));
                return new ProfileConic(controls[0], controls[1], controls[2], middle);
            }
            return new ProfileBezier(controls.MoveToImmutable());
        }
    }
}
