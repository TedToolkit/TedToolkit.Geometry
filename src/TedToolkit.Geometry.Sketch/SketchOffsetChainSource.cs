// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the directed offset-chain construction in SolidCraft's crates/sketch/src/freeform_offset/trim.rs.

namespace TedToolkit.Geometry.Sketch;

internal sealed class SketchOffsetChainSource
{
    private const int MaximumSourcePieces = 256;
    private const double MinimumSpan = 1e-9;
    private const double Snap = SketchCertifiedOffset.Tolerance / 8;
    internal const double TailTolerance = SketchCertifiedOffset.Tolerance / 4;
    private const double Kink = SketchCertifiedOffset.Tolerance * .8;

    // sketch/src/freeform_offset/trim.rs::Raw::chain remembers the analytic kind
    // across the exact rational spans and any stationary-tail restriction.
    internal readonly record struct Form(bool Line = false, Point2d Center = default, double SignedRadius = 0);

    internal readonly record struct Piece(BSplineCurve? Curve, Point2d Center = default, Vector2d Radial = default, double Sweep = 0)
    {
        public Form Kind { get; init; }
        public bool IsCorner => Curve is null;

        public Point2d At(double t, double distance)
        {
            if (IsCorner)
                return new Line2d(Center, TurnRadial(t)).Evaluate(1);
            var (point, tangent, _) = Jet(t);
            if (!tangent.TryUnitize(out var direction))
                throw new ArithmeticException("The offset source has a stationary tangent.");
            return new Line2d(point, SketchAngles2d.Perpendicular(direction)).Evaluate(distance);
        }

        public Point2d Foot(double t) => IsCorner ? Center : Planar(Curve!.Evaluate(Parameter(t), Side(t)));

        public Vector2d Velocity(double t, double distance)
        {
            if (IsCorner)
                return SketchAngles2d.Perpendicular(TurnRadial(t)) * Sweep;
            var (_, tangent, second) = Jet(t);
            var speed = tangent.Length;
            if (!(speed > 1e-12))
                throw new ArithmeticException("The offset source has a stationary tangent.");
            return tangent * (1 - distance * tangent.Cross(second) / (speed * speed * speed));
        }

        public double Parameter(double t) => t == 1 ? Curve!.DomainEnd :
            Curve!.DomainStart + t * (Curve.DomainEnd - Curve.DomainStart);

        public (Point2d Point, Vector2d Tangent, Vector2d Second) Jet(double t)
        {
            var width = Curve!.DomainEnd - Curve.DomainStart;
            var jet = Curve.EvaluateJet(Parameter(t), Side(t));
            return (Planar(jet.Position), new(jet.FirstDerivative.X * width, jet.FirstDerivative.Y * width),
                new(jet.SecondDerivative.X * width * width, jet.SecondDerivative.Y * width * width));
        }

        private Vector2d TurnRadial(double t)
        {
            var (sin, cos) = Math.SinCos(Sweep * t);
            return Radial * cos + SketchAngles2d.Perpendicular(Radial) * sin;
        }

        private static SplineKnotSide Side(double t) => t == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
    }

    private SketchOffsetChainSource(Piece[] pieces, double distance, bool closed)
    {
        Pieces = pieces;
        Distance = distance;
        Closed = closed;
    }

    public Piece[] Pieces { get; }
    public double Distance { get; }
    public bool Closed { get; }
    public int Span => Pieces.Length;

    public static SketchOffsetChainSource? Build(SketchSolveRequest2d source, ReadOnlySpan<SketchOffsetSource2d> order,
        double distance, CancellationToken cancellationToken)
    {
        var spans = new List<Piece>();
        foreach (var directed in order)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var curve = SketchConstraintSolver.BuildFreeformOffsetSource(source, directed, cancellationToken);
            if (curve is null)
                return null;
            var kind = default(Form);
            if (directed.Curve.Kind == SketchCurveKind2d.Segment)
                kind = new(Line: true);
            else if (directed.Curve.Kind == SketchCurveKind2d.Arc)
            {
                var arc = source.Arcs[directed.Curve.Index];
                var center = source.Points[arc.Center].Position;
                var radius = center.DistanceTo(source.Points[arc.Start].Position);
                kind = new(Center: center, SignedRadius: directed.Forward != arc.IsReversed ? radius : -radius);
            }
            foreach (var span in curve.GetBezierSpans())
            {
                if (span.Degree == 1 && Planar(span.ControlPoints[0]).DistanceTo(Planar(span.ControlPoints[^1])) <= MinimumSpan)
                    continue;
                spans.Add(new(span) { Kind = kind });
                if (spans.Count > MaximumSourcePieces)
                    return null;
            }
        }
        if (spans.Count == 0)
            return null;
        var original = spans.Select(piece => (Start: piece.Foot(0), End: piece.Foot(1))).ToArray();
        var closed = original[0].Start.DistanceTo(original[^1].End) <= Snap;
        for (var index = 0; index < spans.Count; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var resolved = ResolveStationaryEnds(spans[index], cancellationToken);
            if (resolved is null)
                return null;
            spans[index] = resolved.Value with { Kind = spans[index].Kind };
        }

        var chain = new List<Piece>(spans.Count * 2);
        for (var index = 0; index < spans.Count; index++)
        {
            var piece = spans[index];
            chain.Add(piece);
            if (index + 1 == spans.Count && !closed)
                continue;
            var next = (index + 1) % spans.Count;
            if (original[index].End.DistanceTo(original[next].Start) > Snap)
                return null;
            var previous = piece;
            var end = previous.Foot(1);
            foreach (var point in (ReadOnlySpan<Point2d>)[original[index].End, original[next].Start, spans[next].Foot(0)])
            {
                if (end.DistanceTo(point) <= MinimumSpan)
                    continue;
                var bridge = new Piece(new LineSegment3d(Spatial(end), Spatial(point)).ToBSplineCurve());
                if (!AppendCorner(previous, bridge, distance, chain))
                    return null;
                chain.Add(bridge);
                previous = bridge;
                end = point;
            }
            if (!AppendCorner(previous, spans[next], distance, chain))
                return null;
        }
        return new(chain.ToArray(), distance, closed);
    }

    public double Normalize(double parameter)
    {
        if (!Closed)
            return Math.Clamp(parameter, 0, Span);
        var remainder = parameter % Span;
        return remainder < 0 ? remainder + Span : remainder;
    }

    public (int Index, double Local) Locate(double parameter)
    {
        var normalized = Normalize(parameter);
        var index = Math.Min((int)normalized, Span - 1);
        return (index, normalized - index);
    }

    public double Gap(double first, double second)
    {
        var gap = Math.Abs(Normalize(first) - Normalize(second));
        return Closed ? Math.Min(gap, Span - gap) : gap;
    }

    public Point2d At(double parameter)
    {
        var (index, local) = Locate(parameter);
        return Pieces[index].At(local, Distance);
    }

    public Vector2d Velocity(double parameter)
    {
        var (index, local) = Locate(parameter);
        return Pieces[index].Velocity(local, Distance);
    }

    private static bool AppendCorner(Piece previous, Piece next, double distance, List<Piece> chain)
    {
        var (at, first, _) = previous.Jet(1);
        var (_, last, _) = next.Jet(0);
        if (!first.TryUnitize(out var from) || !last.TryUnitize(out var to))
            return false;
        var turn = SketchAngles2d.Between(from, to);
        if (Math.Abs(turn) > Math.PI - 1e-6)
            return false;
        if (2 * Math.Abs(distance) * Math.Sin(Math.Abs(turn) / 2) > Kink)
            chain.Add(new(null, at, SketchAngles2d.Perpendicular(from) * distance, turn));
        return true;
    }

    private static Piece? ResolveStationaryEnds(Piece piece, CancellationToken cancellationToken)
    {
        var controlLength = 0d;
        var controls = piece.Curve!.ControlPoints;
        for (var index = 1; index < controls.Length; index++)
            controlLength += Planar(controls[index]).DistanceTo(Planar(controls[index - 1]));
        if (!(controlLength > MinimumSpan) || !double.IsFinite(controlLength))
            return null;
        var speedFloor = controlLength * 1e-6;
        foreach (var atEnd in (ReadOnlySpan<bool>)[false, true])
        {
            var t = atEnd ? 1d : 0d;
            if (piece.Jet(t).Tangent.Length > speedFloor)
                continue;

            var lo = 0d;
            var hi = .25;
            for (var index = 0; index < 46; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var fraction = index == 0 ? hi : (lo + hi) * .5;
                var cut = atEnd ? 1 - fraction : fraction;
                var parameter = piece.Parameter(cut);
                if (parameter <= piece.Curve!.DomainStart || parameter >= piece.Curve.DomainEnd)
                    break;
                var tail = piece.Curve.Extract(atEnd ? new(parameter, piece.Curve.DomainEnd) : new(piece.Curve.DomainStart, parameter));
                if (TailFitsChord(tail))
                {
                    lo = fraction;
                    if (fraction == .25)
                        break;
                }
                else
                    hi = fraction;
            }
            var keep = atEnd ? 1 - lo : lo;
            if (!(lo > 0) || !(piece.Jet(keep).Tangent.Length > speedFloor))
                return null;
            var split = piece.Parameter(keep);
            piece = new(piece.Curve!.Extract(atEnd ? new(piece.Curve.DomainStart, split) : new(split, piece.Curve.DomainEnd)));
        }
        return piece;
    }

    private static bool TailFitsChord(BSplineCurve curve)
    {
        // Distance to the finite chord is convex. For positive weights the
        // Bézier control distances bound the entire removed tail.
        var controls = curve.ControlPoints;
        var start = Planar(controls[0]);
        var chord = new Line2d(start, Planar(controls[^1]).OffsetFrom(start));
        foreach (var control in controls)
        {
            var point = Planar(control);
            var (parameter, _, _) = chord.ClosestPointTo(point);
            if (chord.Evaluate(Math.Clamp(parameter, 0, 1)).DistanceTo(point) > TailTolerance)
                return false;
        }
        return true;
    }

    internal static Point2d Planar(Point3d point) => new(point.X, point.Y);

    internal static Point3d Spatial(Point2d point) => new(point.X, point.Y, 0);
}
