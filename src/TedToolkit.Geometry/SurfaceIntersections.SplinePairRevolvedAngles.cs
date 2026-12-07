namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private const double RevolutionAngleRoundoff = 8 * AngularRoundoff;

        private static AngularPiece[]? ReadAngularPieces(BSplineCurve curve, ParameterInterval active, AngularFrame frame)
        {
            var result = new List<AngularPiece>();
            foreach (var span in SplitAtKnots(curve.Knots, active))
                if (!Read(curve.Extract(span), 0))
                    return null;
            return result.ToArray();

            bool Read(BSplineCurve piece, int depth)
            {
                var start = piece.ControlPoints[0].OffsetFrom(default);
                var end = piece.ControlPoints[^1].OffsetFrom(default);
                var sweep = Math.Atan2(frame.Axis.Dot(start.Cross(end)), start.Dot(end));
                if (start.Add(end).TryNormalizeDirection(out var middle) && Math.Abs(sweep) > RevolutionAngleRoundoff)
                {
                    var tangent = frame.Axis.Cross(middle);
                    var increasing = sweep > 0;
                    var prior = start.Dot(tangent);
                    var monotone = true;
                    foreach (var p in piece.ControlPoints)
                    {
                        var radial = p.OffsetFrom(default);
                        var t = radial.Dot(tangent);
                        if (radial.Dot(middle) <= 0 ||
                            (increasing ? t - prior : prior - t) < -RevolutionAngleRoundoff)
                        {
                            monotone = false;
                            break;
                        }
                        prior = t;
                    }
                    if (monotone)
                    {
                        var angle = NormalizeSectionAngle(Math.Atan2(start.Dot(frame.Y), start.Dot(frame.X)));
                        result.Add(new(piece, frame, tangent, angle, angle + sweep));
                        return true;
                    }
                }

                var interval = new ParameterInterval(piece.DomainStart, piece.DomainEnd);
                if (depth == 12 || !(interval.Min < interval.Midpoint && interval.Midpoint < interval.Max))
                    return false;
                var (left, right) = piece.Split(interval.Midpoint);
                return Read(left, depth + 1) && Read(right, depth + 1);
            }
        }

        private static AngularIntersection ReadAngularIntersection(AngularPiece[] first, AngularPiece[] second)
        {
            var spans = new List<AngularMatch>();
            var points = new List<(Point2d Site, double Angle)>();
            foreach (var a in first)
            foreach (var b in second)
            {
                for (var turn = -1; turn <= 1; turn++)
                {
                    var shift = turn * Math.Tau;
                    var from = Math.Max(a.Angles.Min, b.Angles.Min + shift);
                    var to = Math.Min(a.Angles.Max, b.Angles.Max + shift);
                    if (to - from > RevolutionAngleRoundoff)
                    {
                        var match = new AngularMatch(a, b, shift, new(from, to));
                        spans.Add(match);
                    }
                    else if (from - to <= RevolutionAngleRoundoff)
                    {
                        var angle = from + (to - from) / 2;
                        var point = new Point2d(a.Invert(angle), b.Invert(angle - shift));
                        if (!points.Any(old => Math.Abs(Math.IEEERemainder(old.Angle - angle, Math.Tau)) <= RevolutionAngleRoundoff))
                            points.Add((point, angle));
                    }
                }
            }

            var ordered = spans.OrderBy(span => span.Start.X).ThenBy(span => span.Start.Y).ToArray();
            var claimed = new bool[ordered.Length];
            var runs = new List<AngularRun>();
            for (var i = 0; i < ordered.Length; i++)
            {
                if (claimed[i])
                    continue;
                var run = new List<AngularMatch>();
                for (var j = i; j >= 0;)
                {
                    claimed[j] = true;
                    var part = ordered[j];
                    run.Add(part);
                    var next = -1;
                    for (var k = j + 1; k < ordered.Length; k++)
                    {
                        if (ordered[k].Start.X > part.End.X + RevolutionAngleRoundoff)
                            break;
                        if (!claimed[k] && SameAngularSite(ordered[k].Start, part.End))
                        {
                            next = k;
                            break;
                        }
                    }
                    j = next;
                }
                runs.Add(new(run.ToArray()));
            }
            return new(runs.ToArray(), points.Where(point => !spans.Any(span => Covers(span.Angles, point.Angle)))
                .Select(point => point.Site).ToArray());

            static bool Covers(ParameterInterval span, double angle) =>
                span.Contains(angle, RevolutionAngleRoundoff) ||
                span.Contains(angle - Math.Tau, RevolutionAngleRoundoff) ||
                span.Contains(angle + Math.Tau, RevolutionAngleRoundoff);
        }

        private static bool SameAngularSite(Point2d a, Point2d b) =>
            Math.Abs(a.X - b.X) <= RevolutionAngleRoundoff && Math.Abs(a.Y - b.Y) <= RevolutionAngleRoundoff;

        private readonly record struct AngularFrame(Vector3d Axis, Vector3d X, Vector3d Y)
        {
            internal Vector3d At(double angle)
            {
                var (sine, cosine) = Math.SinCos(angle);
                return X.Scale(cosine).Add(Y.Scale(sine));
            }
        }

        private readonly record struct AngularPiece(BSplineCurve Curve, AngularFrame Frame, Vector3d Tangent,
            double Start, double End)
        {
            internal ParameterInterval Angles => new(Start, End);

            internal double Invert(double angle)
            {
                var increasing = Start < End;
                if (increasing ? angle <= Start + RevolutionAngleRoundoff : angle >= Start - RevolutionAngleRoundoff)
                    return Curve.DomainStart;
                if (increasing ? angle >= End - RevolutionAngleRoundoff : angle <= End + RevolutionAngleRoundoff)
                    return Curve.DomainEnd;
                var target = Frame.At(angle).Dot(Tangent);
                var low = Curve.DomainStart;
                var high = Curve.DomainEnd;
                for (var n = 0; n < 56; n++)
                {
                    var mid = low + (high - low) / 2;
                    if (!(low < mid && mid < high))
                        break;
                    var value = Curve.Evaluate(mid).OffsetFrom(default).Dot(Tangent);
                    if (value == target)
                        return mid;
                    if (increasing == (value < target))
                        low = mid;
                    else
                        high = mid;
                }
                return low + (high - low) / 2;
            }
        }

        private readonly record struct AngularMatch
        {
            internal AngularMatch(AngularPiece first, AngularPiece second, double phaseShift, ParameterInterval angles)
            {
                First = first;
                Second = second;
                PhaseShift = phaseShift;
                Angles = angles;
                Start = Read(0);
                End = Read(1);
            }

            private AngularPiece First { get; }
            private AngularPiece Second { get; }
            private double PhaseShift { get; }
            internal ParameterInterval Angles { get; }
            internal Point2d Start { get; }
            internal Point2d End { get; }

            internal Point2d Read(double fraction)
            {
                var angle = Angles.Evaluate(First.Start < First.End ? fraction : 1 - fraction);
                return new(First.Invert(angle), Second.Invert(angle - PhaseShift));
            }
        }

        private sealed record AngularRun(AngularMatch[] Spans)
        {
            internal Point2d Start => Spans[0].Start;
            internal Point2d End => Spans[^1].End;
        }

        private sealed record AngularIntersection(AngularRun[] Runs, Point2d[] Points);
    }
}
