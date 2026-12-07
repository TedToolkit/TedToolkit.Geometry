// Adapts solidcore-tess/src/mesher/seam.rs at the pinned SolidCore commit. See NOTICE.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private const int MaxSeamCopies = 2048;

    private sealed partial class Plan
    {
        private readonly Dictionary<int, double> _seamCuts = [];

        private bool PreparePeriodicSeam(int face, BSplineSurface surface, PeriodicFaceChart periodic, Point2d[] ends,
            ref Node[][] boundary, ref ChartSpan?[][] spans)
        {
            if (periodic == default)
                return true;
            var winding = new Point2d[boundary.Length];
            for (var i = 0; i < boundary.Length; i++)
                winding[i] = periodic.Winding(boundary[i][0].Uv, boundary[i][^1].Uv, ends[i]);
            var windsU = winding.Any(w => w.X != 0);
            var windsV = winding.Any(w => w.Y != 0);
            if (!windsU && !windsV)
            {
                AlignHoleCopies(boundary, periodic);
                return true;
            }
            if (windsU && windsV)
                throw Unsupported(face, "the boundary winds in both surface directions");
            var period = windsU ? periodic.UPeriod : periodic.VPeriod;
            // Rotate the V case so the winding coordinate comes first without changing loop orientation.
            Point2d Chart(Point2d uv) => windsU ? uv : new(uv.Y, -uv.X);
            Point2d Parameters(Point2d chart) => windsU ? chart : new(-chart.Y, chart.X);
            double Axis(Point2d uv) => windsU ? uv.X : uv.Y;

            if (!_seamCuts.TryGetValue(face, out var left))
            {
                // Retain the cut while incident faces are rebuilt with the added samples.
                left = PeriodicBoundaryCut.CutPosition(boundary.SelectMany(r => r).Select(p => Axis(p.Uv)), period);
                _seamCuts.Add(face, left);
            }
            var cut = new PeriodicBoundaryCut(left, period);
            var loops = new CutSite[boundary.Length][];
            var turns = new double[boundary.Length];
            var splitNeeded = false;
            for (var i = 0; i < boundary.Length; i++)
            {
                var row = boundary[i];
                var uses = spans[i];
                var turn = turns[i] = Axis(winding[i]);
                if (Math.Abs(turn) > period)
                    throw Unsupported(face, "a boundary loop winds more than once around the surface");
                loops[i] = new CutSite[row.Length];
                for (var j = 0; j < row.Length; j++)
                {
                    var a = Chart(row[j].Uv);
                    var b = j + 1 < row.Length ? Chart(row[j + 1].Uv) : new(Chart(row[0].Uv).X + turn, Chart(row[0].Uv).Y);
                    loops[i][j] = new(a, row[j], uses[j]);
                    var lo = Math.Min(a.X, b.X);
                    var hi = Math.Max(a.X, b.X);
                    if ((hi - lo) / period > MaxSeamCopies)
                        throw Unsupported(face, "a trim span crosses too many periodic copies");
                    var first = Math.Floor((lo - left + cut.Epsilon) / period) + 1;
                    for (var copy = 0; copy <= MaxSeamCopies; copy++)
                    {
                        var at = left + (first + copy) * period;
                        if (!(at < hi - cut.Epsilon))
                            break;
                        if (uses[j] is not { } span || !RequestSeamSplit(span, a.X, at, Axis, cut.Epsilon))
                            throw Unsupported(face, "a seam crossing cannot be placed on its shared edge");
                        splitNeeded = true;
                    }
                }
            }
            if (splitNeeded)
            {
                _requiredBoundary ??= (face, "the shared edge samples do not resolve the periodic seam");
                return false;
            }

            var result = cut.Close(loops, turns, (bottom, top) => SampleSeam(surface, periodic, face, left, bottom, top, Parameters))
                ?? throw Unsupported(face, "the periodic cut does not bound matching sides of the face");
            boundary = Array.ConvertAll(result, loop => Array.ConvertAll(loop, site => site.Node with { Uv = Parameters(site.Uv) }));
            spans = Array.ConvertAll(result, loop => Array.ConvertAll(loop, site => site.Span));
            return true;
        }

        private static void AlignHoleCopies(Node[][] loops, PeriodicFaceChart periodic)
        {
            if (loops.Length < 2)
                return;

            // A closed chart has one outer copy. Use the same branch for the other contours.
            var outer = loops.MaxBy(loop => Math.Abs(SignedArea(loop)))!;
            var center = Middle(outer);
            foreach (var loop in loops)
            {
                if (loop == outer)
                    continue;
                var midpoint = Middle(loop);
                var u = PeriodicFaceChart.NearestCopy(midpoint.X, center.X, periodic.UPeriod) - midpoint.X;
                var v = PeriodicFaceChart.NearestCopy(midpoint.Y, center.Y, periodic.VPeriod) - midpoint.Y;
                if (u == 0 && v == 0)
                    continue;
                for (var i = 0; i < loop.Length; i++)
                {
                    var node = loop[i];
                    loop[i] = node with { Uv = new(node.Uv.X + u, node.Uv.Y + v) };
                }
            }

            static Point2d Middle(Node[] loop) => new(
                double.Lerp(loop.Min(n => n.Uv.X), loop.Max(n => n.Uv.X), .5),
                double.Lerp(loop.Min(n => n.Uv.Y), loop.Max(n => n.Uv.Y), .5));
        }

        private bool RequestSeamSplit(ChartSpan span, double chartStart, double target, Func<Point2d, double> axis, double epsilon)
        {
            var fractions = _edges[span.Edge.Edge].Fractions!;
            var low = fractions[span.Edge.Start];
            var high = fractions[span.Edge.Start + 1];
            var trim = span.Trim with { IsReversed = false };
            double At(double fraction) => axis(body.EvaluateParameterTrim(trim, fraction));
            var a = At(low);
            var b = At(high);
            // Remove the whole-period chart shift before solving in the authored trim.
            var desired = target - chartStart + (span.IsReversed ? b : a);
            if (!(Math.Min(a, b) < desired && desired < Math.Max(a, b)))
                return false;
            var rising = b > a;
            var left = low;
            var right = high;
            for (var i = 0; i < 64; i++)
            {
                var mid = double.Lerp(left, right, .5);
                if (mid <= left || mid >= right)
                    break;
                var value = At(mid);
                if (Math.Abs(value - desired) <= epsilon * .125)
                {
                    _requiredBoundarySplits.Add(new(span.Edge, (mid - low) / (high - low)));
                    return true;
                }
                if ((value < desired) == rising)
                    left = mid;
                else
                    right = mid;
            }
            return false;
        }

        private CutSite[] SampleSeam(BSplineSurface surface, PeriodicFaceChart periodic, int face, double x, double bottom,
            double top, Func<Point2d, Point2d> parameters)
        {
            var domain = surface.ActiveSurfaceBounds;
            var settings = options!;
            var baseline = _sizes?.Faces[face].MaximumLength ?? settings.MaximumEdgeLength ?? double.PositiveInfinity;
            var parametersOnCut = PeriodicSeamSampling.Interior(bottom, top, Fine);
            return Array.ConvertAll(parametersOnCut, y => new CutSite(new(x, y), new(default, Add(At(y).Point)), null));

            (Point3d Point, Vector3d U, Vector3d V) At(double y)
            {
                var uv = periodic.Wrap(parameters(new(x, y)), domain);
                return surface.EvaluateWithDerivatives(domain.U.Clamp(uv.X), domain.V.Clamp(uv.Y));
            }

            bool Fine(double a, double mid, double b)
            {
                var (start, su, sv) = At(a);
                var (stop, tu, tv) = At(b);
                var chordMid = start.Midpoint(stop);
                var sag = At(mid).Point.OffsetFrom(chordMid).Length;
                var maximum = SurfaceMeshSizing.Local(baseline, settings.MaximumEdgeLengthAt, chordMid);
                if (start.OffsetFrom(stop).Length > maximum * (1 + 1e-9) || sag > settings.ChordTolerance)
                    return false;
                return settings.FacetAngleRadians is not { } angle || sag <= settings.ChordTolerance * .001 ||
                    ReadNormal(a, b, su, sv) is not { } n || ReadNormal(b, a, tu, tv) is not { } m ||
                    Math.Acos(Math.Clamp(n.Dot(m), -1, 1)) <= angle;
            }

            Vector3d? ReadNormal(double endpoint, double opposite, Vector3d du, Vector3d dv)
            {
                if (RawNormal(du, dv) is { } normal)
                    return normal;

                // The native seam sampler retries an unresolved endpoint normal just inside the span.
                try
                {
                    var (_, u, v) = At(endpoint + 1e-4 * (opposite - endpoint));
                    return RawNormal(u, v);
                }
                catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
                {
                    return null;
                }
            }

            static Vector3d? RawNormal(Vector3d du, Vector3d dv)
            {
                var cross = du.Cross(dv);
                var length = Math.Sqrt(cross.LengthSquared);
                return length > 1e-9 && double.IsFinite(length) ? cross.Divide(length) : null;
            }
        }
    }

    private readonly record struct CutSite(Point2d Uv, Node Node, ChartSpan? Span);

    private sealed class PeriodicBoundaryCut(double left, double period)
    {
        private readonly double _right = left + period;
        internal double Epsilon { get; } = period * 1e-11;

        internal static double CutPosition(IEnumerable<double> coordinates, double period)
        {
            var sorted = coordinates.Select(x => Mod(x, period)).Order().ToArray();
            var best = 0d;
            var cut = 0d;
            for (var i = 0; i < sorted.Length; i++)
            {
                var next = i + 1 == sorted.Length ? sorted[0] + period : sorted[i + 1];
                if (next - sorted[i] <= best)
                    continue;
                best = next - sorted[i];
                cut = double.Lerp(sorted[i], next, .5);
            }
            return cut;

            static double Mod(double value, double modulus)
            {
                var rem = value % modulus;
                return rem < 0 ? rem + modulus : rem;
            }
        }

        internal CutSite[][]? Close(CutSite[][] loops, double[] turns, Func<double, double, CutSite[]> seamSamples)
        {
            var closed = new List<CutSite[]>();
            var pieces = new List<CutSite[]>();
            for (var i = 0; i < loops.Length; i++)
            {
                var row = loops[i];
                var anchor = Math.Floor((row[0].Uv.X - left) / period) * period;
                var lo = row.Min(s => s.Uv.X) - anchor;
                var hi = row.Max(s => s.Uv.X) - anchor;
                var from = Math.Floor((left - hi) / period) - 1;
                var to = Math.Ceiling((_right - lo) / period) + 1;
                if (!(to - from <= MaxSeamCopies))
                    return null;
                if (turns[i] == 0)
                {
                    for (var k = from; k <= to; k++)
                    {
                        var copy = Array.ConvertAll(row, site => Translate(site, k * period - anchor));
                        var outside = Array.FindIndex(copy, site => !Inside(site.Uv.X));
                        if (outside < 0)
                            closed.Add(copy);
                        else if (!Clip(Enumerable.Range(0, copy.Length + 1).Select(j => copy[(outside + j) % copy.Length]), pieces))
                            return null;
                    }
                }
                else
                {
                    var copies = Enumerable.Range(0, (int)(to - from) + 1).Select(k => turns[i] > 0 ? from + k : to - k);
                    if (!Clip(copies.SelectMany(k => row.Select(site => Translate(site, k * period - anchor))), pieces))
                        return null;
                }
            }

            var atLeft = new List<Crossing>();
            var atRight = new List<Crossing>();
            for (var i = 0; i < pieces.Count; i++)
            {
                var piece = pieces[i];
                var entry = piece[0].Uv;
                var exit = piece[^1].Uv;
                if ((entry.X != left && entry.X != _right) || (exit.X != left && exit.X != _right))
                    return null;
                (entry.X == left ? atLeft : atRight).Add(new(i, true, entry.Y));
                (exit.X == left ? atLeft : atRight).Add(new(i, false, exit.Y));
            }
            var low = atLeft.OrderBy(c => c.Y).ToArray();
            var high = atRight.OrderBy(c => c.Y).ToArray();
            if (low.Length != high.Length || low.Length % 2 != 0)
                return null;
            for (var i = 0; i < low.Length; i++)
            {
                var a = Source(low[i]);
                var b = Source(high[i]);
                if (low[i].Entering == high[i].Entering || a.Node.Vertex != b.Node.Vertex ||
                    Math.Abs(low[i].Y - high[i].Y) > 1e-7 * Math.Max(1, Math.Abs(low[i].Y)))
                    return null;
                pieces[high[i].Piece][high[i].Entering ? 0 : ^1] = b with { Uv = new(_right, a.Uv.Y) };
            }

            var next = new Link?[pieces.Count];
            for (var i = 0; i < low.Length; i += 2)
            {
                if (!low[i].Entering || low[i + 1].Entering || !(low[i].Y < low[i + 1].Y))
                    return null;
                var inner = seamSamples(low[i].Y, low[i + 1].Y);
                // The two links traverse one physical seam in opposite directions.
                if (next[low[i + 1].Piece] is not null || next[high[i].Piece] is not null)
                    return null;
                next[low[i + 1].Piece] = new(low[i].Piece, inner.Reverse().ToArray());
                next[high[i].Piece] = new(high[i + 1].Piece, Array.ConvertAll(inner, s => s with { Uv = new(_right, s.Uv.Y) }));
            }
            var used = new bool[pieces.Count];
            for (var i = 0; i < pieces.Count; i++)
            {
                if (used[i])
                    continue;
                var polygon = new List<CutSite>();
                var step = i;
                while (!used[step])
                {
                    used[step] = true;
                    if (next[step] is not { } link)
                        return null;
                    polygon.AddRange(pieces[step]);
                    polygon.AddRange(link.Sites);
                    step = link.NextPiece;
                }
                if (step != i || polygon.Count < 3)
                    return null;
                closed.Add([.. polygon]);
            }
            return closed.Count != 0 && closed.Sum(Area) > 0 ? [.. closed] : null;

            CutSite Source(Crossing crossing) => pieces[crossing.Piece][crossing.Entering ? 0 : ^1];
        }

        private bool Clip(IEnumerable<CutSite> path, List<CutSite[]> pieces)
        {
            using var iter = path.GetEnumerator();
            if (!iter.MoveNext())
                return false;
            var a = iter.Current;
            List<CutSite>? piece = null;
            while (iter.MoveNext())
            {
                var b = iter.Current;
                if (Inside(a.Uv.X) && Inside(b.Uv.X))
                {
                    piece ??= [a];
                    piece.Add(b);
                }
                else if (piece is not null)
                {
                    piece[^1] = piece[^1] with { Span = null };
                    pieces.Add([.. piece]);
                    piece = null;
                }
                a = b;
            }
            return piece is null;
        }

        private bool Inside(double x) => x >= left && x <= _right;

        private CutSite Translate(CutSite site, double shift)
        {
            var x = site.Uv.X + shift;
            if (Math.Abs(x - left) <= Epsilon)
                x = left;
            else if (Math.Abs(x - _right) <= Epsilon)
                x = _right;
            return site with { Uv = new(x, site.Uv.Y) };
        }

        private static double Area(CutSite[] loop)
        {
            var start = loop[0].Uv;
            var twice = 0d;
            for (var i = 2; i < loop.Length; i++)
            {
                var a = loop[i - 1].Uv;
                var b = loop[i].Uv;
                twice += (a.X - start.X) * (b.Y - start.Y) - (a.Y - start.Y) * (b.X - start.X);
            }
            return twice;
        }

        private readonly record struct Crossing(int Piece, bool Entering, double Y);
        private sealed record Link(int NextPiece, CutSite[] Sites);
    }
}
