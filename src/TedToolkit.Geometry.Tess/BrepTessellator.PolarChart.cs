// Adapts open_pole_to_pole and open_at_pole in SolidCore's solidcore-tess/src/mesher/mod.rs. See NOTICE.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private void OpenRetracedPoles(SurfaceChartPoles poleChart, PeriodicFaceChart periodic, Node[][] loops, ChartSpan?[][] spans,
            Point2d[] ends, List<(Point2d Parameters, double Tolerance)>? candidates, double chordTolerance)
        {
            Func<Point2d, SurfaceParameterAxis, bool>? collapsedAlong = null;
            for (var i = 0; i < loops.Length; i++)
            {
                if (TryOpen(i, SurfaceParameterAxis.U, periodic.UPeriod))
                    continue;
                _ = TryOpen(i, SurfaceParameterAxis.V, periodic.VPeriod);
            }

            bool TryOpen(int loop, SurfaceParameterAxis axis, double period)
            {
                if (period == 0)
                    return false;
                var row = loops[loop];
                var edges = spans[loop];
                var tolerance = 1e-9 * period;
                Span<int> poles = stackalloc int[2];
                var count = 0;
                for (var i = 0; i < row.Length; i++)
                {
                    var previous = (i + row.Length - 1) % row.Length;
                    var following = (i + 1) % row.Length;
                    if (edges[previous] is null || edges[i] is null || _vertices[row[previous].Vertex] != _vertices[row[following].Vertex] ||
                        Math.Abs(row[previous].Uv.X - row[following].Uv.X) > tolerance ||
                        Math.Abs(row[previous].Uv.Y - row[following].Uv.Y) > tolerance)
                        continue;
                    collapsedAlong ??= poleChart.BindReach(chordTolerance, candidates);
                    if (!collapsedAlong(row[i].Uv, axis))
                        continue;
                    if (count == poles.Length)
                        return false;
                    poles[count++] = i;
                }
                if (count != 2 || row[poles[0]].Vertex == row[poles[1]].Vertex)
                    return false;

                // The two runs meet at the poles. Keep both chart copies of each shared pole.
                foreach (var shift in new[] { period, -period })
                {
                    var moved = Array.ConvertAll(row, node => node.Uv);
                    for (var i = 0; i < row.Length; i++)
                        if (i < poles[0] || i > poles[1])
                            moved[i] = WithAlong(moved[i], Along(moved[i], axis) + shift, axis);
                    var opened = new List<Node>(row.Length + 2);
                    var openedSpans = new List<ChartSpan?>(row.Length + 2);
                    for (var i = 0; i < row.Length; i++)
                    {
                        if (i == poles[0] || i == poles[1])
                        {
                            var before = moved[(i + row.Length - 1) % row.Length];
                            var after = moved[(i + 1) % row.Length];
                            opened.Add(row[i] with { Uv = WithAlong(moved[i], Along(before, axis), axis) });
                            openedSpans.Add(null);
                            moved[i] = WithAlong(moved[i], Along(after, axis), axis);
                        }
                        opened.Add(row[i] with { Uv = moved[i] });
                        openedSpans.Add(edges[i]);
                    }
                    var width = opened.Max(node => Along(node.Uv, axis)) - opened.Min(node => Along(node.Uv, axis));
                    if (width > period + tolerance || SignedArea(opened) <= 0)
                        continue;
                    loops[loop] = [.. opened];
                    spans[loop] = [.. openedSpans];
                    ends[loop] = opened[0].Uv;
                    return true;
                }
                return false;
            }
        }

        private static double Along(Point2d p, SurfaceParameterAxis axis) => axis == SurfaceParameterAxis.U ? p.X : p.Y;

        private static Point2d WithAlong(Point2d p, double value, SurfaceParameterAxis axis) =>
            axis == SurfaceParameterAxis.U ? new(value, p.Y) : new(p.X, value);

        private static double SignedArea(IReadOnlyList<Node> loop)
        {
            var origin = loop[0].Uv;
            var twice = 0d;
            for (var i = 2; i < loop.Count; i++)
            {
                var a = loop[i - 1].Uv;
                var b = loop[i].Uv;
                twice += (a.X - origin.X) * (b.Y - origin.Y) - (a.Y - origin.Y) * (b.X - origin.X);
            }
            return .5 * twice;
        }
    }
}
