// Adapts SolidCore's lattice_scanned, scan and Clearance in solidcore-tess/src/mesher/cdt.rs. See NOTICE.

namespace TedToolkit.Geometry.Tess;

internal static class InteriorLattice
{
    private const int MaximumCandidates = 200_000;
    private const int MaximumCellsPerSegment = 4096;
    private const double Clearance = .5;
    private static readonly double RowHeight = Math.Sqrt(3) * .5;

    // A lattice outside the bounded scan is unknown, so a caller may still try the more general grid layouts.
    internal static bool HasRoom(List<Point2d> sites, int[][] rings, double step)
    {
        if (!(step > 0 && double.IsFinite(step)) || sites.Count == 0 || sites.Any(p => !p.IsFinite))
            return true;
        var width = (sites.Max(p => p.X) - sites.Min(p => p.X)) / step;
        var height = (sites.Max(p => p.Y) - sites.Min(p => p.Y)) / step;
        var rows = Math.Ceiling(height / RowHeight);
        var columns = Math.Ceiling(width);
        return !(rows > 0 && columns > 0 && rows * columns <= MaximumCandidates) || Scan(sites, rings, step).Any();
    }

    internal static IEnumerable<Point2d> Scan(List<Point2d> sites, int[][] rings, double step)
    {
        if (!double.IsFinite(step) || step <= 0 || sites.Count == 0)
            yield break;

        var origin = new Point2d(sites.Min(p => p.X), sites.Min(p => p.Y));
        var extent = Normalize(new(sites.Max(p => p.X), sites.Max(p => p.Y)));
        var rows = Math.Ceiling(extent.Y / RowHeight);
        var columns = Math.Ceiling(extent.X);
        if (!(rows > 1 && columns > 0 && rows * columns <= MaximumCandidates))
            yield break;

        // Normalize the chart so the lattice side and clearance have the same units on both axes.
        var unitSites = sites.Select(Normalize).ToArray();
        var segments = new List<Segment>();
        var cells = new Dictionary<(int X, int Y), List<Segment>>();
        var longSegments = new List<Segment>();
        foreach (var ring in rings)
            for (var i = 0; i < ring.Length; i++)
            {
                var a = unitSites[ring[i]];
                var b = unitSites[ring[(i + 1) % ring.Length]];
                var segment = a.Y <= b.Y ? new Segment(a, b) : new Segment(b, a);
                if (a.Y != b.Y)
                    segments.Add(segment);

                var (x0, x1) = (Cell(Math.Min(a.X, b.X)), Cell(Math.Max(a.X, b.X)));
                var (y0, y1) = (Cell(segment.Low.Y), Cell(segment.High.Y));
                if ((long)(x1 - x0 + 1) * (y1 - y0 + 1) > MaximumCellsPerSegment)
                {
                    longSegments.Add(segment);
                    continue;
                }
                for (var x = x0; x <= x1; x++)
                    for (var y = y0; y <= y1; y++)
                    {
                        if (!cells.TryGetValue((x, y), out var bucket))
                            cells.Add((x, y), bucket = []);
                        bucket.Add(segment);
                    }
            }

        segments.Sort((a, b) => a.Low.Y.CompareTo(b.Low.Y));
        var active = new List<Segment>();
        var crossings = new List<double>();
        var next = 0;
        var previousY = 0d;
        for (var row = 1; row < (int)rows; row++)
        {
            var metricY = Math.FusedMultiplyAdd(row * RowHeight, step, origin.Y);
            var y = (metricY - origin.Y) / step;
            if (y <= previousY || y >= extent.Y)
                continue;
            previousY = y;

            // The upper endpoint is excluded so a vertex shared by two segments counts correctly.
            active.RemoveAll(segment => segment.High.Y <= y);
            while (next < segments.Count && segments[next].Low.Y <= y)
            {
                var segment = segments[next++];
                if (segment.High.Y > y)
                    active.Add(segment);
            }
            crossings.Clear();
            foreach (var segment in active)
                crossings.Add(segment.XAt(y));
            crossings.Sort();

            var shift = (row & 1) == 0 ? 0 : .5;
            var crossing = 0;
            var previousX = 0d;
            for (var column = 0; column < (int)columns; column++)
            {
                var metricX = Math.FusedMultiplyAdd(column + shift, step, origin.X);
                var x = (metricX - origin.X) / step;
                if (x <= previousX || x >= extent.X)
                    continue;
                previousX = x;
                while (crossing < crossings.Count && crossings[crossing] < x)
                    crossing++;
                if ((crossing & 1) == 0 || NearBoundary(new(x, y)))
                    continue;
                yield return new(metricX, metricY);
            }
        }

        Point2d Normalize(Point2d p) => new((p.X - origin.X) / step, (p.Y - origin.Y) / step);

        bool NearBoundary(Point2d point)
        {
            foreach (var segment in longSegments)
                if (segment.IsNear(point))
                    return true;
            var (cx, cy) = (Cell(point.X), Cell(point.Y));
            for (var x = cx - 1; x <= cx + 1; x++)
                for (var y = cy - 1; y <= cy + 1; y++)
                    if (cells.TryGetValue((x, y), out var bucket))
                        foreach (var segment in bucket)
                            if (segment.IsNear(point))
                                return true;
            return false;
        }
    }

    private static int Cell(double coordinate) => (int)Math.Floor(coordinate / Clearance);

    private readonly record struct Segment(Point2d Low, Point2d High)
    {
        internal double XAt(double y) => double.Lerp(Low.X, High.X, (y - Low.Y) / (High.Y - Low.Y));

        internal bool IsNear(Point2d point)
        {
            var dx = High.X - Low.X;
            var dy = High.Y - Low.Y;
            var px = point.X - Low.X;
            var py = point.Y - Low.Y;
            var lengthSquared = dx * dx + dy * dy;
            var t = lengthSquared > 0 ? Math.Clamp((px * dx + py * dy) / lengthSquared, 0, 1) : 0;
            var x = px - t * dx;
            var y = py - t * dy;
            return x * x + y * y < Clearance * Clearance;
        }
    }
}
