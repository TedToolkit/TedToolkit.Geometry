// Adapts SolidCore's solidcore-tess/src/mesher/tangle.rs. See NOTICE.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

internal static class BoundaryChordIntersections
{
    private const double Straddle = 1e-10;
    private const double Touch = 1e-7;

    internal static IEnumerable<Event> Find(IReadOnlyList<Chord> boundary, IReadOnlyList<Coordinate3> positions,
        double uPeriod = 0, double vPeriod = 0, Func<Point2d, bool>? atPole = null, bool unwrapEnds = false)
    {
        var copies = new List<(int Index, Chord Chord)>(boundary.Count);
        for (var i = 0; i < boundary.Count; i++)
        {
            var chord = boundary[i];
            if (!chord.A.IsFinite || !chord.B.IsFinite)
                continue;
            if (unwrapEnds)
                chord = chord with { B = new(PeriodicFaceChart.NearestCopy(chord.B.X, chord.A.X, uPeriod),
                    PeriodicFaceChart.NearestCopy(chord.B.Y, chord.A.Y, vPeriod)) };
            if (chord.A == chord.B)
                continue;
            // Keep the length of chords which already belong to a prepared chart.
            var uBase = uPeriod > 0 ? Math.Floor(chord.MinX / uPeriod) * uPeriod : 0;
            var vBase = vPeriod > 0 ? Math.Floor(chord.MinY / vPeriod) * vPeriod : 0;
            copies.Add((i, chord.Translate(-uBase, -vBase)));
        }
        CopyAlong(uPeriod, 0);
        CopyAlong(0, vPeriod);
        copies.Sort(static (a, b) => a.Chord.MinX.CompareTo(b.Chord.MinX));

        var events = new Dictionary<(int At, int Other, int? End), double>();
        Dictionary<Point2d, bool>? poles = atPole is null ? null : [];
        for (var i = 0; i < copies.Count; i++)
        {
            var (first, x) = copies[i];
            for (var j = i + 1; j < copies.Count; j++)
            {
                var (second, y) = copies[j];
                if (y.MinX > x.MaxX)
                    break;
                if (first == second || y.MinY > x.MaxY || x.MinY > y.MaxY || Meet(x, y))
                    continue;
                var r = Offset(x.A, x.B, 1);
                var s = Offset(y.A, y.B, 1);
                var rLength = double.Hypot(r.X, r.Y);
                var sLength = double.Hypot(s.X, s.Y);
                if (!(rLength > 0 && double.IsFinite(rLength) && sLength > 0 && double.IsFinite(sLength)))
                    continue;
                var rx = new Vector2d(r.X / rLength, r.Y / rLength);
                var sy = new Vector2d(s.X / sLength, s.Y / sLength);
                var q = Offset(x.A, y.A, sLength);
                if (Straddles(Cross(rx, q), Cross(rx, Offset(x.A, y.B, sLength))) &&
                    Straddles(Cross(sy, Offset(y.A, x.A, rLength)), Cross(sy, Offset(y.A, x.B, rLength))))
                {
                    var det = Cross(rx, sy);
                    Add(first, second, null, Cross(Offset(x.A, y.A, rLength), sy) / det);
                    Add(second, first, null, Cross(q, rx) / det);
                }

                ProjectTouches(first, second, rx, rLength, x, y);
                ProjectTouches(second, first, sy, sLength, y, x);
            }
        }
        return events.OrderBy(e => e.Key.At).ThenBy(e => e.Key.Other).ThenBy(e => e.Key.End)
            .Select(e => new Event(e.Key.At, e.Key.Other, e.Key.End, e.Value));

        void CopyAlong(double u, double v)
        {
            if (u == 0 && v == 0)
                return;
            var count = copies.Count;
            for (var i = 0; i < count; i++)
                copies.Add((copies[i].Index, copies[i].Chord.Translate(u, v)));
        }

        bool Meet(Chord x, Chord y) => positions[x.Start] == positions[y.Start] || positions[x.Start] == positions[y.End] ||
                                      positions[x.End] == positions[y.Start] || positions[x.End] == positions[y.End];

        void ProjectTouches(int at, int other, Vector2d direction, double length, Chord a, Chord b)
        {
            var first = Offset(a.A, b.A, length);
            var last = Offset(a.A, b.B, length);
            var nearFirst = Math.Abs(Cross(direction, first)) <= Touch;
            var nearLast = Math.Abs(Cross(direction, last)) <= Touch;
            // A collinear overlap is common at seams and slits.
            if (nearFirst && !nearLast)
                Add(at, other, 0, Dot(direction, first));
            if (nearLast && !nearFirst)
                Add(at, other, 1, Dot(direction, last));
        }

        void Add(int at, int other, int? end, double fraction)
        {
            if (!(fraction > 0 && fraction < 1))
                return;
            var key = (at, other, end);
            if (events.TryGetValue(key, out var prior) && prior <= fraction)
                return;
            if (atPole is not null && (HasPole(boundary[at]) || HasPole(boundary[other])))
                return;
            events[key] = fraction;
        }

        bool HasPole(Chord chord) => IsPole(chord.A) || IsPole(chord.B);

        bool IsPole(Point2d point)
        {
            if (poles!.TryGetValue(point, out var found))
                return found;
            var result = atPole!(point);
            poles.Add(point, result);
            return result;
        }
    }

    private static bool Straddles(double a, double b) =>
        a > Straddle && b < -Straddle || a < -Straddle && b > Straddle;

    private static double Cross(Vector2d a, Vector2d b) => a.X * b.Y - a.Y * b.X;

    private static double Dot(Vector2d a, Vector2d b) => a.X * b.X + a.Y * b.Y;

    private static Vector2d Offset(Point2d a, Point2d b, double length) => new((b.X - a.X) / length, (b.Y - a.Y) / length);

    internal readonly record struct Chord(Point2d A, Point2d B, int Start, int End)
    {
        internal double MinX => Math.Min(A.X, B.X);
        internal double MaxX => Math.Max(A.X, B.X);
        internal double MinY => Math.Min(A.Y, B.Y);
        internal double MaxY => Math.Max(A.Y, B.Y);

        internal Chord Translate(double u, double v) => this with { A = new(A.X + u, A.Y + v), B = new(B.X + u, B.Y + v) };
    }

    internal readonly record struct Event(int At, int Other, int? OtherEnd, double Fraction);
}
