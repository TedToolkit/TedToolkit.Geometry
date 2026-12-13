using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

// A trim chord has the same contribution to winding as its curve segment
// when the query is outside a convex enclosure of the original segment.
internal sealed partial class CertifiedFaceTrims
{
    private const int SubdivisionDepth = 4;
    private readonly TrimSegment[][] _loops;

    private CertifiedFaceTrims(TrimSegment[][] loops)
    {
        _loops = loops;
        var outer = loops[0][0].Bounds;
        foreach (var segment in loops[0])
            outer = outer.Union(segment.Bounds);
        OuterBounds = outer;
    }

    internal Bounds2d OuterBounds { get; }

    // query/contact.rs::piece_on_face keeps cells that meet a trim's box, even when
    // the certified strip around the curve would prove a tighter exclusion.
    internal bool ContactTrimBoxOverlaps(Bounds2d rectangle)
    {
        foreach (var loop in _loops)
            foreach (var segment in loop)
                if (Touches(segment.Bounds, rectangle))
                    return true;
        return false;
    }

    internal bool CoversRectangle(Bounds2d rectangle)
    {
        if (_loops.Length != 1 || _loops[0].Length != 4)
            return false;
        var sides = 0;
        foreach (var segment in _loops[0])
        {
            if (!segment.IsLinear)
                return false;
            var start = Corner(segment.Start);
            var end = Corner(segment.End);
            if (start < 0 || end < 0)
                return false;
            var side = (start ^ end) switch
            {
                1 => (start & 2) == 0 ? 1 : 2,
                2 => (start & 1) == 0 ? 4 : 8,
                _ => 0,
            };
            sides |= side;
        }
        return sides == 15;

        int Corner(EnclosedPoint point)
        {
            var row = Row(point.Y);
            if (row < 0)
                return -1;
            if (point.X == (Interval)rectangle.Min.X)
                return row;
            return point.X == (Interval)rectangle.Max.X ? row + 1 : -1;
        }

        int Row(Interval y) => y == (Interval)rectangle.Min.Y ? 0 : y == (Interval)rectangle.Max.Y ? 2 : -1;
    }

    internal static CertifiedFaceTrims? TryCreate(Brep body, BrepFace face, Func<BrepTrim, ICurve3d?>? recoverMissing = null,
        CancellationToken cancellationToken = default)
    {
        if (face.Loops.IsEmpty)
            return null;
        var domain = face.Surface.ActiveSurfaceBounds;
        var joinTolerance = 256 * (double.BitIncrement(1) - 1) * Math.Max(domain.MaximumLength, domain.MaximumMagnitude);
        var loops = new TrimSegment[face.Loops.Length][];
        for (var i = 0; i < loops.Length; i++)
        {
            var loop = body.GetLoop(face.Loops[i]);
            if (loop.TrimCount == 0)
                return null;
            var segments = new List<TrimSegment>();
            for (var j = 0; j < loop.TrimCount; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(j);
                var start = segments.Count;
                var curve = trim.ParameterCurve ?? recoverMissing?.Invoke(trim);
                if (curve is null || !AppendTrim(curve, trim.IsReversed, segments) || segments.Count == start)
                    return null;
            }
            if (CloseLoop(segments, joinTolerance) is not { } enclosedLoop)
                return null;
            loops[i] = enclosedLoop;
        }
        return new(loops);
    }

    internal bool TryBoundFaceDomain(Bounds2d natural, out Bounds2d domain)
    {
        domain = default;
        var hull = OuterBounds;
        for (var i = 1; i < _loops.Length; i++)
            foreach (var segment in _loops[i])
                hull = hull.Union(segment.Bounds);
        var margin = 1e-9 * Math.Max(1, natural.MaximumLength);
        if (!(double.IsFinite(margin) && hull.IsContainedBy(natural, margin)) ||
            !hull.Expand(margin).TryIntersect(natural, out var box) || !(box.Width > 0 && box.Height > 0))
            return false;

        var midV = natural.Midpoint.Y;
        var midU = box.Midpoint.X;
        // Every trim lies in the box. Each remaining strip is connected and cannot cross a loop.
        if (box.Min.X > natural.Min.X && !Outside(double.Lerp(natural.Min.X, box.Min.X, .5), midV) ||
            box.Max.X < natural.Max.X && !Outside(double.Lerp(box.Max.X, natural.Max.X, .5), midV) ||
            box.Min.Y > natural.Min.Y && !Outside(midU, double.Lerp(natural.Min.Y, box.Min.Y, .5)) ||
            box.Max.Y < natural.Max.Y && !Outside(midU, double.Lerp(box.Max.Y, natural.Max.Y, .5)))
            return false;
        domain = box;
        return true;

        bool Outside(double u, double v) => Classify(new(new Point2d(u, v))) == false;
    }

    // A null result keeps the entire rectangle in the distance search.
    internal bool? Classify(Bounds2d box)
    {
        if (!Touches(box, OuterBounds))
            return false;
        var point = box.Midpoint;
        var inside = true;
        for (var i = 0; i < _loops.Length; i++)
        {
            var loop = _loops[i];
            foreach (var segment in loop)
                if (segment.MayMeet(box))
                    return null;
            if (!TryWinding(loop, point, swapAxes: false, out var winding) &&
                !TryWinding(loop, point, swapAxes: true, out winding))
                return null;
            inside &= i == 0 ? winding != 0 : winding == 0;
        }
        return inside;
    }

    private static bool TryWinding(TrimSegment[] loop, Point2d point, bool swapAxes, out int winding)
    {
        winding = 0;
        var x = swapAxes ? point.Y : point.X;
        var y = swapAxes ? point.X : point.Y;
        foreach (var segment in loop)
        {
            if ((swapAxes ? segment.Bounds.Max.Y : segment.Bounds.Max.X) < x)
                continue;
            var (startX, startY) = swapAxes ? (segment.Start.Y, segment.Start.X) : (segment.Start.X, segment.Start.Y);
            var (endX, endY) = swapAxes ? (segment.End.Y, segment.End.X) : (segment.End.X, segment.End.Y);
            if (startY.High <= y && endY.High <= y || startY.Low > y && endY.Low > y)
                continue;
            var up = startY.High <= y && endY.Low > y;
            var down = endY.High <= y && startY.Low > y;
            if (!up && !down)
                return false;
            var side = (endX - startX) * (y - startY) - (endY - startY) * (x - startX);
            if (side.Low > 0)
                winding += up ? 1 : 0;
            else if (side.High < 0)
                winding -= down ? 1 : 0;
            else
                return false;
        }
        return true;
    }

    private static TrimSegment[]? CloseLoop(List<TrimSegment> segments, double tolerance)
    {
        var loop = new List<TrimSegment>(segments.Count);
        for (var i = 0; i < segments.Count; i++)
        {
            var segment = segments[i];
            var next = segments[(i + 1) % segments.Count];
            loop.Add(segment);
            if ((segment.End.X - next.Start.X).Magnitude > tolerance ||
                (segment.End.Y - next.Start.Y).Magnitude > tolerance)
                return null;
            if (segment.End != next.Start)
                loop.Add(new(segment.End, next.Start, segment.End.Bounds.Union(next.Start.Bounds), null, null));
        }
        return loop.ToArray();
    }

    private static bool AppendTrim(ICurve3d curve, bool reversed, List<TrimSegment> segments)
    {
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!CertifiedCurveSegments.TryRead(curve, range, reversed, SubdivisionDepth, out var nets))
            return false;
        foreach (var controls in nets)
        {
            var bounds = Bounds2d.Empty;
            var points = new EnclosedPoint[controls.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var point = Project(controls[i]);
                if (!double.IsFinite(point.X.Magnitude) || !double.IsFinite(point.Y.Magnitude))
                    return false;
                points[i] = point;
                bounds = bounds.Union(point.Bounds);
            }
            segments.Add(new(points[0], points[^1], bounds, ReadStrip(points), controls));
        }
        return true;
    }
    private static TrimStrip? ReadStrip(EnclosedPoint[] points)
    {
        var origin = points[0].Bounds.Midpoint;
        var through = points[^1].Bounds.Midpoint;
        var x = through.Y - origin.Y;
        var y = origin.X - through.X;
        var scale = Math.Max(Math.Abs(x), Math.Abs(y));
        if (!(scale > 0 && double.IsFinite(scale)))
            return null;
        var normal = new Vector2d(x / scale, y / scale);
        var extent = Project(points[0], origin, normal);
        foreach (var point in points)
            extent = extent.Hull(Project(point, origin, normal));
        return double.IsFinite(extent.Magnitude) ? new(origin, normal, extent) : null;
    }

    private static Interval Project(EnclosedPoint point, Point2d origin, Vector2d normal) =>
        (point.X - origin.X) * normal.X + (point.Y - origin.Y) * normal.Y;

    private static EnclosedPoint Project(RoundedSplineControl control) => control.Weight == (Interval)1
        ? new(control.X, control.Y) : new(control.X / control.Weight, control.Y / control.Weight);

    private static bool Touches(Bounds2d a, Bounds2d b) => a.Min.X <= b.Max.X && b.Min.X <= a.Max.X &&
        a.Min.Y <= b.Max.Y && b.Min.Y <= a.Max.Y;

    private readonly record struct EnclosedPoint(Interval X, Interval Y)
    {
        public Bounds2d Bounds => new(X.Low, Y.Low, X.High, Y.High);
    }

    private readonly record struct TrimStrip(Point2d Origin, Vector2d Normal, Interval Extent);

    private readonly record struct TrimSegment(EnclosedPoint Start, EnclosedPoint End, Bounds2d Bounds, TrimStrip? Strip,
        RoundedSplineControl[]? Controls)
    {
        public bool IsLinear => Controls?.Length == 2;

        public bool MayMeet(Bounds2d box)
        {
            if (!Touches(box, Bounds))
                return false;
            if (Strip is not { } strip)
                return true;
            var projection = Project(new(new(box.Min.X, box.Max.X), new(box.Min.Y, box.Max.Y)), strip.Origin, strip.Normal);
            return projection.Low <= strip.Extent.High && strip.Extent.Low <= projection.High;
        }
    }
}
