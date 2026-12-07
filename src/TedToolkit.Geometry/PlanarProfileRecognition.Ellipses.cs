namespace TedToolkit.Geometry;

public static partial class PlanarProfileRecognition
{
    private static ProfileEllipse? RecognizeQuarterEllipse(PlanarProfileLoop loop)
    {
        var p0 = loop.Segments[0].Start;
        var p1 = loop.Segments[1].Start;
        var p2 = loop.Segments[2].Start;
        var p3 = loop.Segments[3].Start;
        var center = Midpoint(p0, p2);
        if (!IsFinite(center) || center != Midpoint(p1, p3))
            return null;
        var extentX = 0d;
        var extentY = 0d;
        foreach (var segment in loop.Segments)
        {
            var delta = segment.Start.OffsetFrom(center);
            if (!IsFinite(delta))
                return null;
            extentX = Math.Max(extentX, Math.Abs(delta.X));
            extentY = Math.Max(extentY, Math.Abs(delta.Y));
        }
        foreach (var (a, b) in new[] { (p0, p2), (p1, p3) })
        {
            // A lost midpoint bit is measured against the local extent, even far from the origin.
            var x = .5 * TwoSum(a.X, b.X).Residual;
            var y = .5 * TwoSum(a.Y, b.Y).Residual;
            if (Math.Abs(x) > RoundingRadius(extentX) || Math.Abs(y) > RoundingRadius(extentY))
                return null;
        }
        if (Opposite(p0, p2) is not { } u || Opposite(p1, p3) is not { } v)
            return null;
        Vector2d[] axes = [u, v, -u, -v];
        var direction = 0;
        for (var i = 0; i < axes.Length; i++)
        {
            var next = (i + 1) % axes.Length;
            var conic = (ProfileConic)loop.Segments[i];
            var (from, to) = (axes[i], axes[next]);
            var cross = from.Cross(to);
            if (!IsFinite(conic.Start) || !IsFinite(conic.Apex) || !IsFinite(conic.End) ||
                conic.End != loop.Segments[next].Start || conic.Start != center.Along(from, 1) ||
                conic.End != center.Along(to, 1) ||
                (conic.Apex != conic.Start.Along(to, 1) && conic.Apex != conic.End.Along(from, 1) &&
                 conic.Apex != center.Along(from + to, 1)) ||
                !(double.IsFinite(cross) && cross != 0) || (direction != 0 && Math.Sign(cross) != direction))
                return null;
            direction = Math.Sign(cross);
        }
        return GetAxes(u, v) is { } fit ? new(center, CanonicalAxis(fit.Major), fit.Ratio) : null;

        Vector2d? Opposite(Point2d a, Point2d b)
        {
            var first = a.OffsetFrom(center);
            if (center.Along(first, 1) == a && center.Along(first, -1) == b)
                return first;
            var second = center.OffsetFrom(b);
            return center.Along(second, 1) == a && center.Along(second, -1) == b ? second : null;
        }
    }

    private static ProfileEllipse? RecognizeGeneralEllipse(PlanarProfileLoop loop)
    {
        if (loop.Segments.IsEmpty)
            return null;
        var first = loop.Segments[0].Start;
        var min = first;
        var max = first;
        var candidate = default(EllipseCandidate);
        for (var i = 0; i < loop.Segments.Length; i++)
        {
            if (loop.Segments[i] is not ProfileConic conic || conic.End != loop.Segments[(i + 1) % loop.Segments.Length].Start ||
                EllipseCandidate.Read(conic) is not { } proposed)
                return null;
            if (proposed.ChordSquared > candidate.ChordSquared ||
                proposed.ChordSquared == candidate.ChordSquared && proposed.CompareKey(candidate) < 0)
                candidate = proposed;
            min = new(Math.Min(min.X, conic.Start.X), Math.Min(min.Y, conic.Start.Y));
            max = new(Math.Max(max.X, conic.Start.X), Math.Max(max.Y, conic.Start.Y));
        }
        var radius = new Vector2d(EllipseScalar.LocalResolution(min.X, max.X), EllipseScalar.LocalResolution(min.Y, max.Y));
        if (candidate.BuildEllipse(radius) is not { } ellipse)
            return null;
        var support = EllipseSupport.Read(ellipse);
        var origin = candidate.Start;
        var center = EllipsePoint.Relative(ellipse.Center, origin);
        var firstPoint = EllipsePoint.Relative(first, origin) - center;
        var firstWitness = support.Witness(firstPoint, radius);
        var (from, fromWitness) = (firstPoint, firstWitness);
        var direction = 0;
        var winding = 0;
        var one = EllipseScalar.Exact(1);
        var half = EllipseScalar.Exact(.5);
        for (var i = 0; i < loop.Segments.Length; i++)
        {
            var conic = (ProfileConic)loop.Segments[i];
            var to = i == loop.Segments.Length - 1 ? firstPoint : EllipsePoint.Relative(conic.End, origin) - center;
            var toWitness = i == loop.Segments.Length - 1 ? firstWitness : support.Witness(to, radius);
            var apex = EllipsePoint.Relative(conic.Apex, origin) - center;
            if (from.Cross(to).Sign() is not { } sign || sign == 0 || from.Cross(apex).Sign() != sign ||
                apex.Cross(to).Sign() != sign || direction != 0 && direction != sign)
                return null;
            direction = sign;
            var cosine = support.Inner(fromWitness, toWitness);
            var denominator = one + cosine;
            if (denominator.Sign() != 1 || (one - cosine).Sign() != 1)
                return null;
            var requiredApex = (fromWitness + toWitness) / denominator;
            var requiredWeight = (denominator * half).SquareRoot();
            if (!(requiredApex - apex).Fits(radius) || !requiredWeight.RoundsTo(conic.Weight) ||
                from.Y.Sign() is not { } fromSign || to.Y.Sign() is not { } toSign)
                return null;
            // The curve and its chord remain in the same open cone. Its signed ray crossings give the winding.
            if (fromSign <= 0 && toSign > 0 && sign > 0 || toSign <= 0 && fromSign > 0 && sign < 0)
                winding += sign;
            (from, fromWitness) = (to, toWitness);
        }
        return winding is 1 or -1 ? ellipse : null;
    }

    private readonly record struct EllipseCandidate(Point2d Start, Point2d Apex, Point2d End, double Weight, double ChordSquared)
    {
        internal static EllipseCandidate? Read(ProfileConic conic)
        {
            var (a, apex, b, w) = (Canonical(conic.Start), Canonical(conic.Apex), Canonical(conic.End), conic.Weight);
            if (!IsFinite(a) || !IsFinite(apex) || !IsFinite(b) || !IsEllipticWeight(w))
                return null;
            if (ComparePoint(b, a) < 0)
                (a, b) = (b, a);
            var squared = EllipsePoint.Relative(b, a).Estimate.LengthSquared;
            return squared is > 0 and < double.PositiveInfinity ? new(a, apex, b, w, squared) : null;

            static Point2d Canonical(Point2d p) => new(p.X + 0d, p.Y + 0d);
        }

        internal int CompareKey(EllipseCandidate other)
        {
            var order = ComparePoint(Start, other.Start);
            if (order == 0)
                order = ComparePoint(End, other.End);
            if (order == 0)
                order = ComparePoint(Apex, other.Apex);
            return order == 0 ? Weight.CompareTo(other.Weight) : order;
        }

        internal ProfileEllipse? BuildEllipse(Vector2d radius)
        {
            var chord = EllipsePoint.Relative(End, Start).Estimate;
            var control = EllipsePoint.Relative(Apex, Start).Estimate;
            var midpoint = chord * .5;
            var normal = control - midpoint;
            var q = 1 - Weight * Weight;
            var k = Weight * Weight / q;
            var offset = midpoint - normal * k;
            var (x, errorX) = TwoSum(Start.X, offset.X);
            var (y, errorY) = TwoSum(Start.Y, offset.Y);
            if (Math.Abs(errorX) > radius.X || Math.Abs(errorY) > radius.Y)
                return null;
            var along = k / q;
            var across = .25 / q;
            var xx = normal.X * normal.X * along + chord.X * chord.X * across;
            var xy = normal.X * normal.Y * along + chord.X * chord.Y * across;
            var yy = normal.Y * normal.Y * along + chord.Y * chord.Y * across;
            if (!(q > 0 && double.IsFinite(k) && double.IsFinite(along) && double.IsFinite(across) &&
                  xx > 0 && double.IsFinite(xx) && double.IsFinite(xy) && yy > 0 && double.IsFinite(yy)))
                return null;
            Vector2d major;
            double ratio;
            if (xy == 0)
            {
                (major, ratio) = xx >= yy
                    ? (new Vector2d(Math.Sqrt(xx), 0), Math.Sqrt(yy / xx))
                    : (new Vector2d(0, Math.Sqrt(yy)), Math.Sqrt(xx / yy));
            }
            else
            {
                var delta = xx - yy;
                var discriminant = Math.Sqrt(delta * delta + 4 * xy * xy);
                var largest = (xx + yy + discriminant) * .5;
                var smallest = (xx * yy - xy * xy) / largest;
                if (!(double.IsFinite(discriminant) && largest > 0 && double.IsFinite(largest) &&
                      smallest > 0 && double.IsFinite(smallest)))
                    return null;
                var axis = xx >= yy ? new Vector2d(largest - yy, xy) : new Vector2d(xy, largest - xx);
                var length = Hypot(axis);
                if (!(length > 0 && double.IsFinite(length)))
                    return null;
                major = axis * (Math.Sqrt(largest) / length);
                ratio = Math.Sqrt(smallest / largest);
            }
            return IsFinite(major) && ratio is > 0 and <= 1 ? new(new(x, y), CanonicalAxis(major), ratio) : null;
        }

        private static int ComparePoint(Point2d a, Point2d b) => a.X != b.X ? a.X.CompareTo(b.X) : a.Y.CompareTo(b.Y);
    }
}
