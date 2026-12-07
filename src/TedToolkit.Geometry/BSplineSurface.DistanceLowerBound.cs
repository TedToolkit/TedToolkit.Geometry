using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int DistancePatchLimit = 4096;

    /// <summary>Bounds the distance to the closest point on this surface from below.</summary>
    /// <param name="point">The finite model-space query point.</param>
    /// <param name="requestedLowerBound">The finite nonnegative distance to try to prove.</param>
    /// <param name="domain">The search rectangle inside the active surface domain. Omit it to search the full domain.</param>
    /// <returns>A nonnegative distance that does not exceed the distance to the surface in the search rectangle.</returns>
    /// <remarks>Zero requests the initial control-hull bound. A positive value guides refinement.
    /// The returned bound can be smaller if a witness lies closer or the subdivision budget is reached.</remarks>
    /// <exception cref="ArgumentException">A query coordinate is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The requested bound or search rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">A control hull cannot be enclosed at the available precision.</exception>
    public double GetDistanceLowerBound(Point3d point, double requestedLowerBound = 0, Bounds2d? domain = null) =>
        GetDistanceLowerBound(point, requestedLowerBound, domain, null);

    internal double GetDefinitionDistanceLowerBound(Point3d point, double requestedLowerBound, Bounds2d? domain,
        double maximumDeviation, CertifiedFaceTrims? trims = null)
    {
        if (!(requestedLowerBound >= 0 && double.IsFinite(requestedLowerBound)))
            throw new ArgumentOutOfRangeException(nameof(requestedLowerBound));
        if (!(maximumDeviation >= 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
        if (maximumDeviation == 0)
            return GetDistanceLowerBound(point, requestedLowerBound, domain, trims);

        // Each definition point lies within the certified deviation of its form.
        var formTarget = Math.Min(double.MaxValue, ((Interval)requestedLowerBound + maximumDeviation).High);
        var formBound = GetDistanceLowerBound(point, formTarget, domain, trims);
        return Math.Max(0, ((Interval)formBound - maximumDeviation).Low);
    }

    internal double GetDistanceLowerBound(Point3d point, double requestedLowerBound, Bounds2d? domain,
        CertifiedFaceTrims? trims)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(point));
        if (!(requestedLowerBound >= 0 && double.IsFinite(requestedLowerBound)))
            throw new ArgumentOutOfRangeException(nameof(requestedLowerBound));
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        var scale = GetDropScale(point);
        var queue = new PriorityQueue<DistanceCell, double>();
        var spansU = ReadSpans(_knotsU, DegreeU, bounds.U);
        var spansV = ReadSpans(_knotsV, DegreeV, bounds.V);
        foreach (var (u, spanU) in spansU)
        foreach (var (v, spanV) in spansV)
            Enqueue(new(u, v), spanU, spanV, 0);

        var patchCount = queue.Count;
        while (queue.TryDequeue(out var cell, out var lower))
        {
            if (lower >= requestedLowerBound || patchCount > DistancePatchLimit - 4)
                return lower;

            var midpoint = new Bounds2d(cell.Domain.Midpoint);
            if (cell.Inside || trims?.Classify(midpoint) == true)
            {
                var center = ReadDistanceControl(ExtractSectionControls(this, midpoint, cell.SpanU, cell.SpanV, point, scale)[0]);
                if ((ReadDistanceLength(center) * scale).High < requestedLowerBound)
                    return lower;
            }

            var (u0, u1) = Split(cell.Domain.U);
            var (v0, v1) = Split(cell.Domain.V);
            if (u1 is null && v1 is null)
                return lower;
            Enqueue(new(u0, v0), cell.SpanU, cell.SpanV, lower, cell.Inside);
            if (u1 is { } right)
                Enqueue(new(right, v0), cell.SpanU, cell.SpanV, lower, cell.Inside);
            if (v1 is { } top)
            {
                Enqueue(new(u0, top), cell.SpanU, cell.SpanV, lower, cell.Inside);
                if (u1 is { } topRight)
                    Enqueue(new(topRight, top), cell.SpanU, cell.SpanV, lower, cell.Inside);
            }
            patchCount += u1 is null || v1 is null ? 2 : 4;
        }
        throw new ArithmeticException("The search rectangle has no retained surface patches.");

        void Enqueue(Bounds2d rectangle, int spanU, int spanV, double parentBound, bool knownInside = false)
        {
            var inside = knownInside || trims is null ? true : trims.Classify(rectangle);
            if (inside == false)
                return;
            var controls = ExtractSectionControls(this, rectangle, spanU, spanV, point, scale);
            var bound = ReadDistanceHullBound(controls);
            var lower = Math.Max(parentBound, ((Interval)bound * scale).Low);
            queue.Enqueue(new(rectangle, spanU, spanV, inside == true), lower);
        }

        static (ParameterInterval First, ParameterInterval? Second) Split(ParameterInterval interval)
        {
            var middle = interval.Midpoint;
            return interval.Min < middle && middle < interval.Max
                ? (new(interval.Min, middle), new(middle, interval.Max))
                : (interval, null);
        }
    }

    private readonly record struct DistanceCell(Bounds2d Domain, int SpanU, int SpanV, bool Inside);

    private static double ReadDistanceHullBound(RoundedSplineControl[] controls)
    {
        var points = Array.ConvertAll(controls, ReadDistanceControl);
        var (x, y, z) = points[0];
        var direction = new Vector3d();
        foreach (var point in points)
        {
            x = x.Hull(point.X);
            y = y.Hull(point.Y);
            z = z.Hull(point.Z);
            direction = direction.Add(new(Midpoint(point.X), Midpoint(point.Y), Midpoint(point.Z)));
        }

        var box = ReadDistanceLength((Gap(x), Gap(y), Gap(z))).Low;
        if (!direction.TryNormalizeDirection(out var unit))
            return box;

        // Any direction gives a supporting half-space for the convex hull.
        // Divide by an enclosure of the direction's length after normalization.
        var least = double.PositiveInfinity;
        foreach (var point in points)
            least = Math.Min(least, (point.X * unit.X + point.Y * unit.Y + point.Z * unit.Z).Low);
        if (least <= 0)
            return box;
        var support = (Interval)least / ReadDistanceLength((unit.X, unit.Y, unit.Z));
        return Math.Max(box, support.Low);

        static double Gap(Interval coordinate) => Math.Max(0, Math.Max(coordinate.Low, -coordinate.High));
        static double Midpoint(Interval coordinate) => .5 * coordinate.Low + .5 * coordinate.High;
    }

    private static (Interval X, Interval Y, Interval Z) ReadDistanceControl(RoundedSplineControl control)
    {
        if (!(control.Weight.Low > 0))
            throw new ArithmeticException("A surface patch's weight cannot be certified positive.");
        var x = control.X / control.Weight;
        var y = control.Y / control.Weight;
        var z = control.Z / control.Weight;
        if (!double.IsFinite(x.Magnitude) || !double.IsFinite(y.Magnitude) || !double.IsFinite(z.Magnitude))
            throw new ArithmeticException("A surface patch's control hull is not finite.");
        return (x, y, z);
    }

    internal static Interval ReadDistanceLength((Interval X, Interval Y, Interval Z) point)
    {
        var squared = point.X.Square() + point.Y.Square() + point.Z.Square();
        return new(Math.Max(0, Math.BitDecrement(Math.Sqrt(Math.Max(0, squared.Low)))),
            Math.BitIncrement(Math.Sqrt(squared.High)));
    }
}
