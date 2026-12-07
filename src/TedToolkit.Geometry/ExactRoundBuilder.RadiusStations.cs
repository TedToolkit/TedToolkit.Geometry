// Adapts the dip and peak construction in SolidCore's blend/law_corners and WR-685. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A radius at one station of a piecewise linear edge round.</summary>
/// <param name="Fraction">The fraction of the sharp edge in start-to-end order.</param>
/// <param name="Radius">The model-space ball radius, which may be zero at an endpoint.</param>
public readonly record struct RadiusLawStation(double Fraction, double Radius);

public static partial class ExactRoundBuilder
{
    /// <summary>Rounds one edge of a rectangular solid with an exact piecewise linear radius law.</summary>
    /// <param name="body">The unrounded rectangular B-rep.</param>
    /// <param name="edge">The edge ID in the input snapshot.</param>
    /// <param name="stations">Increasing fractions from zero to one. Interior radii must be positive and all radii must be finite.</param>
    /// <param name="rounded">The closed solid on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for box recognition and clearance.</param>
    /// <returns>False if the rounds and their junctions do not fit the edge.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentException">The edge ID, radius law, or tolerance is invalid.</exception>
    public static bool TryRoundEdgeWithRadiusStations(Brep body, BrepEdgeId edge, ReadOnlySpan<RadiusLawStation> stations,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        ValidateSplineRadiusTolerance(tolerance);
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        if (stations.Length < 2 || stations[0].Fraction != 0 || stations[^1].Fraction != 1)
            throw new ArgumentException("The law must start at zero and end at one.", nameof(stations));
        var previous = -1d;
        var minimum = double.PositiveInfinity;
        var maximum = 0d;
        for (var i = 0; i < stations.Length; i++)
        {
            var station = stations[i];
            if (!(station.Fraction > previous && station.Fraction <= 1))
                throw new ArgumentException("Station fractions must be strictly increasing.", nameof(stations));
            previous = station.Fraction;
            if (station.Radius == 0 && (i == 0 || i == stations.Length - 1))
                continue;
            RadialSurfaceEvaluation.RequirePositiveRadius(station.Radius, nameof(stations));
            minimum = Math.Min(minimum, station.Radius);
            maximum = Math.Max(maximum, station.Radius);
        }
        rounded = null;
        if (maximum == 0)
            throw new ArgumentException("The law must include a positive radius.", nameof(stations));
        if (minimum <= tolerance)
            return false;
        if (stations.Length == 2 || minimum == maximum && stations[0].Radius > 0 && stations[^1].Radius > 0)
            return TryRoundEdge(body, edge, stations[0].Radius, stations[^1].Radius, out rounded, tolerance);

        Span<int> masks = stackalloc int[8];
        Span<BrepFaceId> faces = stackalloc BrepFaceId[6];
        try
        {
            if (!TryReadRoundBox(body, edge, tolerance, masks, faces, out var frame, out var size) ||
                !(Math.Min(size.X, size.Y) - maximum > tolerance) ||
                !TryCreateRadiusBands(frame, size.Z, stations, tolerance, out var bands))
                return false;
            return TryFinishRadiusChain(body, frame, size, faces, stations[0].Radius, stations[^1].Radius, bands, tolerance, out rounded);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    private static bool TryFinishRadiusChain(Brep body, Frame3d frame, Vector3d size, ReadOnlySpan<BrepFaceId> faces,
        double startRadius, double endRadius, RadiusRoundChain chain, double tolerance, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var result = BrepPrimitives.CreateMixedBoxRounds(frame, size, [4, 0, 0, 0, 4, 0, 0, 0],
            [startRadius, 0, 0, 0, endRadius, 0, 0, 0], tolerance, piecewiseRound: chain);
        if (!result.IsManifoldSolid || result.Faces.Length != 6 + chain.Bands.Length + chain.Zones.Count(zone => zone.HasValue))
            return false;
        rounded = CopyRoundBoxMassAttributes(body, result, frame, size, faces, tolerance);
        return true;
    }

    private static bool TryCreateRadiusBands(Frame3d frame, double length, ReadOnlySpan<RadiusLawStation> input, double tolerance,
        [NotNullWhen(true)] out RadiusRoundChain? round)
    {
        round = null;
        var stations = new List<RadiusLawStation>(input.Length);
        foreach (var current in input)
        {
            // Interior stations with the same slope on both sides describe a single cone.
            if (stations.Count >= 2 && ReadSlope(stations[^2], stations[^1]) == ReadSlope(stations[^1], current))
                stations[^1] = current;
            else
                stations.Add(current);
        }

        var count = stations.Count - 1;
        var rates = new double[count];
        var axes = new double[stations.Count];
        var sections = new (double Before, double After)[stations.Count];
        for (var i = 0; i < stations.Count; i++)
        {
            axes[i] = length * stations[i].Fraction;
            if (i == 0)
                continue;
            var width = axes[i] - axes[i - 1];
            if (!(width > tolerance))
                return false;
            rates[i - 1] = (stations[i].Radius - stations[i - 1].Radius) / width;
        }
        var bands = new RoundBand[count];
        var zones = new RoundBand?[count - 1];
        for (var i = 1; i < count; i++)
        {
            var before = rates[i - 1];
            var after = rates[i];
            if (before < after)
            {
                // The touch circles turn away from each other. Keep the sphere between them.
                sections[i] = (before, after);
            }
            else
            {
                // Each cone is the zero set of F0 - B²/(1+k²) for the corner ball.
                // At their visible crossing the two normalized B terms have opposite signs.
                var left = 1 / double.Hypot(1, before);
                var right = 1 / double.Hypot(1, after);
                var cut = (left * before + right * after) / (left + right);
                sections[i] = (cut, cut);
            }
        }

        for (var i = 0; i < count; i++)
        {
            var start = new RadiusSection(axes[i], stations[i].Radius, sections[i].After);
            var end = new RadiusSection(axes[i + 1], stations[i + 1].Radius, sections[i + 1].Before);
            if (!TryCreateRadiusBand(frame, start, end, rates[i], tolerance, out bands[i]))
                return false;
        }
        for (var i = 0; i < zones.Length; i++)
        {
            if (sections[i + 1].Before == sections[i + 1].After)
                continue;
            var station = axes[i + 1];
            var radius = stations[i + 1].Radius;
            var center = frame.ToWorld(new Point3d(radius, radius, station));
            if (!TryCreateRadiusZone(bands[i], bands[i + 1], center, radius, tolerance, out var zone))
                return false;
            zones[i] = zone;
        }
        round = new(bands, zones);
        return true;

        static double ReadSlope(RadiusLawStation a, RadiusLawStation b) => (b.Radius - a.Radius) / (b.Fraction - a.Fraction);
    }

    private static bool TryCreateRadiusZone(RoundBand before, RoundBand after, Point3d center, double radius, double tolerance,
        out RoundBand band)
    {
        band = default;
        var end = before.Stations.Max;
        var start = after.Stations.Min;
        var first = before.Surface;
        if (!BSplineSurface.TryCreateSphericalZone(center, radius, first.Evaluate(end, 0), first.Evaluate(end, 1),
                first.Evaluate(end, .5), after.Surface.Evaluate(start, .5), out var zone, tolerance))
            return false;
        // A projective change of V makes both pole weights equal. Each circle
        // then uses the same parameter as its neighboring envelope.
        var weights = zone.Weights.ToArray();
        var factor = Math.Sqrt(weights[0] / weights[2]);
        for (var row = 0; row < weights.Length; row += 3)
        {
            weights[row + 1] *= factor;
            weights[row + 2] = weights[row];
        }
        var normalized = new BSplineSurface(2, 2, zone.ControlPoints, zone.KnotsU, zone.KnotsV, weights);
        band = new(normalized, new BallPatchLabel(center, radius));
        return true;
    }

    private readonly record struct RadiusSection(double Station, double Radius, double CutSlope);

    private static bool TryCreateRadiusBand(Frame3d frame, RadiusSection first, RadiusSection last, double rate, double tolerance,
        out RoundBand band)
    {
        band = default;
        var firstWeight = SectionWeight(first.CutSlope);
        var lastWeight = SectionWeight(last.CutSlope);
        if (!(firstWeight > AngularRoundoff && lastWeight > AngularRoundoff) ||
            !HasPositiveRun(first, last, firstWeight, lastWeight, tolerance))
            return false;
        Span<Point3d> points = stackalloc Point3d[6];
        WriteRow(first, points[..3]);
        WriteRow(last, points[3..]);
        if (!points[0].IsFinite || !points[1].IsFinite || !points[2].IsFinite ||
            !points[3].IsFinite || !points[4].IsFinite || !points[5].IsFinite)
            return false;
        var surface = new BSplineSurface(1, 2, points, [0, 0, 1, 1], [0, 0, 0, 1, 1, 1], [1, firstWeight, 1, 1, lastWeight, 1]);
        var motion = frame.ZAxis.Add(frame.XAxis.Add(frame.YAxis).Scale(rate));
        var speed = motion.Length;
        var axis = motion.Divide(speed);
        var tilt = rate / speed;
        var reference = first.Radius > 0 ? first : last;
        var center = frame.ToWorld(new Point3d(reference.Radius, reference.Radius, reference.Station)).Along(axis, -reference.Radius * tilt);
        var from = points[first.Radius > 0 ? 0 : 3].OffsetFrom(center);
        var sectionRadius = reference.Radius * Math.Sqrt((1 - tilt) * (1 + tilt));
        var angle = Math.Asin(tilt);
        if (!Frame3d.TryCreateFromStep(center, axis, from, out var chart))
            return false;
        IBrepFaceLabel? label = rate == 0 ? new CylinderFaceLabel(chart, sectionRadius) :
            Math.Abs(angle) >= 1e-12 ? new ConeFaceLabel(chart, sectionRadius, angle) : null;
        band = new(surface, label);
        return true;

        double SectionWeight(double h) => double.Hypot(1, rate) * Math.Sqrt(.5) / (1 + h * rate);

        void WriteRow(RadiusSection section, Span<Point3d> row)
        {
            var (station, radius, cut) = section;
            row[0] = frame.ToWorld(new Point3d(0, radius, station));
            row[1] = frame.ToWorld(new Point3d(0, 0, station + cut * radius));
            row[2] = frame.ToWorld(new Point3d(radius, 0, station));
        }
    }

    private static bool HasPositiveRun(RadiusSection first, RadiusSection last, double firstWeight, double lastWeight, double tolerance)
    {
        // Along a fixed section ray, each cut's axial shift is w h r q/(1+wq).
        // The quadratic numerator of the run must be positive for every q in [0,1].
        var delta = last.Station - first.Station - tolerance;
        var startShift = firstWeight * first.CutSlope * first.Radius;
        var endShift = lastWeight * last.CutSlope * last.Radius;
        var linear = delta * (firstWeight + lastWeight) + endShift - startShift;
        var quadratic = delta * firstWeight * lastWeight + endShift * firstWeight - startShift * lastWeight;
        if (!(delta > 0 && (delta + linear) + quadratic > 0))
            return false;
        if (quadratic <= 0 || linear >= 0 || -linear >= 2 * quadratic)
            return true;
        return delta - .25 * linear * (linear / quadratic) > 0;
    }
}

internal readonly record struct RoundBand(BSplineSurface Surface, IBrepFaceLabel? Label,
    ParameterInterval? RailDomain = null, SplineRoundEnd? StartTrim = null, SplineRoundEnd? EndTrim = null)
{
    public ParameterInterval Stations => RailDomain ?? new(Surface.DomainU.Start, Surface.DomainU.End);

    public BSplineCurve Section(bool end) => end
        ? EndTrim?.Edge ?? Surface.CreateIsoCurveAtU(Stations.Max)
        : StartTrim?.Edge ?? Surface.CreateIsoCurveAtU(Stations.Min);

    public ICurve3d SectionTrim(bool end)
    {
        var trim = end ? EndTrim : StartTrim;
        var station = end ? Stations.Max : Stations.Min;
        return trim?.Trim ?? (ICurve3d)new LineSegment3d(new(0, station, 0), new(1, station, 0));
    }
}

internal sealed record RadiusRoundChain(RoundBand[] Bands, RoundBand?[] Zones);
