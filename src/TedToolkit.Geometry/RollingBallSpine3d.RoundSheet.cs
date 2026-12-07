// Adapts circular section generation and preview face construction in SolidCore's blend/fillet_section and fillet_executive.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class RollingBallSpine3d
{
    /// <summary>Creates the circular blend definition for the contact branch selected by this trace.</summary>
    /// <param name="definition">The round in the source edge parameter and the section parameter from zero to one.</param>
    /// <param name="interval">The portion of the source edge interval to use. Null uses the full trace.</param>
    /// <returns>True when both rails can be represented on continuous support charts over the requested interval.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval is outside the source edge or has no length.</exception>
    public bool TryCreateCircularRoundSurface([NotNullWhen(true)] out CircularRoundSurface3d? definition,
        ParameterInterval? interval = null)
    {
        var range = ValidateRoundInterval(interval);
        definition = null;
        if (!TryPrepareTracedBlend(range, out var supportA, out var supportB, out var firstRail, out var secondRail))
            return false;
        try
        {
            definition = ExactRoundBuilder.CreateCircularRoundSurface(supportA, supportB, _guide.Curve, firstRail, secondRail,
                tolerance: _tolerance);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    internal bool TryCreateChamferDefinition(ExactChamfer size, bool forward, [NotNullWhen(true)] out ChamferSurface3d? definition)
    {
        definition = null;
        var range = new ParameterInterval(DomainStart, DomainEnd);
        if (!TryPrepareTracedBlend(range, out var supportA, out var supportB, out var firstRail, out var secondRail))
            return false;
        try
        {
            definition = forward
                ? new(supportA, supportB, _guide.Curve, firstRail, secondRail, size, range, _tolerance)
                : new(supportB, supportA, _guide.Curve, secondRail, firstRail, size, range, _tolerance);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private bool TryPrepareTracedBlend(ParameterInterval range, out RollingBallSupport supportA, out RollingBallSupport supportB,
        [NotNullWhen(true)] out BSplineCurve2d? firstRail, [NotNullWhen(true)] out BSplineCurve2d? secondRail)
    {
        supportA = supportB = default;
        firstRail = secondRail = null;
        var cuts = new List<double> { range.Min };
        foreach (var anchor in _anchors)
            if (anchor.Parameter > range.Min && anchor.Parameter < range.Max)
                cuts.Add(anchor.Parameter);
        cuts.Add(range.Max);
        var parameters = new List<double> { range.Min };
        for (var i = 1; i < cuts.Count; i++)
        {
            var middle = double.Lerp(cuts[i - 1], cuts[i], .5);
            if (middle > cuts[i - 1] && middle < cuts[i])
                parameters.Add(middle);
            parameters.Add(cuts[i]);
        }
        var first = new Point2d[parameters.Count];
        var second = new Point2d[parameters.Count];
        var stations = new RollingBallSpineSample[parameters.Count];
        for (var i = 0; i < parameters.Count; i++)
        {
            if (!TryEvaluate(parameters[i], out stations[i]))
                return false;
            var (a, b) = ReadSeeds(parameters[i]);
            first[i] = Brep.KeepSpineSeedNear(_first.AnalyticExtension, stations[i].FirstParameters, a);
            second[i] = Brep.KeepSpineSeedNear(_second.AnalyticExtension, stations[i].SecondParameters, b);
        }
        try
        {
            if (!TryPrepareRoundSupport(_first, stations, first, true, out supportA) ||
                !TryPrepareRoundSupport(_second, stations, second, false, out supportB))
                return false;
            var knots = new double[parameters.Count + 2];
            parameters.CopyTo(knots, 1);
            knots[0] = range.Min;
            knots[^1] = range.Max;
            firstRail = new BSplineCurve2d(1, first, knots);
            secondRail = new BSplineCurve2d(1, second, knots);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Creates a certified B-rep sheet for a circular round along the traced edge.</summary>
    /// <param name="maximumDeviation">The positive finite model-space bound between the spline form and the blend definition.</param>
    /// <param name="sheet">The trimmed round face on success. A full closed trace shares its two sides at the seam.</param>
    /// <param name="interval">The portion of the trace to retain. Null uses the full trace.</param>
    /// <returns>True when the spline and the sheet topology can be certified over the requested interval.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval or maximum deviation is invalid.</exception>
    public bool TryCreateRoundSheet(double maximumDeviation, [NotNullWhen(true)] out Brep? sheet,
        ParameterInterval? interval = null)
    {
        if (!(maximumDeviation > 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
        var range = ValidateRoundInterval(interval);
        sheet = null;
        try
        {
            if (TryCreateToroidalRoundSheet(range, maximumDeviation, out sheet))
                return true;
            if (!TryCreateCircularRoundSurface(out var definition, range) ||
                !definition.TryCreateSplineForm(maximumDeviation, out var blend))
                return false;
            var form = blend.NurbsForm;
            var closed = IsClosed && range.Min == DomainStart && range.Max == DomainEnd;
            if (closed)
            {
                form = form.RepairPeriodicBoundary(maximumDeviation);
                if (!SplineClosure.GetClosedAxes(form).U)
                    return false;
            }
            var candidate = closed ? BrepPrimitives.CreateCircularRoundSheet(form, null)
                : BrepPrimitives.CreateRectangularSplineSheet(form, null);
            sheet = candidate.WithProceduralBlend(new(0), definition, maximumDeviation);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            // A seam repair must still pass the same face-form proof.
            return false;
        }
    }

    private ParameterInterval ValidateRoundInterval(ParameterInterval? interval)
    {
        var range = interval ?? new(DomainStart, DomainEnd);
        if (!(range.Min >= DomainStart && range.Max <= DomainEnd && range.Length > 0))
            throw new ArgumentOutOfRangeException(nameof(interval));
        return range;
    }

    private bool TryPrepareRoundSupport(RoundStationSupport source, ReadOnlySpan<RollingBallSpineSample> stations, Span<Point2d> seeds,
        bool first, out RollingBallSupport support)
    {
        support = source.Support;
        if (source.Support.Surface is BSplineSurface spline && spline.IsPlanar(out var plane, out _) &&
            TryUseAffineRoundChart(plane, stations, seeds, first, source.Support.SignedOffset, out var affine))
        {
            support = support with { Surface = affine };
            return true;
        }
        if (source.AnalyticExtension is not { } extension)
        {
            if (source.Support.Surface is BSplineSurface basis)
                support = support with { Surface = ScaleRoundChart(basis, seeds) };
            return true;
        }
        var window = Bounds2d.Empty;
        foreach (var seed in seeds)
            window = window.Include(seed);

        // Prepare both ends in one fixed spline chart for evaluation and exchange.
        var shiftU = ReadShift(extension.WrapDomain(true), window.U);
        var shiftV = ReadShift(extension.WrapDomain(false), window.V);
        if (shiftU != 0 || shiftV != 0)
        {
            for (var i = 0; i < seeds.Length; i++)
                seeds[i] = new(seeds[i].X + shiftU, seeds[i].Y + shiftV);
            window = new(window.Min.X + shiftU, window.Min.Y + shiftV, window.Max.X + shiftU, window.Max.Y + shiftV);
        }
        var prepared = extension.Prepare(window, OffsetBasisExtensionMode.ContinueAnalytically);
        var chart = prepared.ActiveDomain;
        if (!chart.Contains(window.Min) || !chart.Contains(window.Max))
            return false;
        support = support with { Surface = ScaleRoundChart(prepared.Extended ?? prepared.Original, seeds) };
        return true;

        static double ReadShift(ParameterInterval? period, ParameterInterval interval) =>
            period is { Length: > 0 } axis && !axis.Contains(interval.Min)
                ? Math.Ceiling((axis.Min - interval.Min) / axis.Length) * axis.Length : 0;
    }

    private static BSplineSurface ScaleRoundChart(BSplineSurface surface, Span<Point2d> seeds)
    {
        var domain = OffsetBasisExtension.Domain(surface);
        var representative = seeds[seeds.Length / 2];
        var (_, du, dv) = surface.EvaluateWithDerivatives(domain.U.Clamp(representative.X), domain.V.Clamp(representative.Y));
        var scaleU = du.Length;
        var scaleV = dv.Length;
        if (!(scaleU > 0 && double.IsFinite(scaleU) && scaleV > 0 && double.IsFinite(scaleV)) ||
            scaleU is >= .5 and <= 2 && scaleV is >= .5 and <= 2)
            return surface;

        // Put the chart parameters near model units for the four-variable station proof.
        var width = domain.Width * scaleU;
        var height = domain.Height * scaleV;
        if (!(width > 0 && double.IsFinite(width) && height > 0 && double.IsFinite(height)))
            return surface;
        var scaled = new Bounds2d(0, 0, width, height);
        var points = new Point2d[seeds.Length];
        for (var i = 0; i < seeds.Length; i++)
        {
            var seed = seeds[i];
            var u = scaled.U.Evaluate((seed.X - domain.Min.X) / domain.Width);
            var v = scaled.V.Evaluate((seed.Y - domain.Min.Y) / domain.Height);
            if (!double.IsFinite(u) || !double.IsFinite(v))
                return surface;
            points[i] = new(u, v);
        }
        var chart = surface.Reparameterize(scaled);
        points.CopyTo(seeds);
        return chart;
    }

    private bool TryUseAffineRoundChart(Plane3d plane, ReadOnlySpan<RollingBallSpineSample> stations, Span<Point2d> seeds, bool first,
        double offset, [NotNullWhen(true)] out PlanarSurface3d? surface)
    {
        surface = null;
        var coordinates = new Point2d[stations.Length];
        var frame = Frame3d.FromPlane(plane.Normal, 0).Translate(plane.Origin.OffsetFrom(default));
        var oriented = frame.ZAxis;
        for (var i = 0; i < coordinates.Length; i++)
        {
            var sample = stations[i];
            var foot = first ? sample.FirstContact : sample.SecondContact;
            var delta = sample.Center.OffsetFrom(foot);
            if (i == 0 && delta.Dot(oriented) * offset < 0)
            {
                frame = Frame3d.FromPlane(plane.Normal.Scale(-1), 0).Translate(plane.Origin.OffsetFrom(default));
                oriented = frame.ZAxis;
            }
            // A geometrically planar spline can have a nonlinear or bounded UV chart.
            // Preserve the selected normal and use its affine plane in the exported definition.
            if (delta.Subtract(oriented.Scale(offset)).Length > _tolerance)
                return false;
            var local = frame.ToLocal(foot);
            coordinates[i] = new(local.X, local.Y);
        }
        coordinates.CopyTo(seeds);
        surface = new(frame.Origin, frame.XAxis, frame.YAxis);
        return true;
    }
}
