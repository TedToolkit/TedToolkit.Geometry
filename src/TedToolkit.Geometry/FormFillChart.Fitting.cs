// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sampled qualification and fitting loop in geom/form_fill/rechart/chart.rs and solidcore-ops/src/form_fill/rechart.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A sampled distance and its target point on the source.</summary>
/// <param name="Distance">The distance between the sample and its closest evaluated witness.</param>
/// <param name="SourcePoint">The source point available as an additional guide.</param>
public readonly record struct FormFillMiss(double Distance, Point3d SourcePoint);

/// <summary>A bidirectional sampled error measurement of a fitted atlas.</summary>
/// <param name="WorstDistance">The largest sampled distance.</param>
/// <param name="Misses">Source targets ordered from largest to smallest distance.</param>
public sealed record FormFillMeasurement(double WorstDistance, ImmutableArray<FormFillMiss> Misses);

/// <summary>Builds a candidate and its fitted charts in stable patch order from the current source guides.</summary>
/// <param name="guides">The source constraints carried into this attempt.</param>
/// <returns>The candidate and the charts to qualify geometrically.</returns>
public delegate (T Candidate, FormFillChart[] Patches) FormFillCandidateBuilder<T>(ReadOnlySpan<Point3d> guides);

public sealed partial class FormFillChart
{
    private const int MaximumGuides = 64;
    private const int MaximumFitPatches = 64;
    private const int MaximumFitTrimPoints = 16;
    private const int CheckCells = 24;
    private const int MaximumStations = 129;

    /// <summary>Evaluates the points of a seven-by-seven interior guide grid that lie inside the trim.</summary>
    /// <exception cref="ArgumentException">The trim or sampling rectangle is outside the supported dimensions.</exception>
    /// <exception cref="ArithmeticException">A retained source parameter cannot be evaluated.</exception>
    public Point3d[] GetGuides(FormFillTrim trim, Bounds2d domain)
    {
        ValidateFitTrim(trim);
        ValidateDomain(domain);
        var guides = new List<Point3d>(49);
        for (var i = 1; i < 8; i++)
        for (var j = 1; j < 8; j++)
        {
            var uv = new Point2d(domain.Min.X + domain.Width * i / 8, domain.Min.Y + domain.Height * j / 8);
            if (trim.Contains(uv))
                guides.Add(EvaluatePoint(uv));
        }
        return guides.ToArray();
    }

    /// <summary>Measures the sampled distance in both directions between the trimmed source and a fitted atlas.</summary>
    /// <remarks>The distance estimates sampled fit error. Candidate witnesses on the source must lie inside the trim.</remarks>
    /// <exception cref="ArgumentException">The trim, chart count or sampling dimensions are invalid.</exception>
    /// <exception cref="ArithmeticException">A sample or projection cannot be evaluated, or a candidate projects outside the trim.</exception>
    public FormFillMeasurement Measure(FormFillTrim trim, Bounds2d domain, ReadOnlySpan<FormFillChart> fitted)
    {
        ValidateFitTrim(trim);
        ValidateDomain(domain);
        if (fitted.Length is < 1 or > MaximumFitPatches)
            throw new ArgumentException("Supply between one and 64 fitted charts.", nameof(fitted));
        foreach (var chart in fitted)
            ArgumentNullException.ThrowIfNull(chart);

        var misses = new List<FormFillMiss>();
        var worst = 0d;
        var u = ReadStations(Surface.KnotsU, domain.Min.X, domain.Max.X);
        var v = ReadStations(Surface.KnotsV, domain.Min.Y, domain.Max.Y);
        foreach (var a in u)
        foreach (var b in v)
        {
            var uv = new Point2d(a, b);
            if (!trim.Contains(uv))
                continue;
            var point = EvaluatePoint(uv);
            var distance = double.PositiveInfinity;
            foreach (var patch in fitted)
                if (patch.TryProject(point, out var nearest))
                    distance = Math.Min(distance, nearest.Distance);
            Add(distance, point);
        }

        foreach (var patch in fitted)
        {
            var pu = ReadStations(patch.Surface.KnotsU, patch.Domain.Min.X, patch.Domain.Max.X);
            var pv = ReadStations(patch.Surface.KnotsV, patch.Domain.Min.Y, patch.Domain.Max.Y);
            foreach (var a in pu)
            foreach (var b in pv)
            {
                var point = patch.EvaluatePoint(new(a, b));
                if (!TryProject(point, out var nearest))
                    throw new ArithmeticException("A fitted sample could not be projected onto the source chart.");
                if (!trim.Contains(nearest.Parameters))
                    throw new ArithmeticException("A fitted sample projects outside the source trim.");
                Add(nearest.Distance, nearest.Point);
            }
        }

        return new(worst, [.. misses.OrderByDescending(static miss => miss.Distance)]);

        void Add(double distance, Point3d point)
        {
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The atlas sample has no finite fitted witness.");
            worst = Math.Max(worst, distance);
            misses.Add(new(distance, point));
        }
    }

    /// <summary>Tries up to three fits, adding finite source targets from the largest sampled misses.</summary>
    /// <param name="trim">The ordered source boundary.</param>
    /// <param name="tolerance">The positive fit tolerance, at most one model unit.</param>
    /// <param name="guideLimit">The maximum number of guides retained after an update, at most 64.</param>
    /// <param name="build">Builds the candidate and its fitted charts. Exceptions propagate to the caller.</param>
    /// <param name="candidate">The candidate on success.</param>
    /// <param name="sampledDistance">The distance measured on the final attempt.</param>
    /// <returns>True when a candidate's sampled distance is within tolerance.</returns>
    /// <exception cref="ArgumentException">The input trim, tolerance, or guide update is invalid.</exception>
    /// <exception cref="ArithmeticException">A candidate could not be sampled or projected.</exception>
    public bool TryFit<T>(FormFillTrim trim, double tolerance, int guideLimit, FormFillCandidateBuilder<T> build,
        [MaybeNullWhen(false)] out T candidate, out double sampledDistance)
    {
        ArgumentNullException.ThrowIfNull(build);
        if (!(tolerance > 0 && tolerance <= 1))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        ValidateFitTrim(trim);

        candidate = default;
        sampledDistance = double.PositiveInfinity;
        var guides = GetGuides(trim, trim.Domain);
        for (var round = 0; round < 3; round++)
        {
            var (result, charts) = build(guides);
            var measurement = Measure(trim, trim.Domain, charts);
            sampledDistance = measurement.WorstDistance;
            if (sampledDistance <= tolerance)
            {
                candidate = result;
                return true;
            }
            var next = AppendGuides(guides, measurement.Misses.AsSpan(), tolerance, guideLimit);
            if (next.Length == guides.Length)
                break;
            guides = next;
        }
        return false;
    }

    /// <summary>Appends distinct source targets in the supplied worst-first order until the guide limit is reached.</summary>
    /// <exception cref="ArgumentException">A buffer, tolerance or coordinate is invalid.</exception>
    public static Point3d[] AppendGuides(ReadOnlySpan<Point3d> guides, ReadOnlySpan<FormFillMiss> misses,
        double tolerance, int limit)
    {
        if (limit is < 0 or > MaximumGuides || guides.Length > limit ||
            misses.Length > (MaximumFitPatches + 1) * MaximumStations * MaximumStations)
            throw new ArgumentException("The guide buffers exceed the supported limits.");
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        foreach (var point in guides)
            if (!point.IsFinite)
                throw new ArgumentException("Guide points must be finite.", nameof(guides));
        foreach (var (distance, point) in misses)
            if (!double.IsFinite(distance) || !point.IsFinite)
                throw new ArgumentException("Misses must have finite distances and coordinates.", nameof(misses));

        var output = new List<Point3d>(limit);
        foreach (var point in guides)
            output.Add(point);
        var threshold = tolerance * 1e-4;
        foreach (var (_, point) in misses)
        {
            if (output.Count >= limit)
                break;
            var distinct = true;
            foreach (var guide in output)
                if (Math.Sqrt(guide.OffsetFrom(point).LengthSquared) <= threshold)
                {
                    distinct = false;
                    break;
                }
            if (distinct)
                output.Add(point);
        }
        return output.ToArray();
    }

    private static double[] ReadStations(ReadOnlySpan<double> knots, double start, double end)
    {
        var sites = new SortedSet<double> { start, end };
        for (var i = 0; i < CheckCells; i++)
            sites.Add(start + (end - start) * (i + .5) / CheckCells);
        for (var i = 1; i < knots.Length; i++)
        {
            var (a, b) = (knots[i - 1], knots[i]);
            var middle = a + (b - a) * .5;
            if (b > a && start < middle && middle < end)
                sites.Add(middle);
        }
        if (sites.Count > MaximumStations)
            throw new ArgumentException("The chart exceeds the station count limit.");
        return sites.ToArray();
    }

    private static void ValidateFitTrim(FormFillTrim trim)
    {
        ArgumentNullException.ThrowIfNull(trim);
        if (trim.Points.Length > MaximumFitTrimPoints)
            throw new ArgumentException("The fit supports up to 16 trim points.", nameof(trim));
    }
}
