// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts find_tessellation_splits in SolidCore's surface/surface/p9.rs.

namespace TedToolkit.Geometry.Tess;

public static partial class SurfaceGridSubdivision
{
    private const int MaximumBoundaryLines = 1_000_000;

    /// <summary>Chooses grid lines by sampling the opposite sides of a surface chart.</summary>
    /// <param name="surface">The evaluated surface.</param>
    /// <param name="axis">The coordinate that increases over the returned parameters.</param>
    /// <param name="domain">The finite, positive-area window to subdivide.</param>
    /// <param name="chordHeight">The absolute sampled sag. Zero disables this criterion.</param>
    /// <param name="tangentAngleRadians">The angle between curve tangents, in [0, π]. Zero disables it.</param>
    /// <param name="maximumSideLength">The requested model-space side length. Zero skips the length-based sampling pass.</param>
    /// <param name="checkDiagonals">Whether to examine diagonal traces when both side samples are straight or unavailable.</param>
    /// <param name="maximumLines">The available line budget, including both endpoints.</param>
    /// <returns>The ordered parameter lines and whether a curve sample or the output reached a limit.</returns>
    /// <remarks>Straight or collapsed sides fall back to the interior isocurves at 40% and 60% of the other axis.
    /// The length pass uses approximately even chords on the longest sampled isocurve.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The axis, window, criteria, or line budget is invalid.</exception>
    /// <exception cref="ArithmeticException">The length-based subdivision exceeds the line budget or cannot be represented.</exception>
    public static SurfaceGridLines FindBoundarySplits(ISurface3d surface, SurfaceParameterAxis axis, Bounds2d domain,
        double chordHeight, double tangentAngleRadians = 0, double maximumSideLength = 0, bool checkDiagonals = true,
        int maximumLines = DefaultMaximumLines)
    {
        ArgumentNullException.ThrowIfNull(surface);
        SurfaceIsoBoundaries.ValidateRectangle(axis, domain);
        if (!(chordHeight >= 0 && double.IsFinite(chordHeight)))
            throw new ArgumentOutOfRangeException(nameof(chordHeight));
        if (!(tangentAngleRadians >= 0 && tangentAngleRadians <= Math.PI))
            throw new ArgumentOutOfRangeException(nameof(tangentAngleRadians));
        if (!(maximumSideLength >= 0 && double.IsFinite(maximumSideLength)))
            throw new ArgumentOutOfRangeException(nameof(maximumSideLength));
        if (maximumLines is < 2 or > MaximumBoundaryLines)
            throw new ArgumentOutOfRangeException(nameof(maximumLines));

        var alongU = axis == SurfaceParameterAxis.U;
        var interval = alongU ? domain.U : domain.V;
        var options = new CurveTessellationOptions(chordHeight, tangentAngleRadians, SegmentBudget: maximumLines - 1);
        var anchors = maximumSideLength > 0 ? FindLengthAnchors(surface, alongU, domain, maximumSideLength, maximumLines)
            : [interval.Min, interval.Max];
        if (chordHeight == 0 && tangentAngleRadians == 0)
            return new([.. anchors], false);

        var lines = new SortedSet<double>(anchors);
        var limited = false;
        for (var i = 1; i < anchors.Length; i++)
        {
            var span = new ParameterInterval(anchors[i - 1], anchors[i]);
            var window = alongU ? domain.WithU(span) : domain.WithV(span);
            var (one, two, incomplete) = FindCurvatureSplits(surface, alongU, window, options, checkDiagonals);
            limited |= incomplete;
            foreach (var parameter in one.Concat(two))
            {
                // Keep all spacing anchors if the angular and chord checks ask for more lines than fit.
                if (lines.Count == maximumLines && !lines.Contains(parameter))
                    return new([.. lines], true);
                lines.Add(parameter);
            }
        }
        return new([.. lines], limited);
    }

    private static double[] FindLengthAnchors(ISurface3d surface, bool alongU, Bounds2d domain, double limit, int maxLines)
    {
        var along = alongU ? domain.U : domain.V;
        var fixedRange = alongU ? domain.V : domain.U;
        var fixedAxis = alongU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        ICurve3d? longest = null;
        var maximum = 0d;
        var lastLength = 0d;
        for (var i = 0; i <= 5; i++)
        {
            var curve = SurfaceIsoBoundaries.CreateSection(surface, fixedAxis, fixedRange.Evaluate(i / 5d), along,
                i == 5 ? SplineKnotSide.Left : SplineKnotSide.Right);
            var length = CurveLength.MeasureChords(along, 30, curve.Evaluate, SplineKnotSide.Left);
            if (length <= 1e-12)
                continue;
            lastLength = length;
            if (length > maximum)
            {
                maximum = length;
                longest = curve;
            }
        }

        var count = Math.Floor(maximum / limit) + 1;
        if (count >= maxLines)
            throw new ArithmeticException("The length criterion exceeds the surface line budget.");
        if (longest is null || count < 2)
            return [along.Min, along.Max];
        var (samples, _) = SplineChordSampling.Sample(along.Min, along.Max, along.Min, along.Max,
            (int)count, lastLength / 1000, longest.Evaluate);
        return Array.ConvertAll(samples, sample => sample.Parameter);
    }

    private static (double[] First, double[] Second, bool Incomplete) FindCurvatureSplits(ISurface3d surface, bool alongU,
        Bounds2d domain, CurveTessellationOptions options, bool diagonals)
    {
        var along = alongU ? domain.U : domain.V;
        var fixedRange = alongU ? domain.V : domain.U;
        var fixedAxis = alongU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var linearTolerance = options.ChordHeight > 0 ? options.ChordHeight / 10 : 1e-6;
        var first = SampleSide(fixedRange.Min, .4, SplineKnotSide.Right);
        var second = SampleSide(fixedRange.Max, .6, SplineKnotSide.Left);
        var incomplete = first.Failed || second.Failed;
        if (diagonals && (first.Linear && second.Linear || first.Failed && second.Failed))
        {
            first = SampleDiagonal(domain.Min, domain.Max);
            second = SampleDiagonal(new(domain.Min.X, domain.Max.Y), new(domain.Max.X, domain.Min.Y));
            incomplete = first.Failed || second.Failed;
        }
        return (first.Parameters, second.Parameters, incomplete);

        SideSamples SampleSide(double value, double fallback, SplineKnotSide side)
        {
            var boundary = SurfaceIsoBoundaries.CreateSection(surface, fixedAxis, value, along, side);
            if (!IsStraight(boundary, along, linearTolerance))
            {
                var samples = SampleCurve(boundary, along, options);
                if (!samples.Failed)
                    return samples;
            }
            var interior = SurfaceIsoBoundaries.CreateSection(surface, fixedAxis, fixedRange.Evaluate(fallback), along, side);
            return IsStraight(interior, along, linearTolerance) ? new([], true, false) : SampleCurve(interior, along, options);
        }

        SideSamples SampleDiagonal(Point2d start, Point2d end)
        {
            var range = new ParameterInterval(0, 1);
            var path = surface is BSplineSurface spline
                ? (ICurve3d)new CurveOnSurface(spline, new LineSegment3d(new(start.X, start.Y, 0), new(end.X, end.Y, 0)).ToBSplineCurve(), domain)
                : new SurfaceParameterLine3d(surface, start, end, range);
            var samples = SampleCurve(path, range, options);
            var a = alongU ? start.X : start.Y;
            var b = alongU ? end.X : end.Y;
            return samples with { Parameters = Array.ConvertAll(samples.Parameters, value => double.Lerp(a, b, value)) };
        }
    }

    private static SideSamples SampleCurve(ICurve3d curve, ParameterInterval interval, CurveTessellationOptions options)
    {
        try
        {
            var samples = curve.Tessellate(options, interval);
            return new(Array.ConvertAll(samples, sample => sample.Parameter), false, false);
        }
        catch (ArithmeticException)
        {
            return new([], false, true);
        }
    }

    private static bool IsStraight(ICurve3d curve, ParameterInterval interval, double tolerance)
    {
        if (curve is BSplineCurve spline && spline.TryReadOffsetLine(tolerance, out _))
            return true;
        var origin = curve.Evaluate(interval.Min);
        var line = curve.Evaluate(interval.Max, SplineKnotSide.Left).OffsetFrom(origin);
        var linear = line.TryGetLengthAndDirection(out var length, out var direction);
        for (var i = 1; i < 16; i++)
        {
            var offset = curve.Evaluate(interval.Evaluate(i / 16d)).OffsetFrom(origin);
            if (!linear)
            {
                if (offset.Length > tolerance)
                    return false;
                continue;
            }
            var projection = offset.Dot(direction);
            if (projection < -tolerance || projection > length + tolerance || offset.Cross(direction).Length > tolerance)
                return false;
        }
        return true;
    }

    private readonly record struct SideSamples(double[] Parameters, bool Linear, bool Failed);
}
