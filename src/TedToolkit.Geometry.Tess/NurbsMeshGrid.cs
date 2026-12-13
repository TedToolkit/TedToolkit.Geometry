// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nurbs-grid-mesh/src/grid.rs and trim.rs::refine.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

/// <summary>Parameter lines placed using the directional second-derivative control net.</summary>
/// <param name="Parameters">Nondecreasing parameters, including both active endpoints.</param>
/// <param name="CappedSpans">The number of knot spans whose curvature estimate exceeded the per-span cap.</param>
public sealed record NurbsMeshGridLines(ImmutableArray<double> Parameters, int CappedSpans);

/// <summary>A tensor grid prepared for meshing a spline surface or a rectangular part of its parameter domain.</summary>
public sealed class NurbsMeshGrid
{
    internal const int MaximumGridPoints = 40_000_000;
    private const int MaximumAdaptiveGridPoints = StructuredFaceGrid.MaximumGridPoints;
    private const int MaximumRefinementRounds = 8;

    private NurbsMeshGrid(double[] u, double[] v, int cappedSpans, int refinedLines, bool refinementLimitReached,
        int pointLimit = MaximumGridPoints)
    {
        ParametersU = [.. u];
        ParametersV = [.. v];
        CappedSpans = cappedSpans;
        RefinedLines = refinedLines;
        RefinementLimitReached = refinementLimitReached;
        PointLimit = pointLimit;
    }

    internal int PointLimit { get; }

    /// <summary>Gets the increasing U grid coordinates.</summary>
    public ImmutableArray<double> ParametersU { get; }

    /// <summary>Gets the increasing V grid coordinates.</summary>
    public ImmutableArray<double> ParametersV { get; }

    /// <summary>Gets the number of initial spans whose curvature requested more subdivisions than allowed.</summary>
    public int CappedSpans { get; }

    /// <summary>Gets the number of additional lines inserted by the midpoint checks.</summary>
    public int RefinedLines { get; }

    /// <summary>Gets whether subdivision stopped before confirming the sampled criterion.</summary>
    public bool RefinementLimitReached { get; }

    /// <summary>Places grid lines from the second-derivative control polygon in one parameter direction.</summary>
    /// <param name="surface">The Cartesian or positive-weight spline surface.</param>
    /// <param name="axis">The parameter that is constant along each line.</param>
    /// <param name="chordTolerance">The positive finite model-space chord error used in the estimate.</param>
    /// <param name="maximumStep">The positive requested parameter spacing. Infinity sets no additional spacing target.</param>
    /// <param name="maximumDivisionsPerSpan">The positive cap on the number of intervals within a knot span.</param>
    /// <returns>The lines across the active domain and the curvature cap count.</returns>
    /// <remarks>On a rational surface this estimate uses the Cartesian control points. On a short span, distinct subdivisions can round to the same parameter.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An option is outside its supported range.</exception>
    /// <exception cref="InvalidOperationException">The line budget is exceeded.</exception>
    public static NurbsMeshGridLines EstimateLines(BSplineSurface surface, SurfaceParameterAxis axis,
        double chordTolerance, double maximumStep = double.PositiveInfinity, int maximumDivisionsPerSpan = 64)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        ValidateTolerance(chordTolerance);
        if (!(maximumStep > 0))
            throw new ArgumentOutOfRangeException(nameof(maximumStep));
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maximumDivisionsPerSpan);

        var (lines, capped) = Estimate(surface, axis == SurfaceParameterAxis.U, chordTolerance, maximumStep, maximumDivisionsPerSpan);
        return new([.. lines], capped);
    }

    /// <summary>Places an initial knot-span grid and refines it at edge and diagonal midpoints.</summary>
    /// <param name="surface">The Cartesian or positive-weight spline surface.</param>
    /// <param name="chordTolerance">The positive finite model-space tolerance.</param>
    /// <param name="parameterWindow">An optional ordered rectangle overlapping the active domain.
    /// The grid retains the adjacent grid lines around the intersecting part of the rectangle.</param>
    /// <param name="minimumCells">The requested minimum grid density along each dimension of the window.</param>
    /// <param name="maximumDivisionsPerSpan">The positive cap on initial subdivisions in each knot span.</param>
    /// <param name="measuredFraction">The fraction in (0, 1] of the chord tolerance used for midpoint checks.</param>
    /// <returns>A grid, with diagnostics for curvature capping and stopping limits.</returns>
    /// <remarks>Refinement splits whole columns and rows. The tolerance is checked at sample sites.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An option or parameter window is outside its supported range.</exception>
    /// <exception cref="InvalidOperationException">The initial grid exceeds the point budget.</exception>
    public static NurbsMeshGrid Create(BSplineSurface surface, double chordTolerance, Bounds2d? parameterWindow = null,
        int minimumCells = 8, int maximumDivisionsPerSpan = 64, double measuredFraction = .75)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ValidateTolerance(chordTolerance);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(minimumCells);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maximumDivisionsPerSpan);
        if (!(measuredFraction > 0 && measuredFraction <= 1))
            throw new ArgumentOutOfRangeException(nameof(measuredFraction));

        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        var window = parameterWindow ?? new(new Point2d(u0, v0), new Point2d(u1, v1));
        if (!(window.Width > 0 && double.IsFinite(window.Width) && window.Height > 0 && double.IsFinite(window.Height) &&
            window.Min.X < u1 && window.Max.X > u0 && window.Min.Y < v1 && window.Max.Y > v0))
            throw new ArgumentOutOfRangeException(nameof(parameterWindow));
        var (u, cappedU) = Estimate(surface, true, chordTolerance, window.Width / minimumCells, maximumDivisionsPerSpan);
        var (v, cappedV) = Estimate(surface, false, chordTolerance, window.Height / minimumCells, maximumDivisionsPerSpan);
        u = Clip(u, window.Min.X, window.Max.X);
        v = Clip(v, window.Min.Y, window.Max.Y);
        if ((long)u.Length * v.Length > MaximumGridPoints)
            throw new InvalidOperationException("The initial NURBS mesh grid exceeds the point budget.");
        var (refined, limited) = Refine(surface, ref u, ref v, measuredFraction * chordTolerance);
        return new(u, v, cappedU + cappedV, refined, limited);
    }

    internal static NurbsMeshGrid CreateAdaptive(BSplineSurface surface, Bounds2d window, MeshTolerance tolerance,
        double? maximumSideLength, int maximumLinesPerAxis)
    {
        var alongU = SurfaceGridSubdivision.Divide(surface, SurfaceParameterAxis.U, window, tolerance, maximumSideLength, maximumLinesPerAxis);
        var alongV = SurfaceGridSubdivision.Divide(surface, SurfaceParameterAxis.V, window, tolerance, maximumSideLength, maximumLinesPerAxis);
        var u = alongU.Parameters.ToArray();
        var v = alongV.Parameters.ToArray();
        var thinned = Thin(ref u, ref v, MaximumAdaptiveGridPoints);
        var (refined, limited) = Refine(surface, ref u, ref v, tolerance.ToOptions().ChordTolerance * .75, MaximumAdaptiveGridPoints);
        return new(u, v, cappedSpans: 0, refined, limited || thinned || alongU.ReachedLimit || alongV.ReachedLimit,
            MaximumAdaptiveGridPoints);
    }

    internal static NurbsMeshGrid CreateBoundarySampled(BSplineSurface surface, Bounds2d window, double chordHeight,
        double tangentAngleRadians, double maximumSideLength, int maximumLinesPerAxis, bool checkDiagonals)
    {
        ValidateTolerance(chordHeight);
        var first = SurfaceGridSubdivision.FindBoundarySplits(surface, SurfaceParameterAxis.U, window,
            chordHeight, tangentAngleRadians, maximumSideLength, checkDiagonals, maximumLinesPerAxis);
        var second = SurfaceGridSubdivision.FindBoundarySplits(surface, SurfaceParameterAxis.V, window,
            chordHeight, tangentAngleRadians, maximumSideLength, checkDiagonals, maximumLinesPerAxis);
        var u = first.Parameters.ToArray();
        var v = second.Parameters.ToArray();
        var thinned = Thin(ref u, ref v, MaximumAdaptiveGridPoints);
        var (refined, limited) = Refine(surface, ref u, ref v, chordHeight * .75, MaximumAdaptiveGridPoints);
        return new(u, v, cappedSpans: 0, refined, limited || thinned || first.ReachedLimit || second.ReachedLimit,
            MaximumAdaptiveGridPoints);
    }

    internal static BrepFaceGridThinning? ThinFaceGrid(ref double[] u, ref double[] v,
        int budget = StructuredFaceGrid.MaximumGridPoints)
    {
        var askedU = u.Length;
        var askedV = v.Length;
        return Thin(ref u, ref v, budget) ? new(askedU, askedV, u.Length, v.Length) : null;
    }

    // Keep both endpoints and a proportionate number of lines on each axis.
    internal static bool Thin(ref double[] u, ref double[] v, int budget)
    {
        var total = (long)u.Length * v.Length;
        if (total <= budget)
            return false;
        var cap = Math.Max(4, budget);
        var factor = Math.Sqrt(total / (double)cap);
        var keepU = Math.Min(u.Length, Math.Max(2, (int)(u.Length / factor)));
        var keepV = Math.Min(v.Length, Math.Max(2, (int)(v.Length / factor)));
        while ((long)keepU * keepV > cap)
        {
            if (keepU >= keepV && keepU > 2)
                keepU--;
            else
                keepV--;
        }
        u = Pick(u, keepU);
        v = Pick(v, keepV);
        return true;

        static double[] Pick(double[] values, int count)
        {
            if (count >= values.Length)
                return values;
            var picked = new double[count];
            for (var i = 0; i < count; i++)
                picked[i] = values[(int)((long)i * (values.Length - 1) / (count - 1))];
            return picked;
        }
    }

    private static void ValidateTolerance(double chordTolerance)
    {
        if (!(chordTolerance > 0 && double.IsFinite(chordTolerance)))
            throw new ArgumentOutOfRangeException(nameof(chordTolerance));
    }

    private static (double[] Lines, int Capped) Estimate(BSplineSurface surface, bool alongU, double tolerance,
        double maximumStep, int cap)
    {
        var (degree, count, rows) = alongU ? (surface.DegreeU, surface.ControlPointCountU, surface.ControlPointCountV)
            : (surface.DegreeV, surface.ControlPointCountV, surface.ControlPointCountU);
        var knots = alongU ? surface.KnotsU : surface.KnotsV;
        var points = surface.ControlPoints;
        var (step, across) = alongU ? (rows, 1) : (1, count);
        var curvature = degree >= 2 ? new double[count - 2] : [];
        for (var i = 0; i < curvature.Length; i++)
        {
            var d1 = knots[i + degree + 1] - knots[i + 1];
            var d2 = knots[i + degree + 2] - knots[i + 2];
            var d3 = knots[i + degree + 1] - knots[i + 2];
            if (!(d1 > 0 && d2 > 0 && d3 > 0))
                continue;
            for (var j = 0; j < rows; j++)
            {
                var index = i * step + j * across;
                var before = points[index + step].OffsetFrom(points[index]).Scale(degree).Divide(d1);
                var after = points[index + 2 * step].OffsetFrom(points[index + step]).Scale(degree).Divide(d2);
                var secondDerivative = after.Subtract(before).Scale(degree - 1).Divide(d3);
                var bound = Math.Sqrt(secondDerivative.LengthSquared);
                curvature[i] = double.MaxNumber(curvature[i], bound);
            }
        }
        var lines = new List<double>();
        var capped = 0;
        for (var span = degree; span < count; span++)
        {
            var a = knots[span];
            var width = knots[span + 1] - a;
            if (width <= 0)
                continue;
            var bound = 0d;
            if (degree >= 2)
                for (var j = span - degree; j <= span - 2; j++)
                    bound = double.MaxNumber(bound, curvature[j]);
            var forCurvature = Math.Ceiling(width * Math.Sqrt(bound / (8 * tolerance)));
            var forStep = Math.Ceiling(width / maximumStep);
            if (forCurvature > cap)
                capped++;
            var divisions = (int)Math.Min(double.MaxNumber(double.MaxNumber(forCurvature, forStep), 1), cap);
            if (divisions >= MaximumGridPoints - lines.Count)
                throw new InvalidOperationException("The NURBS mesh grid exceeds the line budget.");
            for (var i = 0; i < divisions; i++)
                lines.Add(a + width * i / divisions);
        }
        lines.Add(knots[count]);
        return ([.. lines], capped);
    }

    private static double[] Clip(double[] lines, double low, double high)
    {
        // trim.rs::clip keeps the last line at or below low and the first line at or above high.
        var start = Math.Max(0, Bound(low, includeEqual: true) - 1);
        var end = Math.Min(lines.Length - 1, Bound(high, includeEqual: false));
        return lines[start..(end + 1)];

        int Bound(double value, bool includeEqual)
        {
            var first = 0;
            var last = lines.Length;
            while (first < last)
            {
                var middle = first + (last - first) / 2;
                if (lines[middle] < value || includeEqual && lines[middle] == value)
                    first = middle + 1;
                else
                    last = middle;
            }
            return first;
        }
    }

    private static (int Added, bool Limited) Refine(BSplineSurface surface, ref double[] u, ref double[] v, double limit,
        int pointLimit = MaximumGridPoints)
    {
        var added = 0;
        for (var round = 0; round < MaximumRefinementRounds; round++)
        {
            var vSites = InterleaveMidpoints(v);
            var sampler = new SplineGridRows(surface, vSites);
            var before = new Point3d[vSites.Length];
            var middle = new Point3d[vSites.Length];
            var after = new Point3d[vSites.Length];
            var splitU = new bool[u.Length - 1];
            var splitV = new bool[v.Length - 1];
            sampler.Evaluate(u[0], before);
            for (var i = 0; i < splitU.Length; i++)
            {
                sampler.Evaluate(Midpoint(u[i], u[i + 1]), middle);
                sampler.Evaluate(u[i + 1], after);
                for (var j = 0; j < splitV.Length; j++)
                {
                    var left = j * 2;
                    var right = left + 2;
                    var center = middle[left + 1];
                    // Rust's f64::max keeps the other measurement when only one sag is NaN.
                    var sagU = double.MaxNumber(Gap(before[left], after[left], middle[left]),
                        Gap(before[right], after[right], middle[right]));
                    var sagV = double.MaxNumber(Gap(before[left], before[right], before[left + 1]),
                        Gap(after[left], after[right], after[left + 1]));
                    var diagonal = double.MaxNumber(Gap(before[left], after[right], center), Gap(after[left], before[right], center));
                    var cutU = sagU > limit;
                    var cutV = sagV > limit;
                    if (!cutU && !cutV && diagonal > limit)
                    {
                        cutU = sagU >= sagV;
                        cutV = !cutU;
                    }
                    splitU[i] |= cutU;
                    splitV[j] |= cutV;
                }
                (before, after) = (after, before);
            }
            var nextU = Split(u, splitU, out var limitedU);
            var nextV = Split(v, splitV, out var limitedV);
            var count = nextU.Length - u.Length + nextV.Length - v.Length;
            if (count == 0)
                return (added, limitedU || limitedV);
            if ((long)nextU.Length * nextV.Length > pointLimit)
                return (added, true);
            added += count;
            u = nextU;
            v = nextV;
        }
        return (added, true);
    }

    private static double[] InterleaveMidpoints(double[] lines)
    {
        var result = new double[2 * lines.Length - 1];
        for (var i = 0; i < lines.Length - 1; i++)
        {
            result[2 * i] = lines[i];
            result[2 * i + 1] = Midpoint(lines[i], lines[i + 1]);
        }
        result[^1] = lines[^1];
        return result;
    }

    private static double[] Split(double[] lines, bool[] split, out bool limited)
    {
        limited = false;
        if (!split.Contains(true))
            return lines;
        var result = new List<double>(lines.Length);
        for (var i = 0; i < split.Length; i++)
        {
            result.Add(lines[i]);
            if (!split[i])
                continue;
            var mid = Midpoint(lines[i], lines[i + 1]);
            if (mid > lines[i] && mid < lines[i + 1])
                result.Add(mid);
            else
                limited = true;
        }
        result.Add(lines[^1]);
        return [.. result];
    }

    private static double Midpoint(double a, double b) => a + (b - a) * .5;

    private static double Gap(Point3d a, Point3d b, Point3d sample) =>
        Math.Sqrt(a.Along(b.OffsetFrom(a), .5).OffsetFrom(sample).LengthSquared);
}
