// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/uv.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

/// <summary>The parameter lines prepared for one direction of a surface grid.</summary>
/// <param name="Parameters">Increasing lines including the exact endpoints and all requested anchors.</param>
/// <param name="ReachedLimit">Whether a line, depth, or precision limit stopped a requested split.</param>
public sealed record SurfaceGridLines(ImmutableArray<double> Parameters, bool ReachedLimit);

/// <summary>Prepares surface parameter lines from sampled chord error, side length, and normal variation.</summary>
public static partial class SurfaceGridSubdivision
{
    private const double QuarterTurn = (Math.PI / 2) * (1 + 1e-9);
    private const int MaximumDepth = 20;
    private const int AcrossCount = 5;
    internal const int DefaultMaximumLines = 8192;

    /// <summary>Subdivides one chart axis and preserves the supplied anchors as grid lines.</summary>
    /// <param name="surface">The surface evaluated in the supplied parameter rectangle.</param>
    /// <param name="axis">The direction along which to divide.</param>
    /// <param name="domain">The finite positive-area rectangle used to sample the surface.</param>
    /// <param name="tolerance">The requested chord and optional normal-turn limits.</param>
    /// <param name="maximumSideLength">The optional positive finite spatial chord length.</param>
    /// <param name="maximumLines">The maximum number of output lines, including endpoints and anchors.</param>
    /// <param name="anchors">Strictly increasing interior parameters already required by the boundary.</param>
    /// <returns>The prepared lines and whether subdivision hit a limit.</returns>
    /// <remarks>Each interval is sampled on five evenly spaced isocurves. Adjacent intervals share
    /// the endpoint samples of their common line. An unmeasurable endpoint contributes no refinement
    /// request from that isocurve.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The domain, axis, length, or line count is invalid.</exception>
    /// <exception cref="ArgumentException">Anchors are out of range or out of order.</exception>
    public static SurfaceGridLines Divide(ISurface3d surface, SurfaceParameterAxis axis, Bounds2d domain,
        MeshTolerance tolerance, double? maximumSideLength = null, int maximumLines = DefaultMaximumLines,
        ReadOnlySpan<double> anchors = default)
    {
        var lines = Split(surface, axis, domain, tolerance, maximumSideLength, maximumLines, anchors,
            faceLayout: false, out var limited);
        return new(lines.ToImmutable(), limited);
    }

    // mesher/uv.rs::split budgets intervals for a face layout. Existing boundary
    // lines survive even if they alone exhaust the budget. The face sag pass
    // measures the retained layout, including spans accepted at the depth cap.
    internal static double[]? DivideForFace(ISurface3d surface, SurfaceParameterAxis axis, Bounds2d domain,
        MeshTolerance tolerance, double? maximumSideLength = null, int maximumIntervals = DefaultMaximumLines,
        ReadOnlySpan<double> anchors = default)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maximumIntervals);
        var lines = Split(surface, axis, domain, tolerance, maximumSideLength, Math.Max(2, maximumIntervals),
            anchors, faceLayout: true, out var precisionLimit);
        return precisionLimit ? null : lines.ToArray();
    }

    private static ImmutableArray<double>.Builder Split(ISurface3d surface, SurfaceParameterAxis axis, Bounds2d domain,
        MeshTolerance tolerance, double? maximumSideLength, int maximumLines, ReadOnlySpan<double> anchors,
        bool faceLayout, out bool limited)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        if (!faceLayout && (maximumLines < 2 || maximumLines - 2 < anchors.Length))
            throw new ArgumentOutOfRangeException(nameof(maximumLines));
        var maximumIntervals = faceLayout ? maximumLines : maximumLines - 1;
        var rules = ToRules(tolerance, maximumSideLength);

        var alongU = axis == SurfaceParameterAxis.U;
        var range = alongU ? domain.U : domain.V;
        var across = alongU ? domain.V : domain.U;
        var previous = range.Min;
        foreach (var anchor in anchors)
        {
            if (!(previous < anchor && anchor < range.Max))
                throw new ArgumentException("Anchors must be distinct, increasing, and inside the interval.", nameof(anchors));
            previous = anchor;
        }

        // Visit one anchor span at a time. Only the left line and one pending right
        // line per bisection level need their samples, even with many anchors.
        var pending = new DivisionLine[MaximumDepth + 1];
        var left = new DivisionLine();
        left.Reset(range.Min, 0);
        var accepted = ImmutableArray.CreateBuilder<double>();
        accepted.Add(range.Min);
        limited = false;
        for (var span = 0; span <= anchors.Length; span++)
        {
            var later = anchors.Length - span;
            var top = 0;
            (pending[top] ??= new()).Reset(later == 0 ? range.Max : anchors[span], 0);
            while (top >= 0)
            {
                var right = pending[top];
                // The current right line has been popped. Reserve the remaining
                // stack and all later anchor spans. Only the public line API
                // still probes a capped span to report an unmet split request.
                var capped = right.Depth >= MaximumDepth || (long)accepted.Count + top + later >= maximumIntervals;
                if ((!faceLayout || !capped) && !FineOnIsocurves(left, right))
                {
                    var middle = Midpoint(left.Parameter, right.Parameter);
                    if (!capped && left.Parameter < middle && middle < right.Parameter)
                    {
                        right.Depth++;
                        top++;
                        (pending[top] ??= new()).Reset(middle, right.Depth);
                        continue;
                    }
                    limited = true;
                }
                accepted.Add(right.Parameter);
                pending[top--] = left;
                left = right;
            }
        }
        return accepted;

        bool FineOnIsocurves(DivisionLine from, DivisionLine to)
        {
            var a = from.Parameter;
            var b = to.Parameter;
            for (var i = 0; i < AcrossCount; i++)
            {
                var station = across.Evaluate((double)i / (AcrossCount - 1));
                Point2d At(double coordinate) => alongU ? new(coordinate, station) : new(station, coordinate);
                var start = At(a);
                var end = At(b);
                var atStart = from.ReadAt(i, surface, start);
                var atEnd = to.ReadAt(i, surface, end);
                if (atStart is not { } first || atEnd is not { } last)
                    continue;
                if (last.Point.OffsetFrom(first.Point).Length > rules.MaximumLength * (1 + 1e-9))
                    return false;

                var middle = Read(surface, At(Midpoint(a, b)));
                var sag = Sag(middle, first.Point, last.Point);
                if (sag > rules.Chord)
                    return false;
                for (var quarter = 1; quarter <= 3; quarter += 2)
                {
                    var sample = Read(surface, At(a + (b - a) * (quarter * .25)));
                    sag = Math.Max(sag, Sag(sample, first.Point, last.Point));
                    if (sag > rules.Chord)
                        return false;
                }
                if (middle is { } mid && TurnsBeyondQuarter(first.Point, mid.Point, last.Point, rules.Chord))
                    return false;
                if (ExceedsNormalTurn(surface, rules, sag, start, end, first, last))
                    return false;
            }
            return true;
        }
    }

    // The mask distinguishes an unavailable sample from one we have not asked for.
    private sealed class DivisionLine
    {
        private readonly Sample?[] _samples = new Sample?[AcrossCount];
        private int _read;
        internal double Parameter { get; private set; }
        internal int Depth { get; set; }

        internal void Reset(double parameter, int depth)
        {
            Parameter = parameter;
            Depth = depth;
            _read = 0;
        }

        internal Sample? ReadAt(int index, ISurface3d surface, Point2d uv)
        {
            var flag = 1 << index;
            if ((_read & flag) == 0)
            {
                _samples[index] = Read(surface, uv);
                _read |= flag;
            }
            return _samples[index];
        }
    }

    private static bool TurnsBeyondQuarter(Point3d start, Point3d middle, Point3d end, double chordTolerance)
    {
        var reach = Math.Max(middle.OffsetFrom(start).Length, end.OffsetFrom(middle).Length);
        return reach > 1e-6 * chordTolerance && AdaptiveEdgeSampling.Turn(start, middle, end) > QuarterTurn;
    }

    /// <summary>Tests the measured chord length, midpoint error, and normal turn of an arbitrary chart segment.</summary>
    /// <remarks>A missing endpoint contributes no refinement request. A vanishing endpoint normal is sampled just inside the segment.</remarks>
    /// <returns>True when the measurements do not request another split.</returns>
    public static bool IsSegmentFine(ISurface3d surface, Point2d start, Point2d end, MeshTolerance tolerance,
        double? maximumSideLength = null)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!start.IsFinite || !end.IsFinite)
            throw new ArgumentException("A surface segment needs finite parameters.");
        var rules = ToRules(tolerance, maximumSideLength);
        if (Read(surface, start) is not { } first || Read(surface, end) is not { } last)
            return true;
        if (last.Point.OffsetFrom(first.Point).Length > rules.MaximumLength * (1 + 1e-9))
            return false;
        var middle = Read(surface, new(Midpoint(start.X, end.X), Midpoint(start.Y, end.Y)));
        var sag = middle is { } point ? point.Point.OffsetFrom(first.Point.Midpoint(last.Point)).Length : 0;
        return sag <= rules.Chord && !ExceedsNormalTurn(surface, rules, sag, start, end, first, last);
    }

    private static bool ExceedsNormalTurn(ISurface3d surface, Rules rules, double sag,
        Point2d start, Point2d end, Sample first, Sample last)
    {
        if (rules.Angle is not { } limit || sag <= rules.Chord * .001)
            return false;
        var a = first.Normal ?? Read(surface, start.Along(end.OffsetFrom(start), 1e-4))?.Normal;
        var b = last.Normal ?? Read(surface, end.Along(start.OffsetFrom(end), 1e-4))?.Normal;
        return a.HasValue && b.HasValue && a.Value.AngleTo(b.Value) > limit;
    }

    private static Sample? Read(ISurface3d surface, Point2d uv)
    {
        try
        {
            var (point, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            if (!point.IsFinite)
                return null;
            var normal = du.Cross(dv);
            return new(point, normal.TryGetLengthAndDirection(out var length, out var unit) && length > 1e-9 ? unit : null);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
        {
            return null;
        }
    }

    private static double Sag(Sample? sample, Point3d start, Point3d end)
    {
        if (sample is not { } actual)
            return 0;
        var chord = end.OffsetFrom(start);
        var offset = actual.Point.OffsetFrom(start);
        if (!chord.TryGetLengthAndDirection(out var length, out var unit))
            return offset.Length;
        return offset.Subtract(unit.Scale(Math.Clamp(offset.Dot(unit), 0, length))).Length;
    }

    private static Rules ToRules(MeshTolerance tolerance, double? maximumSideLength)
    {
        if (maximumSideLength is { } length && (!(length > 0) || !double.IsFinite(length)))
            throw new ArgumentOutOfRangeException(nameof(maximumSideLength));
        var options = tolerance.ToOptions();
        return new(options.ChordTolerance, maximumSideLength ?? double.PositiveInfinity, options.FacetAngleRadians);
    }

    private static double Midpoint(double a, double b) => a * .5 + b * .5;

    private readonly record struct Sample(Point3d Point, Vector3d? Normal);
    private readonly record struct Rules(double Chord, double MaximumLength, double? Angle);
}
