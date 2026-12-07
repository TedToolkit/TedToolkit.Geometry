// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's hatch.rs and hatch/generate.rs.

using System.Collections.Immutable;
using System.Numerics;

namespace TedToolkit.Geometry;

/// <summary>A family of parallel hatch lines with an optional repeating dash cycle.</summary>
/// <param name="AngleRadians">The direction of a stroke, in radians from the positive X axis.</param>
/// <param name="Origin">The origin of line and dash indexing.</param>
/// <param name="TangentialStep">The change in dash phase between successive lines.</param>
/// <param name="NormalStep">The signed spacing along the left normal of the stroke direction.</param>
/// <param name="Dashes">Positive strokes, negative gaps, and zero-length dot tokens. An empty cycle produces continuous strokes.</param>
public readonly record struct HatchLineFamily(double AngleRadians, Point2d Origin, double TangentialStep,
    double NormalStep, ImmutableArray<double> Dashes = default)
{
    internal void Validate()
    {
        if (!(Math.Abs(AngleRadians) <= 1e6 && HatchLimits.IsCoordinate(Origin) &&
              HatchLimits.IsCoordinate(TangentialStep) && HatchLimits.IsCoordinate(NormalStep)) || NormalStep == 0)
            throw new ArgumentException("A hatch family requires a finite supported frame and nonzero spacing.");
        if (Dashes.IsDefaultOrEmpty)
            return;
        if (Dashes.Length > 6)
            throw new ArgumentException("A hatch cycle supports up to six dash tokens.");
        var hasLength = false;
        foreach (var dash in Dashes)
        {
            if (!HatchLimits.IsCoordinate(dash))
                throw new ArgumentException("A dash length exceeds the supported range.");
            hasLength |= dash != 0;
        }
        if (!hasLength)
            throw new ArgumentException("A hatch cycle requires a positive period.");
    }
}

/// <summary>A bounded region supported by planar hatching.</summary>
public abstract record HatchRegion;

/// <summary>A simple polygon with optional disjoint interior holes.</summary>
/// <param name="Outer">The cyclic outer vertices. The last vertex is connected to the first.</param>
/// <param name="Holes">The cyclic vertices of each hole. Winding is independent of the outer boundary.</param>
public sealed record PolygonHatchRegion(ImmutableArray<Point2d> Outer,
    ImmutableArray<ImmutableArray<Point2d>> Holes = default) : HatchRegion;

/// <summary>A disk or concentric annulus.</summary>
/// <param name="Center">The shared center.</param>
/// <param name="Radius">The outer radius.</param>
/// <param name="InnerRadius">The radius of the optional hole.</param>
public sealed record CircularHatchRegion(Point2d Center, double Radius, double? InnerRadius = null) : HatchRegion;

/// <summary>The geometry of a generated hatch mark.</summary>
public enum HatchMarkKind
{
    /// <summary>A positive-length stroke.</summary>
    Line,
    /// <summary>A point mark.</summary>
    Dot,
}

/// <summary>A clipped stroke or a point with identical start and end coordinates.</summary>
public readonly record struct HatchMark(HatchMarkKind Kind, Point2d Start, Point2d End);

/// <summary>Expands planar hatch line families into bounded geometric marks.</summary>
public static partial class PlanarHatching
{
    private const long MaximumIndex = 1L << 52;

    /// <summary>Generates complete hatch marks clipped to the given region.</summary>
    /// <remarks>All lengths use the same coordinate units. Output follows family order, signed line index,
    /// and dash cycles within each interior span. Dots require strict interior membership.</remarks>
    /// <exception cref="ArgumentException">A pattern family or region is outside the supported input domain.</exception>
    /// <exception cref="ArithmeticException">Contact or positive progress cannot be resolved in double precision.</exception>
    /// <exception cref="InvalidOperationException">Expansion exceeds a geometry or work limit.</exception>
    public static ImmutableArray<HatchMark> Generate(HatchRegion region, ReadOnlySpan<HatchLineFamily> families)
    {
        ArgumentNullException.ThrowIfNull(region);
        if (families.IsEmpty)
            throw new ArgumentException("A pattern requires between one and 64 line families.", nameof(families));
        ValidateFamilies(families);
        return GenerateCore(region, families);
    }

    private static ImmutableArray<HatchMark> GenerateCore(HatchRegion region, ReadOnlySpan<HatchLineFamily> families)
    {
        var limits = new HatchLimits();
        var clipper = new HatchClipper(region, limits);
        var marks = ImmutableArray.CreateBuilder<HatchMark>();
        foreach (var family in families)
        {
            var frame = new HatchFrame(family);
            var prepared = clipper.Project(frame);
            var a = prepared.Low / family.NormalStep;
            var b = prepared.High / family.NormalStep;
            var first = CheckIndex(Math.Floor(Math.Min(a, b)) - 1);
            var last = CheckIndex(Math.Ceiling(Math.Max(a, b)) + 1);
            limits.Lines(last - first + 1);
            var cycle = new DashCycle(family.Dashes);
            var spacing = HatchDyadic.FromDouble(family.NormalStep);
            var step = HatchDyadic.FromDouble(family.TangentialStep);
            var previous = family.NormalStep > 0 ? double.NegativeInfinity : double.PositiveInfinity;
            for (var k = first; k <= last; k++)
            {
                limits.Work();
                var offset = spacing.Multiply(k).ToParameter();
                if (family.NormalStep > 0 ? offset.Nearest <= previous : offset.Nearest >= previous)
                    throw new ArithmeticException("The normal spacing loses numeric progress.");
                previous = offset.Nearest;
                var spans = prepared.Clip(offset.Bound);
                if (spans.Count == 0)
                    continue;
                var phase = cycle.IsEmpty ? default : step.Multiply(k);
                foreach (var span in spans)
                {
                    limits.Work();
                    if (cycle.IsEmpty)
                        AddLine(frame, offset.Nearest, span.Start.Middle, span.End.Middle, limits, marks);
                    else
                        cycle.Expand(span, phase, frame, offset.Nearest, limits, marks);
                }
            }
        }
        return marks.ToImmutable();
    }

    /// <summary>Creates a filled disk when both sides of the given diameter are representable at the center.</summary>
    public static CircularHatchRegion? CreateDotRegion(Point2d center, double diameter)
    {
        var radius = diameter * .5;
        if (!(double.IsFinite(center.X) && double.IsFinite(center.Y) && double.IsFinite(radius) && radius > 0 &&
              center.X + radius > center.X && center.X - radius < center.X &&
              center.Y + radius > center.Y && center.Y - radius < center.Y))
            return null;
        return new CircularHatchRegion(center, radius);
    }

    private static long CheckIndex(double index) => Math.Abs(index) <= MaximumIndex
        ? (long)index : throw new ArithmeticException("A hatch line index exceeds the representable range.");

    private static long CheckIndex(BigInteger index) => BigInteger.Abs(index) <= MaximumIndex
        ? (long)index : throw new ArithmeticException("A hatch dash index exceeds the representable range.");

    private static void AddLine(HatchFrame frame, double offset, double start, double end, HatchLimits limits,
        ImmutableArray<HatchMark>.Builder marks)
    {
        var a = frame.Point(offset, start);
        var b = frame.Point(offset, end);
        if (!(start < end && b.OffsetFrom(a).Dot(frame.Tangent) > 0))
            throw new ArithmeticException("A hatch stroke loses directional progress.");
        limits.Mark();
        marks.Add(new(HatchMarkKind.Line, a, b));
    }

    private readonly record struct DashEntry(HatchDyadic Start, HatchDyadic End, double Value);

    private sealed class DashCycle
    {
        private readonly DashEntry[] _entries;
        private readonly HatchDyadic _period;

        internal DashCycle(ImmutableArray<double> dashes)
        {
            _entries = new DashEntry[dashes.IsDefault ? 0 : dashes.Length];
            for (var i = 0; i < _entries.Length; i++)
            {
                var value = dashes[i];
                var end = _period + HatchDyadic.FromDouble(Math.Abs(value));
                _entries[i] = new(_period, end, value);
                _period = end;
            }
        }

        internal bool IsEmpty => _entries.Length == 0;

        internal void Expand(HatchSpan span, HatchDyadic phase, HatchFrame frame, double offset, HatchLimits limits,
            ImmutableArray<HatchMark>.Builder marks)
        {
            var first = CheckIndex((HatchDyadic.FromDouble(span.Start.Low) - phase).FloorRatio(_period) - 1);
            var last = CheckIndex((HatchDyadic.FromDouble(span.End.High) - phase).FloorRatio(_period) + 1);
            limits.DashVisits((last - first + 1) * _entries.Length);
            var cycle = phase + _period.Multiply(first);
            for (var j = first; j <= last; j++)
            {
                var next = phase + _period.Multiply(j + 1);
                if (next.ToParameter().Nearest <= cycle.ToParameter().Nearest)
                    throw new ArithmeticException("The hatch dash cycle loses numeric progress.");
                foreach (var entry in _entries)
                {
                    var a = Position(entry.Start, cycle, next);
                    if (entry.Value == 0)
                    {
                        limits.Work(8);
                        if (span.ContainsDot(a.Bound))
                        {
                            var point = frame.Point(offset, a.Nearest);
                            limits.Mark();
                            marks.Add(new(HatchMarkKind.Dot, point, point));
                        }
                        continue;
                    }
                    var b = Position(entry.End, cycle, next);
                    if (a.Nearest >= b.Nearest)
                        throw new ArithmeticException("A hatch dash or gap loses numeric progress.");
                    limits.Work(14);
                    if (entry.Value > 0 && span.TryClipDash(a, b, out var start, out var end))
                        AddLine(frame, offset, start, end, limits, marks);
                }
                cycle = next;
            }
        }

        private HatchParameter Position(HatchDyadic prefix, HatchDyadic start, HatchDyadic end) =>
            (prefix == _period ? end : start + prefix).ToParameter();
    }
}

internal sealed class HatchLimits
{
    internal const int MaximumPieces = 8192;
    private const double MaximumCoordinate = 1e5;
    private int _work = 2_000_000;
    private int _events = 65_536;
    private int _lines = 10_000;
    private int _dashVisits = 200_000;
    private int _marks = 40_000;

    internal static bool IsCoordinate(double value) => Math.Abs(value) <= MaximumCoordinate;
    internal static bool IsCoordinate(Point2d point) => IsCoordinate(point.X) && IsCoordinate(point.Y);

    internal void Work(int count = 1) => Consume(ref _work, count, "work");
    internal void Event() => Consume(ref _events, 1, "contact");
    internal void Lines(long count) => Consume(ref _lines, count, "candidate line");
    internal void DashVisits(long count) => Consume(ref _dashVisits, count, "dash visit");
    internal void Mark() => Consume(ref _marks, 1, "mark");

    private static void Consume(ref int remaining, long count, string limit)
    {
        if (count < 0 || count > remaining)
            throw new InvalidOperationException($"Hatch expansion exceeds the {limit} limit.");
        remaining -= (int)count;
    }
}
