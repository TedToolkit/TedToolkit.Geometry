// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/drawing_break/mod.rs and placed.rs::keeps_direction.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Two cut coordinates along the normal in model units and the retained gap along the axis on paper.</summary>
public readonly record struct DrawingBreakBand(double Start, double End, double GapMillimeters);

/// <summary>Shortens a scaled drawing along one axis across parallel breaks. Measure dimensions on the original model.</summary>
public sealed class DrawingBreakMap
{
    private const double Epsilon = 1e-9;
    private const double ModelLimit = 1e9;
    private const double Roundoff = 16 * 2.2204460492503131e-16;
    private readonly Vector2d _normal;
    private readonly Vector2d _axis;
    private readonly double _projection;
    private readonly double _scale;
    private readonly double _paperTolerance;
    private readonly double _paperLimit;
    private readonly DrawingBreakBand[] _bands;

    /// <summary>Creates a map from model coordinates to paper millimeters.</summary>
    /// <param name="lineAngleRadians">Direction of the parallel cut lines in the model plane.</param>
    /// <param name="shorteningAxis">Direction in which to translate retained pieces.</param>
    /// <param name="scale">Paper millimeters per model unit.</param>
    /// <param name="bands">Up to 64 disjoint spans. The side with lower normal coordinates stays fixed.</param>
    /// <param name="paperLimit">Maximum absolute local paper coordinate in millimeters.</param>
    /// <exception cref="ArgumentException">Incompatible axes, invalid dimensions or indistinguishable cuts.</exception>
    public DrawingBreakMap(double lineAngleRadians, Vector2d shorteningAxis, double scale,
        ReadOnlySpan<DrawingBreakBand> bands, double paperLimit)
    {
        CheckScale(scale);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(paperLimit);
        if (!double.IsFinite(paperLimit))
            throw new ArgumentOutOfRangeException(nameof(paperLimit));
        if (!(Math.Abs(lineAngleRadians) <= 1e6))
            throw new ArgumentOutOfRangeException(nameof(lineAngleRadians));
        if (bands.Length > 64)
            throw new ArgumentOutOfRangeException(nameof(bands));

        var length = double.Hypot(shorteningAxis.X, shorteningAxis.Y);
        if (!double.IsFinite(length) || length <= Epsilon)
            throw new ArgumentException("The shortening axis needs a finite length greater than 1e-9.", nameof(shorteningAxis));
        _axis = shorteningAxis * (1 / length);
        var (sin, cos) = Math.SinCos(lineAngleRadians);
        _normal = new(-sin, cos);
        _projection = _normal.Dot(_axis);
        if (Math.Abs(_projection) < 1e-6)
            throw new ArgumentException("The shortening axis must cross the break lines.", nameof(shorteningAxis));

        _scale = scale;
        _paperLimit = paperLimit;
        _bands = new DrawingBreakBand[bands.Length];
        for (var i = 0; i < bands.Length; i++)
        {
            var (a, b, gap) = bands[i];
            var start = Math.Min(a, b);
            var end = Math.Max(a, b);
            if (!(Math.Abs(a) <= ModelLimit && Math.Abs(b) <= ModelLimit) || end - start <= Epsilon ||
                !(gap > Epsilon && gap <= paperLimit) || gap * Math.Abs(_projection) >= (end - start) * scale)
                throw new ArgumentException("Each span must remove more paper than its positive gap.", nameof(bands));
            _bands[i] = new(start, end, gap);
        }

        Array.Sort(_bands, static (a, b) => a.Start.CompareTo(b.Start));
        var extent = paperLimit;
        var removed = 0d;
        foreach (var band in _bands)
        {
            removed += RemovedNormal(band);
            extent = Math.Max(extent, Math.Max(Math.Abs(band.Start) * scale, Math.Abs(band.End) * scale));
        }

        ShorteningMillimeters = removed / Math.Abs(_projection);
        _paperTolerance = Roundoff * (extent + ShorteningMillimeters);
        var modelBudget = 4 * (_paperTolerance / scale);
        for (var i = 0; i < _bands.Length; i++)
        {
            var band = _bands[i];
            if (band.End - band.Start <= modelBudget ||
                (i > 0 && band.Start - _bands[i - 1].End <= modelBudget) ||
                band.GapMillimeters * Math.Abs(_projection) <= 4 * _paperTolerance)
                throw new ArgumentException("Breaks must leave distinguishable spans and paper gaps.", nameof(bands));
        }
    }

    /// <summary>Total paper distance removed along the shortening axis.</summary>
    public double ShorteningMillimeters { get; }

    /// <summary>Maps a model point to local paper coordinates. Returns false in a removed span.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The model or mapped coordinates exceed the map limits.</exception>
    public bool TryMapToPaper(Point2d point, out Point2d paper)
    {
        CheckPoint(point, ModelLimit);
        if (!TryShift(point.OffsetFrom(default).Dot(_normal), out var shift))
        {
            paper = default;
            return false;
        }
        paper = Translate(point, shift);
        return true;
    }

    /// <summary>Recovers a model point from local paper coordinates. Returns false inside an empty gap.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The paper or recovered coordinates exceed the map limits.</exception>
    public bool TryMapToModel(Point2d paper, out Point2d model)
    {
        CheckPoint(paper, _paperLimit);
        var coordinate = paper.OffsetFrom(default).Dot(_normal);
        var shift = 0d;
        foreach (var band in _bands)
        {
            var low = band.Start * _scale - shift;
            var high = low + band.GapMillimeters * Math.Abs(_projection);
            if (Inside(coordinate, low, high, _paperTolerance))
            {
                model = default;
                return false;
            }
            if (coordinate < high && !AtBoundary(coordinate, high, _paperTolerance))
                break;
            shift += RemovedNormal(band);
        }
        var offset = (paper.OffsetFrom(default) + _axis * (shift / _projection)) * (1 / _scale);
        model = new(offset.X, offset.Y);
        CheckPoint(model, ModelLimit);
        return true;
    }

    /// <summary>Whether the edge retains both ends and its oriented direction on the shortened drawing.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A model or mapped endpoint exceeds the map limits.</exception>
    public bool KeepsDirection(Point2d start, Point2d end)
    {
        var keepsStart = TryMapToPaper(start, out var a);
        var keepsEnd = TryMapToPaper(end, out var b);
        return keepsStart && keepsEnd && Normalize(end.OffsetFrom(start), out var model) &&
            Normalize(b.OffsetFrom(a), out var paper) && model.Dot(paper) > 0 && Math.Abs(model.Cross(paper)) <= 1e-9;

        static bool Normalize(Vector2d delta, out Vector2d unit)
        {
            var length = double.Hypot(delta.X, delta.Y);
            unit = default;
            if (!double.IsFinite(length) || length <= Epsilon)
                return false;
            unit = new(delta.X / length, delta.Y / length);
            return true;
        }
    }

    /// <summary>Checks direction using the endpoints on the unbroken sheet and its original placement.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The placement is invalid or an endpoint exceeds the map limits.</exception>
    public bool KeepsPlacedDirection(Point2d origin, double scale, Point2d start, Point2d end)
    {
        if (!origin.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(origin));
        CheckScale(scale);
        return KeepsDirection(ToModel(start.OffsetFrom(origin)), ToModel(end.OffsetFrom(origin)));

        Point2d ToModel(Vector2d relative) => new(relative.X / scale, relative.Y / scale);
    }

    /// <summary>Returns the retained straight pieces in traversal order in local paper coordinates.</summary>
    /// <exception cref="ArgumentException">The ends coincide or a coordinate exceeds the map limits.</exception>
    public ImmutableArray<PlanarSegment2d> ClipLine(Point2d start, Point2d end)
    {
        CheckPoint(start, ModelLimit);
        CheckPoint(end, ModelLimit);
        var delta = end.OffsetFrom(start);
        if (double.Hypot(delta.X, delta.Y) <= Epsilon)
            throw new ArgumentException("The line endpoints coincide.", nameof(end));
        var origin = start.OffsetFrom(default).Dot(_normal);
        var step = delta.Dot(_normal);
        var cuts = new List<double> { 0, 1 };
        if (step != 0)
        {
            foreach (var band in _bands)
            {
                AddCut(band.Start);
                AddCut(band.End);
            }
        }
        cuts.Sort();
        var pieces = ImmutableArray.CreateBuilder<PlanarSegment2d>();
        var low = 0d;
        foreach (var high in cuts)
        {
            if (high == low)
                continue;
            // Both cut ends use the shift of the same retained interval.
            if (TryShift(origin + step * (low + (high - low) * .5), out var shift))
                pieces.Add(new(Translate(start.Along(delta, low), shift), Translate(start.Along(delta, high), shift)));
            low = high;
        }
        return pieces.ToImmutable();

        void AddCut(double boundary)
        {
            var parameter = (boundary - origin) / step;
            if (parameter is > 0 and < 1)
                cuts.Add(parameter);
        }
    }

    private double RemovedNormal(DrawingBreakBand band) =>
        (band.End - band.Start) * _scale - band.GapMillimeters * Math.Abs(_projection);

    private bool TryShift(double coordinate, out double shift)
    {
        shift = 0;
        var tolerance = _paperTolerance / _scale;
        foreach (var band in _bands)
        {
            if (Inside(coordinate, band.Start, band.End, tolerance))
                return false;
            if (coordinate < band.End && !AtBoundary(coordinate, band.End, tolerance))
                break;
            shift += RemovedNormal(band);
        }
        return true;
    }

    private Point2d Translate(Point2d model, double shift)
    {
        var local = model.OffsetFrom(default) * _scale - _axis * (shift / _projection);
        var paper = new Point2d(local.X, local.Y);
        CheckPoint(paper, _paperLimit);
        return paper;
    }

    private static bool AtBoundary(double value, double edge, double tolerance) =>
        Math.Abs(value - edge) <= Math.Max(tolerance, Roundoff * Math.Max(1, Math.Max(Math.Abs(value), Math.Abs(edge))));

    private static bool Inside(double value, double low, double high, double tolerance) =>
        value > low && value < high && !AtBoundary(value, low, tolerance) && !AtBoundary(value, high, tolerance);

    private static void CheckPoint(Point2d point, double limit)
    {
        if (!point.IsFinite || Math.Abs(point.X) > limit || Math.Abs(point.Y) > limit)
            throw new ArgumentOutOfRangeException(nameof(point));
    }

    private static void CheckScale(double scale)
    {
        if (!double.IsFinite(scale) || scale <= 0)
            throw new ArgumentOutOfRangeException(nameof(scale));
    }
}
