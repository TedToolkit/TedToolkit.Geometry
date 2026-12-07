// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts screen_samples and cover in solidcore/src/hlr.rs.

using System.Collections.Immutable;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

internal static class OrthographicSceneCoverage
{
    private const int MaximumRefinementDepth = 12;
    private const int TargetChordLimit = 1 << 16;
    private const int MaximumCoverageSamples = 200_000_000;

    internal static ImmutableArray<OrthographicSceneLine> Mark(ImmutableArray<OrthographicSceneLine> lines,
        ReadOnlySpan<OrthographicOcclusionTrack> tracks, Frame3d frame, double sceneSize, OrthographicWorkers workers,
        CancellationToken cancellationToken)
    {
        if (lines.IsEmpty)
            return lines;
        var tolerance = 1e-7 + 1e-9 * sceneSize;
        var step = Math.Clamp(1e-4 * sceneSize, .005, .5);
        var target = 1e-7 * Math.Max(1, sceneSize);
        var pieces = workers.Map(tracks, 16, (lineIndex, track, token) =>
        {
            var line = lines[lineIndex];
            var byPiece = new CoveragePiece[line.Pieces.Length];
            var curve = track.Source.Curve;
            var spline = curve as BSplineCurve;
            if (curve is HomogeneousBSplineCurve homogeneous && homogeneous.TryToBSplineCurve(out var cartesian))
                spline = cartesian;
            for (var pieceIndex = 0; pieceIndex < line.Pieces.Length; pieceIndex++)
            {
                var piece = line.Pieces[pieceIndex];
                byPiece[pieceIndex] = Sample(curve, spline, piece.Interval, frame, target,
                    piece.MaximumSampledDeviation.GetValueOrDefault(), token);
            }
            return byPiece;
        }, cancellationToken);
        var candidates = new List<IndexedChord>();
        var bounds = Bounds2d.Empty;
        var maximumSag = 0d;
        for (var lineIndex = 0; lineIndex < lines.Length; lineIndex++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var line = lines[lineIndex];
            var byPiece = pieces[lineIndex];
            for (var pieceIndex = 0; pieceIndex < line.Pieces.Length; pieceIndex++)
            {
                var piece = line.Pieces[pieceIndex];
                var sampled = byPiece[pieceIndex];
                maximumSag = Math.Max(maximumSag, sampled.Sag);
                if (piece.Visibility == OrthographicVisibility.Uncertain)
                    continue;
                foreach (var chord in sampled.Chords)
                {
                    candidates.Add(new(lineIndex, pieceIndex, piece.Visibility, chord, sampled.Sag));
                    bounds = bounds.Include(chord.Start).Include(chord.End);
                }
            }
        }
        if (candidates.Count == 0)
            return lines;

        var reach = 2 * maximumSag + tolerance;
        if (!(double.IsFinite(bounds.Width) && double.IsFinite(bounds.Height) && double.IsFinite(reach)))
            throw new ArithmeticException("The projected coverage bounds exceed available precision.");
        var cells = Math.Clamp((int)Math.Ceiling(Math.Sqrt(candidates.Count)), 1, 1024);
        var width = Math.Max(reach, bounds.Width / cells);
        var height = Math.Max(reach, bounds.Height / cells);
        var grid = new List<int>?[cells * cells];
        for (var i = 0; i < candidates.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var chord = candidates[i].Chord;
            var firstY = Cell(Math.Min(chord.Start.Y, chord.End.Y) - reach, bounds.Min.Y, height);
            var lastY = Cell(Math.Max(chord.Start.Y, chord.End.Y) + reach, bounds.Min.Y, height);
            var firstX = Cell(Math.Min(chord.Start.X, chord.End.X) - reach, bounds.Min.X, width);
            var lastX = Cell(Math.Max(chord.Start.X, chord.End.X) + reach, bounds.Min.X, width);
            for (var y = firstY; y <= lastY; y++)
                for (var x = firstX; x <= lastX; x++)
                    (grid[y * cells + x] ??= []).Add(i);
        }

        var queries = 0;
        var output = workers.Map(lines.Length, 16, (lineIndex, token) =>
        {
            var line = lines[lineIndex];
            var marked = ImmutableArray.CreateBuilder<OrthographicScenePiece>(line.Pieces.Length);
            for (var pieceIndex = 0; pieceIndex < line.Pieces.Length; pieceIndex++)
            {
                token.ThrowIfCancellationRequested();
                var piece = line.Pieces[pieceIndex];
                var sampled = pieces[lineIndex][pieceIndex];
                var covered = sampled.Chords.Length > 0;
                foreach (var chord in sampled.Chords)
                {
                    var direction = chord.End.OffsetFrom(chord.Start);
                    var samples = (int)Math.Clamp(Math.Ceiling(double.Hypot(direction.X, direction.Y) / step), 1, 1e6);
                    for (var i = 0; i <= samples; i++)
                    {
                        var query = Interlocked.Increment(ref queries);
                        if (query > MaximumCoverageSamples)
                            throw new ArithmeticException("The scene exceeds the projected coverage sample budget.");
                        if ((query & 4095) == 0)
                            token.ThrowIfCancellationRequested();
                        var point = chord.Start.Along(direction, i / (double)samples);
                        if (!IsCovered(lineIndex, pieceIndex, piece.Visibility, point, sampled.Sag))
                        {
                            covered = false;
                            break;
                        }
                    }
                    if (!covered)
                        break;
                }
                marked.Add(covered ? piece with { IsCovered = true } : piece);
            }
            return line with { Pieces = marked.MoveToImmutable() };
        }, cancellationToken);
        return ImmutableCollectionsMarshal.AsImmutableArray(output);

        int Cell(double point, double minimum, double length) =>
            (int)Math.Clamp(Math.Floor((point - minimum) / length), 0, cells - 1);

        bool IsCovered(int line, int piece, OrthographicVisibility visibility, Point2d point, double sag)
        {
            var cell = Cell(point.Y, bounds.Min.Y, height) * cells + Cell(point.X, bounds.Min.X, width);
            if (grid[cell] is not { } indices)
                return false;
            foreach (var index in indices)
            {
                var other = candidates[index];
                if (other.Line == line && other.Piece == piece)
                    continue;
                var eligible = other.Visibility == OrthographicVisibility.Visible && visibility != OrthographicVisibility.Visible ||
                    other.Visibility == visibility && other.Line < line;
                if (eligible && other.Chord.DistanceTo(point) <= tolerance + other.Sag + sag)
                    return true;
            }
            return false;
        }
    }

    private static CoveragePiece Sample(ICurve3d curve, BSplineCurve? spline, ParameterInterval interval, Frame3d frame,
        double target, double sourceDeviation, CancellationToken cancellationToken)
    {
        var knots = new SortedSet<double> { interval.Min, interval.Max };
        if (spline is not null)
            foreach (var knot in spline.Knots)
            {
                if (interval.Min < knot && knot < interval.Max)
                    knots.Add(knot);
            }
        else if (curve is Polyline3d)
            for (var i = Math.Floor(interval.Min) + 1; i < interval.Max; i++)
                knots.Add(i);

        var chords = new List<ScreenChord>();
        var maximumSag = 0d;
        var linear = curve is Line3d or LineSegment3d or Polyline3d || spline?.Degree == 1;
        var count = linear ? 1 : 32;
        var start = interval.Min;
        foreach (var stop in knots.Skip(1))
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var i = 0; i < count; i++)
            {
                var a = double.Lerp(start, stop, i / (double)count);
                var b = double.Lerp(start, stop, (i + 1d) / count);
                if (b > a)
                    Append(a, Project(a, SplineKnotSide.Right), b, Project(b, SplineKnotSide.Left), 0);
            }
            start = stop;
        }
        return new(chords.ToArray(), maximumSag + sourceDeviation);

        Point2d Project(double t, SplineKnotSide side)
        {
            var result = frame.DropToPlane(curve.Evaluate(t, side));
            return double.IsFinite(result.X) && double.IsFinite(result.Y) ? result :
                throw new ArithmeticException("A coverage sample exceeds available precision.");
        }

        void Append(double a, Point2d start, double b, Point2d end, int depth)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var chord = new ScreenChord(start, end);
            if (!linear)
            {
                var middle = double.Lerp(a, b, .5);
                var point = Project(middle, SplineKnotSide.Right);
                var sag = chord.DistanceTo(point);
                if (spline is not null)
                    foreach (var control in spline.Extract(new(a, b)).ControlPoints)
                        sag = Math.Max(sag, chord.DistanceTo(frame.DropToPlane(control)));
                if (sag > target && depth < MaximumRefinementDepth && chords.Count < TargetChordLimit && a < middle && middle < b)
                {
                    Append(a, start, middle, point, depth + 1);
                    Append(middle, point, b, end, depth + 1);
                    return;
                }
                maximumSag = Math.Max(maximumSag, sag);
            }
            chords.Add(chord);
        }
    }

    private readonly record struct CoveragePiece(ScreenChord[] Chords, double Sag);
    private readonly record struct IndexedChord(int Line, int Piece, OrthographicVisibility Visibility, ScreenChord Chord, double Sag);

    private readonly record struct ScreenChord(Point2d Start, Point2d End)
    {
        internal double DistanceTo(Point2d point)
        {
            var delta = End.OffsetFrom(Start);
            var length = double.Hypot(delta.X, delta.Y);
            if (length == 0)
                return point.DistanceTo(Start);
            var axis = new Vector2d(delta.X / length, delta.Y / length);
            var offset = point.OffsetFrom(Start);
            var nearest = offset - axis * Math.Clamp(offset.Dot(axis), 0, length);
            return double.Hypot(nearest.X, nearest.Y);
        }
    }
}
