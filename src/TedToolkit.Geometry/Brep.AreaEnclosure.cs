// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts enclose_face_area and enclose_face_area_relative in mass/enclosure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>The reason certified surface area refinement ended.</summary>
public enum BrepAreaEnclosureStop
{
    /// <summary>The interval reached the requested absolute or relative width.</summary>
    Reached,
    /// <summary>The calculation used its refinement budget.</summary>
    Budget,
    /// <summary>The remaining sweep cells could not be split.</summary>
    Exhausted,
}

/// <summary>A certified enclosure of unsigned surface area.</summary>
/// <param name="Lower">The lower bound in square model units.</param>
/// <param name="Upper">The upper bound in square model units.</param>
/// <param name="StopReason">Why refinement ended.</param>
/// <param name="Bisections">The number of trim sweep cells subdivided.</param>
public readonly record struct BrepAreaEnclosure(double Lower, double Upper, BrepAreaEnclosureStop StopReason, int Bisections)
{
    /// <summary>Gets the interval width in square model units, rounded upward.</summary>
    public double Width => ((Interval)Upper).TightSubtract(Lower).High;
}

public sealed partial class Brep
{
    /// <summary>Encloses the total unsigned area of all faces, including sheet faces.</summary>
    /// <param name="maximumWidth">The positive target interval width in square model units.</param>
    /// <param name="enclosure">The certified area interval and refinement outcome.</param>
    /// <param name="cancellationToken">Cancels the face scans and refinement.</param>
    /// <returns>True when a finite interval was certified. A body without faces has zero area.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The requested width is nonpositive or NaN.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public bool TryGetSurfaceAreaEnclosure(double maximumWidth, out BrepAreaEnclosure enclosure,
        CancellationToken cancellationToken = default) =>
        TryEncloseArea(default, allFaces: true, maximumWidth, relative: false, out enclosure, cancellationToken);

    /// <summary>Encloses the unsigned area of the selected faces, counting every occurrence of a face.</summary>
    /// <param name="faces">A nonempty selection of face identifiers in this body.</param>
    /// <param name="maximumWidth">The positive target interval width in square model units.</param>
    /// <param name="enclosure">The certified area interval and refinement outcome.</param>
    /// <param name="cancellationToken">Cancels the face scans and refinement.</param>
    /// <returns>True when a finite interval was certified, including when refinement stops before reaching its target.</returns>
    /// <exception cref="ArgumentException">The face selection is empty.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face identifier or the requested width is invalid.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public bool TryGetFaceAreaEnclosure(ReadOnlySpan<BrepFaceId> faces, double maximumWidth, out BrepAreaEnclosure enclosure,
        CancellationToken cancellationToken = default) =>
        TryEncloseArea(faces, allFaces: false, maximumWidth, relative: false, out enclosure, cancellationToken);

    /// <summary>Encloses the selected area with a target width relative to the area interval's upper bound.</summary>
    /// <param name="faces">A nonempty selection of face identifiers. Repeated identifiers count repeatedly.</param>
    /// <param name="relativeWidth">The positive fraction used to set the target width as the interval narrows.</param>
    /// <param name="enclosure">The certified area interval and refinement outcome.</param>
    /// <param name="cancellationToken">Cancels the face scans and refinement.</param>
    /// <returns>True when a finite interval was certified, including when refinement stops before reaching its target.</returns>
    /// <exception cref="ArgumentException">The face selection is empty.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face identifier or the requested relative width is invalid.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public bool TryGetFaceAreaEnclosureRelative(ReadOnlySpan<BrepFaceId> faces, double relativeWidth, out BrepAreaEnclosure enclosure,
        CancellationToken cancellationToken = default) =>
        TryEncloseArea(faces, allFaces: false, relativeWidth, relative: true, out enclosure, cancellationToken);

    private bool TryEncloseArea(ReadOnlySpan<BrepFaceId> faces, bool allFaces, double width, bool relative,
        out BrepAreaEnclosure enclosure, CancellationToken cancellationToken)
    {
        if (!(width > 0))
            throw new ArgumentOutOfRangeException(relative ? "relativeWidth" : "maximumWidth");
        if (!allFaces && faces.IsEmpty)
            throw new ArgumentException("Select at least one face.", nameof(faces));
        enclosure = default;
        cancellationToken.ThrowIfCancellationRequested();
        var counts = new int[_faces.Length];
        if (allFaces)
            Array.Fill(counts, 1);
        else
        {
            foreach (var face in faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if ((uint)face.Index >= (uint)counts.Length)
                    throw new ArgumentOutOfRangeException(nameof(faces), "A selected face is outside the body.");
                counts[face.Index]++;
            }
        }
        var work = new AreaRefinementWork(counts);
        try
        {
            for (var i = 0; i < counts.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (counts[i] > 0 && !AddAreaFace(_faces[i], i, work, cancellationToken))
                    return false;
            }
            return work.Refine(width, relative, out enclosure, cancellationToken);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private bool AddAreaFace(BrepFace face, int index, AreaRefinementWork work, CancellationToken cancellationToken)
    {
        var bounds = face.NurbsForm.GetControlNetBounds();
        if (!bounds.IsBounded || !TryReadMeasureBoundary(face, pairTrims: false, cancellationToken, out var loops, out var extent) ||
            !VolumeTrimLift.TryRead(face, extent, VolumeProjection.Cardinal(bounds.Midpoint, 2), cancellationToken, out var patch))
            return false;
        bool AddSweep(SurfaceTrimSweep sweep) => work.Add(index, sweep);
        foreach (var loop in loops)
        {
            RoundedVector3d? first = null;
            RoundedVector3d previous = default;
            foreach (var (trim, pieces) in loop)
            {
                cancellationToken.ThrowIfCancellationRequested();
                for (var k = 0; k < pieces.Length; k++)
                {
                    var uv = pieces[trim.IsReversed ? pieces.Length - 1 - k : k].Controls;
                    var start = uv[0].Project();
                    var end = uv[^1].Project();
                    if (trim.IsReversed)
                        (start, end) = (end, start);
                    if (first is null)
                        first = start;
                    else if (!Close(previous, start))
                        return false;
                    if (!patch.AddAreaSweeps(uv, trim.IsReversed ? -1 : 1, AddSweep, cancellationToken))
                        return false;
                    previous = end;
                }
            }
            if (first is not { } startOfLoop || !Close(previous, startOfLoop))
                return false;
        }
        return true;

        bool Close(RoundedVector3d from, RoundedVector3d to) =>
            from.IsPoint && from == to ||
            patch.AddAreaSweeps([new(from.X, from.Y, 0, 1), new(to.X, to.Y, 0, 1)], 1, AddSweep, cancellationToken);
    }

    private sealed class AreaRefinementWork(int[] counts)
    {
        private const int MaximumBisections = 16384;
        private readonly (Interval Lower, Interval Upper)[] _signed = new (Interval, Interval)[counts.Length];
        private readonly PriorityQueue<(int Face, TrimSweepCell Cell), (double Width, int Order)> _queue = new();
        private Interval _lower;
        private Interval _upper;
        private int _order;

        internal bool Add(int face, SurfaceTrimSweep sweep)
        {
            if (!TrimSweepCell.TryRead(sweep, new(0, 0, 1, 1), 0, out var cell))
                return false;
            var total = _signed[face];
            _signed[face] = (total.Lower.TightAdd(cell.Value.Low), total.Upper.TightAdd(cell.Value.High));
            Enqueue(face, cell);
            return true;
        }

        internal bool Refine(double width, bool relative, out BrepAreaEnclosure enclosure, CancellationToken cancellationToken)
        {
            enclosure = default;
            for (var i = 0; i < counts.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var area = FaceArea(i);
                _lower = _lower.TightAdd(area.Low);
                _upper = _upper.TightAdd(area.High);
            }
            var best = Current();
            var steps = 0;
            while (best.IsFinite)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var requested = relative ? ScaleWidth(width, best.High).Low : width;
                BrepAreaEnclosureStop stop;
                if (((Interval)best.High).TightSubtract(best.Low).High <= requested)
                    stop = BrepAreaEnclosureStop.Reached;
                else if (steps == MaximumBisections)
                    stop = BrepAreaEnclosureStop.Budget;
                else if (!CutNext(cancellationToken))
                    stop = BrepAreaEnclosureStop.Exhausted;
                else
                {
                    steps++;
                    var next = Current();
                    best = new(Math.Max(best.Low, next.Low), Math.Min(best.High, next.High));
                    continue;
                }
                enclosure = new(best.Low, best.High, stop, steps);
                return true;
            }
            return false;
        }

        private Interval Current() => new(Math.Max(0, _lower.Low), _upper.High);

        private Interval FaceArea(int face)
        {
            var (lower, upper) = _signed[face];
            // The sign is common to all loops of the face, with holes subtracted.
            var value = new Interval(Math.Max(0, Math.Max(lower.Low, -upper.High)),
                Math.Max(Math.Abs(lower.Low), Math.Abs(upper.High)));
            return value.TightMultiply(counts[face]);
        }

        private void Enqueue(int face, TrimSweepCell cell)
        {
            if (cell.Depth < 32 && cell.Value.Low < cell.Value.High)
                _queue.Enqueue((face, cell), ((cell.Value.Low - cell.Value.High) * counts[face], _order++));
        }

        private bool CutNext(CancellationToken cancellationToken)
        {
            while (_queue.TryDequeue(out var entry, out _))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (face, cell) = entry;
                if (!cell.TryCut(out var first, out var last))
                    continue;
                var previous = FaceArea(face);
                var total = _signed[face];
                _signed[face] = (total.Lower.TightSubtract(cell.Value.Low).TightAdd(first.Value.Low).TightAdd(last.Value.Low),
                    total.Upper.TightSubtract(cell.Value.High).TightAdd(first.Value.High).TightAdd(last.Value.High));
                var next = FaceArea(face);
                _lower = _lower.TightSubtract(previous.Low).TightAdd(next.Low);
                _upper = _upper.TightSubtract(previous.High).TightAdd(next.High);
                Enqueue(face, first);
                Enqueue(face, last);
                return true;
            }
            return false;
        }
    }
}
