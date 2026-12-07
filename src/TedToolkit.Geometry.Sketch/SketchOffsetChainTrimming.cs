// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fold and crossing removal in SolidCraft's crates/sketch/src/freeform_offset/trim.rs.

namespace TedToolkit.Geometry.Sketch;

internal static class SketchOffsetChainTrimming
{
    private const int MaximumSamples = 32_768;
    private const int MaximumCrossings = 256;
    private const int MaximumPairWork = 4_000_000;

    internal readonly record struct Crossing(double First, double Second, Point2d Position);
    internal readonly record struct Run(double From, double To, int StartCrossing, int EndCrossing, bool Seam);
    private readonly record struct Station(double Parameter, Point2d Offset, Point2d Source, Vector2d Direction);

    public static (Crossing[] Crossings, Run[] Runs)? FindRuns(SketchOffsetChainSource raw, CancellationToken cancellationToken)
    {
        var stations = Sample(raw, cancellationToken);
        var crossings = FindCrossings(raw, stations, cancellationToken);
        if (crossings is null)
            return null;
        var runs = SelectRuns(raw, stations, crossings, cancellationToken);
        return runs is null ? null : (crossings, runs);
    }

    private static Station[] Sample(SketchOffsetChainSource raw, CancellationToken cancellationToken)
    {
        var perPiece = Math.Clamp(MaximumSamples / 4 / raw.Span, 16, 512);
        var budget = MaximumSamples - raw.Span * perPiece - 1;
        var stations = new List<Station>(raw.Span * perPiece + 1);
        var previous = At(0);
        stations.Add(previous);
        for (var index = 1; index <= raw.Span * perPiece; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var next = At((double)index / perPiece);
            Refine(previous, next, 0);
            previous = next;
        }
        return stations.ToArray();

        Station At(double parameter)
        {
            var (piece, local) = raw.Locate(parameter);
            var source = raw.Pieces[piece];
            _ = source.Velocity(local, raw.Distance).TryUnitize(out var direction);
            return new(parameter, source.At(local, raw.Distance), source.Foot(local), direction);
        }

        void Refine(Station a, Station b, int depth)
        {
            var turn = a.Direction.Length == 0 || b.Direction.Length == 0 ? double.PositiveInfinity :
                Math.Abs(SketchAngles2d.Between(a.Direction, b.Direction));
            if (depth == 16 || budget <= 0 || turn <= .35)
            {
                stations.Add(b);
                return;
            }
            budget--;
            var middle = At((a.Parameter + b.Parameter) * .5);
            Refine(a, middle, depth + 1);
            Refine(middle, b, depth + 1);
        }
    }

    private static Crossing[]? FindCrossings(SketchOffsetChainSource raw, Station[] stations, CancellationToken cancellationToken)
    {
        const int Chunk = 8;
        var count = stations.Length - 1;
        var bounds = new Bounds2d[(count + Chunk - 1) / Chunk];
        for (var chunk = 0; chunk < bounds.Length; chunk++)
        {
            var stop = Math.Min(count, (chunk + 1) * Chunk);
            for (var index = chunk * Chunk; index <= stop; index++)
                bounds[chunk] = bounds[chunk].Union(new(stations[index].Offset));
        }

        var work = MaximumPairWork;
        var crossings = new List<Crossing>();
        for (var first = 0; first < bounds.Length; first++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var second = first; second < bounds.Length; second++)
            {
                if (--work < 0)
                    return null;
                if (bounds[first].IsDisjointFrom(bounds[second]))
                    continue;
                for (var a = first * Chunk; a < Math.Min(count, (first + 1) * Chunk); a++)
                    for (var b = Math.Max(a + 2, second * Chunk); b < Math.Min(count, (second + 1) * Chunk); b++)
                    {
                        if (--work < 0)
                            return null;
                        if (raw.Closed && a == 0 && b + 1 == count)
                            continue;
                        if (!TryCrossing(stations[a].Offset, stations[a + 1].Offset,
                            stations[b].Offset, stations[b + 1].Offset, out var ta, out var tb))
                            continue;
                        var u = stations[a].Parameter + ta * (stations[a + 1].Parameter - stations[a].Parameter);
                        var v = stations[b].Parameter + tb * (stations[b + 1].Parameter - stations[b].Parameter);
                        if (RefineCrossing(raw, u, v) is { } hit && raw.Gap(hit.First, hit.Second) >= 1e-4 && !Add(hit))
                            return null;
                    }
            }
        }
        for (var index = 0; index < raw.Span; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var piece = raw.Pieces[index];
            if (!piece.IsCorner || raw.Distance * piece.Sweep <= 0)
                continue;
            if (crossings.Any(hit => Across(hit.First, hit.Second) || Across(hit.Second, hit.First)))
                continue;
            foreach (var epsilon in (ReadOnlySpan<double>)[1e-7, 1e-5, 1e-3, .1])
            {
                if (RefineCrossing(raw, index - epsilon, index + 1 + epsilon) is not { } hit ||
                    !Across(hit.First, hit.Second) || raw.Locate(hit.First).Index == index || raw.Locate(hit.Second).Index == index)
                    continue;
                if (!Add(hit))
                    return null;
                break;
            }

            bool Across(double before, double after) => raw.Gap(before, index) < 1 && raw.Gap(after, index + 1) < 1;
        }
        return crossings.ToArray();

        bool Add(Crossing candidate)
        {
            foreach (var other in crossings)
                if ((raw.Gap(candidate.First, other.First) < 1e-7 && raw.Gap(candidate.Second, other.Second) < 1e-7) ||
                    (raw.Gap(candidate.First, other.Second) < 1e-7 && raw.Gap(candidate.Second, other.First) < 1e-7))
                    return true;
            if (crossings.Count == MaximumCrossings)
                return false;
            crossings.Add(candidate);
            return true;
        }
    }

    private static bool TryCrossing(Point2d a, Point2d b, Point2d c, Point2d d, out double u, out double v)
    {
        var r = b.OffsetFrom(a);
        var s = d.OffsetFrom(c);
        var determinant = r.Cross(s);
        u = v = 0;
        if (!(Math.Abs(determinant) > 1e-300))
            return false;
        var delta = c.OffsetFrom(a);
        u = delta.Cross(s) / determinant;
        v = delta.Cross(r) / determinant;
        return u is >= 0 and <= 1 && v is >= 0 and <= 1;
    }

    private static Crossing? RefineCrossing(SketchOffsetChainSource raw, double first, double second)
    {
        for (var iteration = 0; iteration < 50; iteration++)
        {
            var p = raw.At(first);
            var q = raw.At(second);
            var f = p.OffsetFrom(q);
            var u = raw.Velocity(first);
            var v = -raw.Velocity(second);
            var determinant = u.Cross(v);
            if (!double.IsFinite(determinant) || !(Math.Abs(determinant) > 1e-9 * u.Length * v.Length))
                return null;
            var du = (-f).Cross(v) / determinant;
            var dv = u.Cross(-f) / determinant;
            if (!(double.IsFinite(du) && double.IsFinite(dv)))
                return null;
            first = raw.Normalize(first + du);
            second = raw.Normalize(second + dv);
            if (f.Length <= 1e-10 && Math.Max(Math.Abs(du), Math.Abs(dv)) < 1e-13)
                break;
        }
        var a = raw.At(first);
        var b = raw.At(second);
        var numericalTolerance = 1e-9 + 64 * (Math.BitIncrement(1d) - 1) * Math.Max(a.OffsetFrom(default).Length, b.OffsetFrom(default).Length);
        if (a.DistanceTo(b) > numericalTolerance || raw.Gap(first, second) < 1e-9)
            return null;
        return new(first, second, Midpoint(a, b));
    }

    private static Run[]? SelectRuns(SketchOffsetChainSource raw, Station[] stations, Crossing[] crossings,
        CancellationToken cancellationToken)
    {
        var cuts = new List<(double Parameter, int Crossing)>();
        for (var index = 0; index < crossings.Length; index++)
        {
            cuts.Add((crossings[index].First, index));
            cuts.Add((crossings[index].Second, index));
        }
        cuts.Sort((a, b) => a.Parameter.CompareTo(b.Parameter));
        var seam = raw.Closed && cuts.Count == 0;
        if (!raw.Closed || seam)
        {
            cuts.Insert(0, (0, -1));
            cuts.Add((raw.Span, -1));
        }
        else
            cuts.Add((cuts[0].Parameter + raw.Span, cuts[0].Crossing));

        var runs = new List<Run>();
        var ends = new int[crossings.Length];
        for (var index = 1; index < cuts.Count; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (a, start) = cuts[index - 1];
            var (b, end) = cuts[index];
            if (b - a < 1e-9)
                return null;

            var witness = (a + b) * .5;
            var longest = 0d;
            for (var part = a; part < b;)
            {
                var next = Math.Min(Math.Floor(part) + 1, b);
                var middle = (part + next) * .5;
                if (next - part > longest && !raw.Pieces[raw.Locate(middle).Index].IsCorner)
                {
                    witness = middle;
                    longest = next - part;
                }
                part = next;
            }
            if (NearerThanOffset(raw, stations, raw.At(witness), cancellationToken))
                continue;
            if ((start >= 0 && ++ends[start] > 2) || (end >= 0 && ++ends[end] > 2))
                return null;
            runs.Add(new(a, b, start, end, seam));
        }
        return runs.Count > 0 ? runs.ToArray() : null;
    }

    private static bool NearerThanOffset(SketchOffsetChainSource raw, Station[] stations, Point2d point,
        CancellationToken cancellationToken)
    {
        var offset = Math.Abs(raw.Distance);
        var limit = offset * (1 - 1e-9) - 1e-12;
        var spacing = 0d;
        var distances = new double[stations.Length];
        for (var index = 0; index < stations.Length; index++)
        {
            distances[index] = stations[index].Source.DistanceTo(point);
            if (distances[index] < limit)
                return true;
            if (index > 0)
                spacing = Math.Max(spacing, stations[index].Source.DistanceTo(stations[index - 1].Source));
        }
        var contenders = new List<int>();
        for (var index = 0; index < distances.Length; index++)
            if ((index == 0 || distances[index] <= distances[index - 1]) &&
                (index + 1 == distances.Length || distances[index] <= distances[index + 1]) &&
                distances[index] < offset + spacing && !raw.Pieces[raw.Locate(stations[index].Parameter).Index].IsCorner)
                contenders.Add(index);

        foreach (var index in contenders.OrderBy(index => distances[index]).Take(64))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (piece, local) = raw.Locate(stations[index].Parameter);
            if (IsCloser(raw.Pieces[piece], local))
                return true;
            if (local == 0 && (piece > 0 || raw.Closed) && IsCloser(raw.Pieces[(piece + raw.Span - 1) % raw.Span], 1))
                return true;
        }
        return false;

        bool IsCloser(SketchOffsetChainSource.Piece piece, double t)
        {
            if (piece.IsCorner)
                return false;
            for (var iteration = 0; iteration < 40; iteration++)
            {
                var (at, velocity, second) = piece.Jet(t);
                var delta = at.OffsetFrom(point);
                var derivative = velocity.Dot(velocity) + delta.Dot(second);
                if (!(Math.Abs(derivative) > 1e-300))
                    break;
                var next = Math.Clamp(t - delta.Dot(velocity) / derivative, 0, 1);
                if (!double.IsFinite(next))
                    break;
                var step = Math.Abs(t - next);
                t = next;
                if (step < 1e-15)
                    break;
            }
            return piece.Foot(t).DistanceTo(point) < limit;
        }
    }

    internal static Point2d Midpoint(Point2d a, Point2d b) => new Line2d(a, b.OffsetFrom(a)).Evaluate(.5);
}
