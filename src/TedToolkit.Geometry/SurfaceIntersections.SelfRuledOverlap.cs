namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private static List<ParallelBand>? ReadSelfRuledBands(RuledChart chart, Vector3d axis, double step,
            SplineCurveIntersections profile, Bounds2d firstWindow, Bounds2d secondWindow, double roundoff)
        {
            var result = new List<ParallelBand>();
            foreach (var overlap in profile.LinearOverlaps.Concat(profile.CurvedOverlaps))
            {
                if (!TryReadAxialOffset(chart.Profile, chart.Profile, overlap, axis, roundoff, out var shift, out var weight))
                    return null;
                var band = new ParallelBand(overlap, new(0, step, shift, step), default, weight);
                var forward = Clip(firstWindow, secondWindow);
                var reverse = Clip(secondWindow, firstWindow);
                var preferReverse = Rank(reverse) > Rank(forward);
                var kept = preferReverse ? reverse : forward;
                var remainder = preferReverse ? forward : reverse;
                if (kept is { } cell && !Append(cell, preferReverse))
                    return null;
                if (remainder is { } other)
                    foreach (var part in SubtractDuplicate(other, kept, roundoff))
                        if (!Append(part, !preferReverse))
                            return null;

                int Rank(Bounds2d? item) => item is { } piece
                    ? (piece.U.Length > AngularRoundoff ? 1 : 0) + (piece.V.Length > roundoff ? 1 : 0) : -1;

                Bounds2d? Clip(Bounds2d a, Bounds2d b)
                {
                    var secondVisit = new ParameterInterval(overlap.SecondStartParameter, overlap.SecondEndParameter);
                    if (!secondVisit.TryIntersect(b.U, out var allowed) ||
                        !overlap.FirstParameters.TryIntersect(a.U, out var firstVisit) ||
                        !firstVisit.TryIntersect(new(band.FirstAt(allowed.Min), band.FirstAt(allowed.Max)), out var profileInterval))
                        return null;

                    var aStations = new ParameterInterval(a.V.Min * step, a.V.Max * step);
                    var bStations = new ParameterInterval(Math.FusedMultiplyAdd(b.V.Min, step, shift), Math.FusedMultiplyAdd(b.V.Max, step, shift));
                    if (aStations.TryIntersect(bStations, out var stations))
                        return new(profileInterval, stations);
                    var min = Math.Max(aStations.Min, bStations.Min);
                    var max = Math.Min(aStations.Max, bStations.Max);
                    return min - max <= roundoff ? new(profileInterval, new ParameterInterval(double.Lerp(max, min, .5))) : null;
                }

                bool Append(Bounds2d cell, bool reverse)
                {
                    var start = band.SecondAt(cell.U.Min);
                    var end = band.SecondAt(cell.U.Max);
                    // Restrict the projective correspondence along with its endpoints.
                    var rate = 1 / weight;
                    var lo = (cell.U.Min - overlap.FirstParameters.Min) / overlap.FirstParameters.Length;
                    var hi = (cell.U.Max - overlap.FirstParameters.Min) / overlap.FirstParameters.Length;
                    var trimmedWeight = ((1 - lo) + rate * lo) / ((1 - hi) + rate * hi);
                    if (!(trimmedWeight > 0 && double.IsFinite(trimmedWeight) && double.IsFinite(1 / trimmedWeight)) ||
                        cell.U.Length > 0 && start == end)
                        return false;
                    result.Add(band with
                    {
                        Profile = new(cell.U, start, end, overlap.Distance),
                        Stations = cell.V,
                        ChartWeight = trimmedWeight,
                        ReverseWitnesses = reverse,
                    });
                    return true;
                }
            }
            return result;
        }

        private static IEnumerable<Bounds2d> SubtractDuplicate(Bounds2d source, Bounds2d? covered, double roundoff)
        {
            if (covered is not { } existing || !source.U.TryIntersect(existing.U, out var common) ||
                !source.V.TryIntersect(existing.V, out _))
            {
                yield return source;
                yield break;
            }

            foreach (var span in SubtractStations([source.U], existing.U, AngularRoundoff))
                yield return new(span, source.V);
            // A positive-width piece was already kept whole if the rectangles touch at one U end.
            if (common.Length > 0 || source.U.Length == 0)
                foreach (var rest in SubtractStations([source.V], existing.V, roundoff))
                    yield return new(common, rest);
        }
    }
}
