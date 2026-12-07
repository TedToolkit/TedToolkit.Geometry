namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private HashSet<int> ReadTracedIsolines(out List<(SectionUvPair[] Sites, bool IsTangent)> traces)
        {
            traces = [];
            var assigned = new HashSet<int>();
            if (_localJunctions.Count == 0 && !_segments.Any(static segment => segment.IsTangent))
                return assigned;
            var groups = new List<SaddleIsoline>();
            ParameterInterval[] chartRanges = [firstDomain.U, firstDomain.V, secondDomain.U, secondDomain.V];
            for (var i = 0; i < _segments.Count; i++)
            {
                var segment = _segments[i];
                for (var axis = 0; axis < chartRanges.Length; axis++)
                {
                    var range = chartRanges[axis];
                    var slack = Math.Max(1e-11 * range.Length, 32 * (Math.BitIncrement(1d) - 1) * range.MaximumMagnitude);
                    var value = At(segment.Middle, axis);
                    if (Math.Abs(At(segment.Start, axis) - value) > slack || Math.Abs(At(segment.End, axis) - value) > slack)
                        continue;
                    var other = axis ^ 1;
                    var from = At(segment.Start, other);
                    var to = At(segment.End, other);
                    if (Math.Abs(to - from) <= 1e-11 * chartRanges[other].Length)
                        continue;
                    var matchingAxis = axis;
                    if (!segment.IsTangent && !_localJunctions.Any(site => Math.Abs(At(site, matchingAxis) - value) <= slack))
                        continue;
                    var group = groups.Find(candidate => candidate.Axis == matchingAxis && candidate.IsTangent == segment.IsTangent &&
                        Math.Abs(candidate.Value - value) <= slack);
                    if (group is null)
                    {
                        group = new(matchingAxis, value, slack, segment.IsTangent);
                        groups.Add(group);
                    }
                    group.Add(segment, from, to);
                    assigned.Add(i);
                    break;
                }
            }
            foreach (var group in groups)
                group.Write(_localJunctions, chartRanges[group.Axis ^ 1].Length * 1e-11, traces);
            return assigned;
        }

        // A chart isoline has a single geometric image. Search cells on its two sides can cover overlapping intervals.
        private sealed class SaddleIsoline(int axis, double value, double fixedSlack, bool isTangent)
        {
            private readonly List<(double Station, SectionUvPair Site, bool Junction)> _sites = [];
            private readonly List<ParameterInterval> _intervals = [];
            internal int Axis { get; } = axis;
            internal double Value { get; } = value;
            internal bool IsTangent { get; } = isTangent;

            internal void Add(SplineSectionDraft segment, double from, double to)
            {
                _intervals.Add(new(Math.Min(from, to), Math.Max(from, to)));
                foreach (var q in segment.Samples ?? [segment.Start, segment.Middle, segment.End])
                    _sites.Add((At(q, Axis ^ 1), q, false));
            }

            internal void Write(List<SectionUvPair> junctions, double slack, List<(SectionUvPair[] Sites, bool IsTangent)> traces)
            {
                foreach (var junction in junctions)
                    if (Math.Abs(At(junction, Axis) - Value) <= fixedSlack)
                        _sites.Add((At(junction, Axis ^ 1), junction, true));
                _sites.Sort(static (a, b) => a.Station.CompareTo(b.Station));
                _intervals.Sort(static (a, b) => a.Min.CompareTo(b.Min));
                var range = _intervals[0];
                for (var i = 1; i < _intervals.Count; i++)
                {
                    var next = _intervals[i];
                    if (next.Min <= range.Max + slack)
                    {
                        range = new(range.Min, Math.Max(range.Max, next.Max));
                        continue;
                    }
                    WriteRange(range);
                    range = next;
                }
                WriteRange(range);

                void WriteRange(ParameterInterval interval)
                {
                    var candidates = new List<(double Station, SectionUvPair Site, bool Junction)>();
                    foreach (var item in _sites)
                    {
                        if (!interval.Contains(item.Station, slack))
                            continue;
                        if (candidates.Count == 0 || item.Station - candidates[^1].Station > slack)
                            candidates.Add(item);
                        else if (item.Junction)
                            candidates[^1] = item;
                    }
                    var run = new List<SectionUvPair>();
                    foreach (var (_, site, junction) in candidates)
                    {
                        run.Add(site);
                        if (junction && run.Count > 1)
                        {
                            traces.Add((run.ToArray(), IsTangent));
                            run = [site];
                        }
                    }
                    if (run.Count > 1)
                        traces.Add((run.ToArray(), IsTangent));
                }
            }
        }
    }
}
