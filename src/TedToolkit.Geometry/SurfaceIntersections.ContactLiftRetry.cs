// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts regular failed-span refinement in blend/fillet_geom/tangent_end_rib.rs (#17744).

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static IEnumerable<double> ReadInteriorContactStations(ParameterInterval span, int divisions)
    {
        var previous = span.Min;
        for (var i = 1; i < divisions; i++)
        {
            var parameter = span.Evaluate((double)i / divisions);
            if (!(previous < parameter && parameter < span.Max))
                continue;
            yield return parameter;
            previous = parameter;
        }
    }

    private sealed partial class SplineContactSearch
    {
        private const int MaximumUnenclosedContactPasses = 4;
        private const int MaximumUnenclosedContactProbes = 96;
        private const int MaximumKnotLineChecks = 24;

        private List<ContactStation>? RefineUnenclosedContactSpan(List<ContactStation> nodes, ContactFit fit,
            ParameterInterval failed, bool failedOnFirst, double sign, int maximumNodes, ref int remainingProbes)
        {
            var failedParameter = failed.Midpoint;
            var end = Array.BinarySearch(fit.Stations, failedParameter);
            end = Math.Clamp(end < 0 ? ~end : end + 1, 1, nodes.Count - 1);
            var span = new ParameterInterval(fit.Stations[end - 1], fit.Stations[end]);
            var a = nodes[end - 1];
            var b = nodes[end];
            var chord = b.Point.OffsetFrom(a.Point);
            if (remainingProbes == 0 || !IsRegularCrossing(a) || !IsRegularCrossing(b) ||
                !chord.TryGetLengthAndDirection(out var length, out var direction) || length < 10 * Tolerance)
                return null;

            var trim = (failedOnFirst ? fit.FirstUv : fit.SecondUv).Extract(span);
            var support = failedOnFirst ? first : second;
            var firstAxis = failedOnFirst ? 0 : 2;
            var cuts = new SortedDictionary<double, HeldCoordinate?> { [span.Min] = null, [span.Max] = null };
            var knotChecks = 0;
            if (!AddChartKnotCuts(trim, support.KnotsU, firstAxis, span, cuts, ref knotChecks) ||
                !AddChartKnotCuts(trim, support.KnotsV, firstAxis + 1, span, cuts, ref knotChecks))
                return null;

            // Each crossed chart interval gets its own probes. The failed certificate may be
            // localized inside a chart even when no new knot cuts the authored fit span.
            var probes = new SortedDictionary<double, HeldCoordinate?>();
            if (cuts.Count == 2)
            {
                if (span.Min < failedParameter && failedParameter < span.Max)
                    probes.Add(failedParameter, null);
                foreach (var parameter in ReadInteriorContactStations(span, 4))
                    probes.TryAdd(parameter, null);
            }
            else
            {
                var previous = cuts.First();
                foreach (var cut in cuts.Skip(1))
                {
                    var piece = new ParameterInterval(previous.Key, cut.Key);
                    var axis = previous.Value?.Axis == cut.Value?.Axis ? cut.Value?.Axis : null;
                    foreach (var parameter in ReadInteriorContactStations(piece, 5))
                        probes.TryAdd(parameter, axis is { } along ? new(along, ReadTrimCoordinate(trim.Evaluate(parameter), along)) : null);
                    if (cut.Value.HasValue)
                        probes[cut.Key] = cut.Value;
                    previous = cut;
                }
            }

            var added = new List<ContactStation>();
            var lastProgress = 0d;
            var selected = probes.Count <= remainingProbes ? probes.AsEnumerable() : probes
                .OrderBy(probe => Math.Abs(probe.Key - failedParameter)).Take(remainingProbes).OrderBy(probe => probe.Key);
            foreach (var (parameter, hold) in selected)
            {
                Cancellation.ThrowIfCancellationRequested();
                if (remainingProbes == 0 || nodes.Count + added.Count >= maximumNodes)
                    break;
                remainingProbes--;
                var predicted = fit.Spatial.Evaluate(parameter);
                var uv = fit.FirstUv.Evaluate(parameter);
                var st = fit.SecondUv.Evaluate(parameter);
                var seed = new SectionUvPair(new(uv.X, uv.Y), new(st.X, st.Y));
                var plane = hold.HasValue ? (ContactPlane?)null : new ContactPlane(predicted, direction);
                if (!TryCorrect(seed, new(SplineContactTraceMode.Crossing, sign, plane, hold), out var station) ||
                    !IsRegularCrossing(station) || InsideCoincidence(station.Site) ||
                    station.Point.OffsetFrom(predicted).Length > length / 4)
                    continue;
                var progress = station.Point.OffsetFrom(a.Point).Dot(direction);
                if (!(lastProgress + Tolerance < progress && progress < length - Tolerance))
                    continue;
                added.Add(station);
                lastProgress = progress;
            }
            if (added.Count == 0)
                return null;
            var refined = new List<ContactStation>(nodes);
            refined.InsertRange(end, added);
            return refined;
        }

        private bool AddChartKnotCuts(BSplineCurve trim, ReadOnlySpan<double> knots, int axis, ParameterInterval span,
            SortedDictionary<double, HeldCoordinate?> cuts, ref int knotChecks)
        {
            var low = double.PositiveInfinity;
            var high = double.NegativeInfinity;
            foreach (var control in trim.ControlPoints)
            {
                var coordinate = ReadTrimCoordinate(control, axis);
                low = Math.Min(low, coordinate);
                high = Math.Max(high, coordinate);
            }
            var firstKnot = 0;
            var lastKnot = knots.Length;
            while (firstKnot < lastKnot)
            {
                var middle = firstKnot + (lastKnot - firstKnot) / 2;
                if (knots[middle] <= low)
                    firstKnot = middle + 1;
                else
                    lastKnot = middle;
            }
            for (var i = firstKnot; i < knots.Length && knots[i] < high; i++)
            {
                Cancellation.ThrowIfCancellationRequested();
                var knot = knots[i];
                if (i > firstKnot && knot == knots[i - 1])
                    continue;
                if (knotChecks++ == MaximumKnotLineChecks)
                    return false;
                Plane3d plane = axis % 2 == 0 ? new(new(knot, 0, 0), new(1, 0, 0)) : new(new(0, knot, 0), new(0, 1, 0));
                foreach (var hit in trim.IntersectPlane(plane, span))
                    if (!hit.IsRange && span.Min < hit.Parameters.Min && hit.Parameters.Min < span.Max)
                        cuts.TryAdd(hit.Parameters.Min, new HeldCoordinate(axis, knot));
            }
            return true;
        }

        private static bool IsRegularCrossing(ContactStation station) => station.First.IsRegular && station.Second.IsRegular &&
            station.First.Normal.Cross(station.Second.Normal).Length > 32 * TangentNormalLimit;

        private static double ReadTrimCoordinate(Point3d point, int axis) => axis % 2 == 0 ? point.X : point.Y;
    }
}
