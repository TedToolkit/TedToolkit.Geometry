// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the clipping and classification of coincident face edges in topology/face/p3.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private readonly record struct CoincidentTrimCell(SplineChartMap First, SplineChartMap Second);

        private static CoincidentTrimCell[] ReadParallelTrimCells(RuledChart first, RuledChart second,
            List<ParallelBand> bands, double roundoff)
        {
            var result = new List<CoincidentTrimCell>();
            foreach (var band in bands)
            {
                if (band.Profile.FirstParameters.Length == 0 || band.Stations.Length <= roundoff)
                    continue;
                var overlap = band.ReadDomains(first, second, roundoff);
                if (!(overlap.FirstDomain.MinimumLength > 0 && overlap.SecondDomain.MinimumLength > 0))
                    return [];
                var reversedProfile = band.Profile.SecondEndParameter < band.Profile.SecondStartParameter;
                var reversedRuling = band.Axial.StepB < 0;
                result.Add(new(new(overlap.FirstDomain, first.Map.Swap, false, false),
                    ReadOrientedTrimMap(overlap.SecondDomain, second.Map.Swap, reversedProfile, reversedRuling, band.ChartWeight, 1)));
            }
            return result.ToArray();
        }

        private static SplineChartMap ReadOrientedTrimMap(Bounds2d domain, bool swap, bool reverseU, bool reverseV,
            double weightU, double weightV)
        {
            var u = reverseU ? 1 / weightU : weightU;
            var v = reverseV ? 1 / weightV : weightV;
            return new(domain, swap, reverseU, reverseV, swap ? v : u, swap ? u : v);
        }

        private static CoincidentSplineTrimCharts ForTrimCells(CoincidentTrimCell[] cells) => new(
            (curve, token) => TransferCoincidentTrim(curve, cells, fromFirst: true, token),
            (curve, token) => TransferCoincidentTrim(curve, cells, fromFirst: false, token));

        private static CoincidentSplineTrimPair[] TransferCoincidentTrim(BSplineCurve curve, CoincidentTrimCell[] cells,
            bool fromFirst, CancellationToken cancellationToken)
        {
            var parts = new List<BSplineCurve>();
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var hull = Bounds2d.Empty;
            foreach (var point in curve.ControlPoints)
                hull = hull.Include(new(point.X, point.Y));
            var resolution = AngularRoundoff * Math.Max(range.Length, range.MaximumMagnitude);
            var cutsBySide = new Dictionary<(bool U, double Value), double[]>();
            var breaks = curve.Knots.ToArray()
                .Where(knot => range.Min < knot && knot < range.Max && curve.HasPointQueryBreak(knot)).Distinct().ToArray();
            foreach (var cell in cells)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (source, target) = fromFirst ? (cell.First, cell.Second) : (cell.Second, cell.First);
                var domain = source.Domain;
                var uvResolution = FaceUvRegion.ReadResolution(domain);
                if (hull.Expand(uvResolution).IsDisjointFrom(domain))
                    continue;
                var cuts = new SortedSet<double>(breaks) { range.Min, range.Max };
                AddSide(cuts, alongU: true, domain.Min.X, hull.U);
                AddSide(cuts, alongU: true, domain.Max.X, hull.U);
                AddSide(cuts, alongU: false, domain.Min.Y, hull.V);
                AddSide(cuts, alongU: false, domain.Max.Y, hull.V);
                var start = range.Min;
                foreach (var end in cuts.Skip(1))
                {
                    var part = new ParameterInterval(start, end);
                    start = end;
                    var middle = curve.Evaluate(part.Midpoint);
                    if (!domain.Contains(new Point2d(middle.X, middle.Y), uvResolution))
                        continue;
                    var mapped = MapTrim(part == range ? curve : curve.Extract(part), source, target);
                    if (!parts.Any(existing => HasSameMap(existing, mapped, FaceUvRegion.ReadResolution(target.Domain))))
                        parts.Add(mapped);
                }
            }

            // A change of rational span inside a chart is not a topological split.
            // Distinct UV representatives across a periodic seam stay in separate chains.
            var chains = new List<List<BSplineJoinSegment>>();
            foreach (var part in parts.OrderBy(part => part.DomainStart).ThenBy(part => part.DomainEnd))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var start = part.Evaluate(part.DomainStart);
                var chain = chains.Find(existing =>
                {
                    var prior = existing[^1].Curve;
                    return prior.DomainEnd == part.DomainStart && !curve.HasPointQueryBreak(part.DomainStart) &&
                        prior.Evaluate(prior.DomainEnd, SplineKnotSide.Left).OffsetFrom(start).Length <=
                        8 * AngularRoundoff * Math.Max(1, start.MaximumMagnitude);
                });
                if (chain is null)
                    chains.Add([new(part)]);
                else
                    chain.Add(new(part));
            }
            return chains.Select(chain =>
            {
                var mapped = chain.Count == 1 ? chain[0].Curve :
                    BSplineCurve.Join(chain.ToArray()) ?? throw new ArithmeticException("The coincident trim map is discontinuous.");
                var interval = new ParameterInterval(mapped.DomainStart, mapped.DomainEnd);
                return new CoincidentSplineTrimPair(interval == range ? curve : curve.Extract(interval), mapped);
            }).ToArray();

            void AddSide(SortedSet<double> cuts, bool alongU, double value, ParameterInterval controls)
            {
                if (!(controls.Length > 0 && controls.Contains(value)))
                    return;
                if (!cutsBySide.TryGetValue((alongU, value), out var parameters))
                {
                    var plane = alongU ? new Plane3d(new(value, 0, 0), new(1, 0, 0)) :
                        new Plane3d(new(0, value, 0), new(0, 1, 0));
                    parameters = curve.ClassifyAgainstPlane(plane)
                        .SelectMany(part => new[] { part.Parameters.Min, part.Parameters.Max }).Distinct().ToArray();
                    cutsBySide.Add((alongU, value), parameters);
                }
                foreach (var parameter in parameters)
                    if (range.Contains(parameter) && !cuts.GetViewBetween(parameter - resolution, parameter + resolution).Any())
                        cuts.Add(parameter);
            }

            static bool HasSameMap(BSplineCurve a, BSplineCurve b, double tolerance)
            {
                if (a.DomainStart != b.DomainStart || a.DomainEnd != b.DomainEnd)
                    return false;
                var middle = double.Lerp(a.DomainStart, a.DomainEnd, .5);
                return a.Evaluate(a.DomainStart).OffsetFrom(b.Evaluate(b.DomainStart)).Length <= tolerance &&
                    a.Evaluate(middle).OffsetFrom(b.Evaluate(middle)).Length <= tolerance &&
                    a.Evaluate(a.DomainEnd).OffsetFrom(b.Evaluate(b.DomainEnd)).Length <= tolerance;
            }
        }
    }
}
