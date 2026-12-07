// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the untraced pair handoff in intersect/adv_surface_intersector.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private readonly List<SplineContactSeedPatches> _stationarySeedPairs = [];

        private void RecoverStationaryContacts(bool usedSpecializedSearch)
        {
            if (_trimCharts is not null || _overlaps.Count > 0 || _overlapPolygons.Count > 0 ||
                HasTrivialSplineContact(first, firstDomain, second, secondDomain))
                return;
            var a = first.GetControlNetBounds();
            var b = second.GetControlNetBounds();
            var padding = Math.Min(tolerance / 128, 32 * AngularRoundoff * Math.Max(a.MaximumMagnitude, b.MaximumMagnitude));
            if (a.IsDisjointFrom(b, padding))
                return;
            if (usedSpecializedSearch)
                CollectStationaryPairs(padding);

            var coverage = new SplineContactSearch(first, firstDomain, second, secondDomain, tolerance, default);
            foreach (var point in ReadStationaryContacts(default))
                if (!_curves.Any(curve => coverage.CoversSameContact(curve, point.Sample, tolerance)))
                    AddContact(new(point.Sample.FirstParameters, point.Sample.SecondParameters));
        }

        private void RecoverStationaryContacts(FittedSplineIntersectionTrace[] curves, CancellationToken cancellationToken)
        {
            var coverage = new SplineContactSearch(first, firstDomain, second, secondDomain, tolerance, cancellationToken);
            foreach (var point in ReadStationaryContacts(cancellationToken))
                if (!curves.Any(curve => coverage.CoversSameContact(curve.Curve, curve.FirstParameters,
                        curve.SecondParameters, point.Sample, tolerance)))
                    AddContact(new(point.Sample.FirstParameters, point.Sample.SecondParameters));
        }

        private IEnumerable<SplineTangentContact> ReadStationaryContacts(CancellationToken cancellationToken)
        {
            var candidates = FindSplineStationaryContacts(first, firstDomain, second, secondDomain,
                CollectionsMarshal.AsSpan(_stationarySeedPairs), tolerance, cancellationToken);
            return candidates.Where(candidate => candidate.SurfaceGap <= tolerance);
        }

        private void CollectStationaryPairs(double padding)
        {
            var patchesA = MakePatches(first, firstDomain);
            var patchesB = MakePatches(second, secondDomain);
            foreach (var a in patchesA)
            foreach (var b in patchesB)
            {
                if (a.Hull.IsDisjointFrom(b.Hull, padding))
                    continue;
                var cellA = new SplineIntersectionBezierPiece(a.Surface, false, false);
                var cellB = new SplineIntersectionBezierPiece(b.Surface, false, false);
                if (cellA.ClassifyIntersectionWith(cellB, padding) == SplineIntersectionCellRelation.Unresolved)
                    _stationarySeedPairs.Add(new(a.Domain, b.Domain));
            }
        }
    }
}
