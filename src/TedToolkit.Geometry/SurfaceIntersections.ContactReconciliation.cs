// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts covers, covers_crossing and the replacement pass in tangent_curves.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplineContactSearch
    {
        private SplineSurfaceIntersectionCurve[] ReconcileContactSections(ReadOnlySpan<SplineSurfaceIntersectionCurve> existing,
            List<TracedContactSection> traces, bool haveJunctions, double near, double size)
        {
            if (traces.Count == 0)
                return existing.ToArray();
            var eligible = existing.ToArray().Where(section => section.Kind != SplineSectionKind.CoincidentBoundary &&
                !IsDegenerateContactCurve(section.Curve)).Select(section => new ContactCover(section, ContactBounds(section.Curve))).ToArray();
            var replacements = new List<SplineSurfaceIntersectionCurve>();
            var cap = .02 * size;
            foreach (var trace in traces)
            {
                Cancellation.ThrowIfCancellationRequested();
                if (!CoversTrace(eligible, trace, near, cap))
                    replacements.Add(trace.Curve);
            }
            if (replacements.Count == 0)
                return existing.ToArray();

            var result = new List<SplineSurfaceIntersectionCurve>(existing.Length + replacements.Count);
            foreach (var old in existing)
            {
                Cancellation.ThrowIfCancellationRequested();
                if (old.Kind == SplineSectionKind.CoincidentBoundary || IsDegenerateContactCurve(old.Curve) ||
                    !CoveredByReplacement(old, replacements, haveJunctions, near, cap))
                    result.Add(old);
            }
            result.AddRange(replacements);
            return result.ToArray();
        }

        private bool CoversTrace(ContactCover[] existing, TracedContactSection trace, double near, double cap)
        {
            if (existing.Length == 0)
                return false;
            var transverse = trace.Curve.Kind == SplineSectionKind.Crossing;
            var allCovered = true;
            var hasMatchedOutsideBand = false;
            var stride = Math.Max(1, trace.Samples.Length / 40);
            for (var i = 0; i < trace.Samples.Length; i += stride)
            {
                Cancellation.ThrowIfCancellationRequested();
                var sample = trace.Samples[i].Sample;
                var site = new SectionUvPair(sample.FirstParameters, sample.SecondParameters);
                var inBand = transverse && TryReadContactAngle(site, out var sine) && 20 * Tolerance >= cap * sine;
                // Existing pieces can already cover one complete branch together. Preserve their
                // authored splits at singular points, chart boundaries and seams.
                var inside = existing.Any(old =>
                {
                    var limit = !transverse && old.Section.Kind == SplineSectionKind.Tangent ? cap : near;
                    return old.Bounds.Contains(sample.Point, limit) && CoversSameContact(old.Section, sample, limit);
                });
                if (!inside && !inBand)
                    return false;
                allCovered &= inside;
                hasMatchedOutsideBand |= inside && !inBand;
            }
            return allCovered || hasMatchedOutsideBand;
        }

        private bool CoveredByReplacement(SplineSurfaceIntersectionCurve source, List<SplineSurfaceIntersectionCurve> candidates,
            bool haveJunctions, double near, double cap)
        {
            for (var i = 0; i <= 32; i++)
            {
                Cancellation.ThrowIfCancellationRequested();
                var parameter = double.Lerp(source.Curve.DomainStart, source.Curve.DomainEnd, i / 32d);
                var point = source.Curve.Evaluate(parameter);
                var sourceSite = ReadCurveSite(source, parameter);
                var covered = false;
                foreach (var candidate in candidates)
                {
                    var crossing = candidate.Kind == SplineSectionKind.Crossing;
                    if (crossing && !haveJunctions || !DropWithin(candidate.Curve, point, cap, out var hit))
                        continue;
                    var candidateSite = ReadCurveSite(candidate, hit.Parameters.Min);
                    if (!SameChartVisit(sourceSite, candidateSite))
                        continue;
                    // A tangent replacement may absorb a loose section in its contact band. Keep a separate
                    // crossing if its own surface angle resolves it outside that band.
                    var test = crossing ? candidateSite : sourceSite;
                    var limit = TryReadContactAngle(test, out var sine)
                        ? Math.Min(cap, Math.Max(near, 20 * Tolerance / Math.Max(sine, 1e-12))) : near;
                    if (hit.Distance <= limit)
                    {
                        covered = true;
                        break;
                    }
                }
                if (!covered)
                    return false;
            }
            return true;
        }

        public bool CoversSameContact(SplineSurfaceIntersectionCurve section, SurfaceIntersectionSample sample, double tolerance) =>
            CoversSameContact(section.Curve, section.FirstParameters, section.SecondParameters, sample, tolerance);

        public bool CoversSameContact(BSplineCurve curve, BSplineCurve firstCurve, BSplineCurve secondCurve,
            SurfaceIntersectionSample sample, double tolerance)
        {
            Cancellation.ThrowIfCancellationRequested();
            if (!DropWithin(curve, sample.Point, tolerance, out var hit))
                return false;
            var parameter = hit.Parameters.Min;
            var a = firstCurve.Evaluate(Math.Clamp(parameter, firstCurve.DomainStart, firstCurve.DomainEnd));
            var b = secondCurve.Evaluate(Math.Clamp(parameter, secondCurve.DomainStart, secondCurve.DomainEnd));
            return SameChartVisit(new(sample.FirstParameters, sample.SecondParameters), new(new(a.X, a.Y), new(b.X, b.Y)));
        }

        private bool SameChartVisit(SectionUvPair a, SectionUvPair b) =>
            SameBoundarySite(a, b) || TryRead(a, out var left) && TryRead(b, out var right) &&
            CanCloseInChart(left, right) && CanCloseInChart(right, left);

        private static SectionUvPair ReadCurveSite(SplineSurfaceIntersectionCurve section, double parameter)
        {
            var a = section.FirstParameters.Evaluate(Math.Clamp(parameter, section.FirstParameters.DomainStart, section.FirstParameters.DomainEnd));
            var b = section.SecondParameters.Evaluate(Math.Clamp(parameter, section.SecondParameters.DomainStart, section.SecondParameters.DomainEnd));
            return new(new(a.X, a.Y), new(b.X, b.Y));
        }

        private bool TryReadContactAngle(SectionUvPair site, out double sine)
        {
            sine = default;
            if (!site.First.IsFinite || !site.Second.IsFinite || !firstDomain.Contains(site.First) || !secondDomain.Contains(site.Second) ||
                !TryContactNormal(first, firstDomain, site.First, out var a) || !TryContactNormal(second, secondDomain, site.Second, out var b))
                return false;
            sine = a.Cross(b).Length;
            return double.IsFinite(sine);
        }

        private bool DropWithin(BSplineCurve curve, Point3d point, double distance, out CurvePointSolution solution)
        {
            solution = default;
            try
            {
                if (curve.DropPoint(point).Solution is not { } hit || !(hit.Distance <= distance))
                    return false;
                solution = hit;
                return true;
            }
            catch (ArithmeticException)
            {
                return false;
            }
        }

        private static bool IsDegenerateContactCurve(BSplineCurve curve)
        {
            var controls = curve.ControlPoints;
            var origin = controls[0];
            foreach (var point in controls[1..])
                if (point.OffsetFrom(origin).Length > 1e-12)
                    return false;
            return true;
        }

        private static Bounds3d ContactBounds(BSplineCurve curve)
        {
            var bounds = Bounds3d.Empty;
            foreach (var point in curve.ControlPoints)
                bounds = bounds.Include(point);
            return bounds;
        }

        private readonly record struct ContactCover(SplineSurfaceIntersectionCurve Section, Bounds3d Bounds);
    }

    private static bool TryContactNormal(BSplineSurface surface, Bounds2d domain, Point2d uv, out Vector3d normal) =>
        surface.TryEvaluateNormal(uv.X, uv.Y, out normal, uv.X == domain.U.Min ? SplineKnotSide.Right : SplineKnotSide.Left,
            uv.Y == domain.V.Min ? SplineKnotSide.Right : SplineKnotSide.Left);
}
