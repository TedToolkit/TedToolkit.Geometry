// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the saddle boxes and junction connectors in ssi/src/trace2d.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private readonly List<SectionUvPair> _localJunctions = [];

        private bool TryTraceLocalSaddle(BezierSectionPatch a, BezierSectionPatch b, SplineLocalSeparationField field,
            BernsteinSurfacePolynomial active, BernsteinSurfaceCriticalPoint critical, Vector3d direction,
            double resolution, double roundoff, CancellationToken cancellationToken)
        {
            var estimate = new Point2d(LocalWindow.U.Evaluate(critical.Parameters.X), LocalWindow.V.Evaluate(critical.Parameters.Y));
            if (!TryPolishStationary(a.Surface, b.Surface, field.Series, direction, estimate, cancellationToken, out var uv, out var refined))
                return false;
            if (!UnitSquare.Contains(uv, 1e-9) || !UnitSquare.Contains(refined.Hit.Parameters, 1e-9) ||
                Math.Abs(refined.Hit.LineParameter) > roundoff)
                return false;
            var conditioning = SaddleCondition(field, refined.Hessian);
            if (!(conditioning > 0))
                return false;
            uv = UnitSquare.Clamp(uv);
            if (!TryReadTraceJet(a.Surface, uv, allowContinuation: false, out var jet) ||
                !TryPlaceLocalWitness(a, b, field.Series, direction, uv, roundoff, out var junction))
                return false;
            var stationError = refined.Gradient.Length / conditioning;
            if (!(stationError * double.Hypot(jet.U.Length, jet.V.Length) <= resolution / 8))
                return false;
            var (uu, uvv, vv) = refined.Hessian;
            var hessianSize = double.Hypot(double.Hypot(uu, vv), Math.Sqrt(2) * uvv);
            var numericalWidth = 100 * Math.Sqrt(Math.Max(roundoff, field.DistanceError) / hessianSize);
            var halfU = Math.Max(numericalWidth, 2 * resolution / jet.U.Length);
            var halfV = Math.Max(numericalWidth, 2 * resolution / jet.V.Length);
            var core = new Bounds2d(Math.Max(0, uv.X - halfU), Math.Max(0, uv.Y - halfV),
                Math.Min(1, uv.X + halfU), Math.Min(1, uv.Y + halfV));
            if (!(core.Width > 0 && core.Height > 0) || core == UnitSquare && a.Hull.Size.Length > 8 * resolution)
                return false;

            var segmentCount = _segments.Count;
            var contactCount = _contactCandidates.Count;
            var accepted = false;
            try
            {
                if (!TraceSaddleRemainder(a, b, field, active, core, direction, roundoff, cancellationToken) ||
                    !TryConnectSaddle(a, b, field, active, core, junction, direction, roundoff, cancellationToken, out var hasBranches))
                    return false;
                var site = new SectionUvPair(a.ToInput(junction.First), b.ToInput(junction.Second));
                if (hasBranches)
                    _localJunctions.Add(site);
                else
                    _contactCandidates.Add(site);
                accepted = true;
                return true;
            }
            catch (ArithmeticException)
            {
                return false;
            }
            finally
            {
                if (!accepted)
                {
                    _segments.RemoveRange(segmentCount, _segments.Count - segmentCount);
                    _contactCandidates.RemoveRange(contactCount, _contactCandidates.Count - contactCount);
                }
            }
        }

        private static double SaddleCondition(SplineLocalSeparationField field, (double UU, double UV, double VV) center)
        {
            var (a, b, c) = center;
            var spread = double.Hypot(.5 * (a - c), b);
            var weaker = spread - Math.Abs(.5 * (a + c));
            if (!(weaker > 0))
                return 0;
            var p = field.Series.Distance;
            var u = p.Differentiate(SurfaceParameterAxis.U);
            var v = p.Differentiate(SurfaceParameterAxis.V);
            var mixed = Variation(u.Differentiate(SurfaceParameterAxis.V), b);
            var diagonal = Math.Max(Variation(u.Differentiate(SurfaceParameterAxis.U), a),
                Variation(v.Differentiate(SurfaceParameterAxis.V), c));
            // The Hessian stays within one invertible neighborhood of the true saddle Hessian.
            return weaker - diagonal - mixed;

            double Variation(BernsteinSurfacePolynomial derivative, double actual)
            {
                var (lo, hi) = derivative.CoefficientBounds;
                var scale = LocalWindow.Width * LocalWindow.Width;
                return Math.Max(Math.Abs(lo / scale - actual), Math.Abs(hi / scale - actual)) + field.HessianError;
            }
        }

        private bool TraceSaddleRemainder(BezierSectionPatch a, BezierSectionPatch b, SplineLocalSeparationField field,
            BernsteinSurfacePolynomial active, Bounds2d core, Vector3d direction, double roundoff, CancellationToken cancellationToken)
        {
            ReadOnlySpan<double> u = [0, core.Min.X, core.Max.X, 1];
            ReadOnlySpan<double> v = [0, core.Min.Y, core.Max.Y, 1];
            var work = new Stack<(Bounds2d Box, int Depth)>();
            for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                if ((i != 1 || j != 1) && u[i + 1] > u[i] && v[j + 1] > v[j])
                    work.Push((new(u[i], v[j], u[i + 1], v[j + 1]), 0));
            var budget = 384;
            while (work.TryPop(out var part))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (--budget == 0)
                    return false;
                var box = part.Box;
                var p = active.Restrict(box.U, box.V);
                var (lo, hi) = p.CoefficientBounds;
                if (lo > field.DistanceError || hi < -field.DistanceError)
                    continue;
                var cell = a.Restrict(box);
                if (!cell.Hull.Expand(roundoff).TryIntersect(b.Hull, out _))
                    continue;
                if (TryTraceLocalSweep(cell, b, field, p, box, direction, roundoff, cancellationToken, useFieldEdges: true))
                    continue;
                if (part.Depth >= 20)
                    return false;
                if (box.Width >= box.Height)
                {
                    work.Push((box.WithU(new(box.U.Min, box.U.Midpoint)), part.Depth + 1));
                    work.Push((box.WithU(new(box.U.Midpoint, box.U.Max)), part.Depth + 1));
                }
                else
                {
                    work.Push((box.WithV(new(box.V.Min, box.V.Midpoint)), part.Depth + 1));
                    work.Push((box.WithV(new(box.V.Midpoint, box.V.Max)), part.Depth + 1));
                }
            }
            return true;
        }

        private bool TryConnectSaddle(BezierSectionPatch a, BezierSectionPatch b, SplineLocalSeparationField field, BernsteinSurfacePolynomial active,
            Bounds2d box, SectionUvPair junction, Vector3d direction, double roundoff, CancellationToken cancellationToken,
            out bool hasBranches)
        {
            hasBranches = false;
            var core = a.Restrict(box);
            var sites = new List<SectionUvPair>();
            if (!ReadLocalFieldEdges(core, b, field, active.Restrict(box.U, box.V), box, direction, roundoff, sites, cancellationToken))
                return false;
            if (!FitsTarget(ReadLocalTargetBounds(field, box)))
                ReadSectionEdges(b.Surface, core.Surface, false, roundoff, sites, cancellationToken);
            var series = field.Series;
            var ends = new List<SectionUvPair>(4);
            foreach (var site in sites)
            {
                var uv = new Point2d(box.U.Evaluate(site.First.X), box.V.Evaluate(site.First.Y));
                if (uv.OffsetFrom(junction.First).Length <= 1e-9)
                    continue;
                if (!TryPlaceLocalWitness(a, b, series, direction, uv, roundoff, out var placed))
                    return false;
                if (!ends.Any(old => SameLocalSite(old, placed)))
                    ends.Add(placed);
            }
            foreach (var end in ends)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var middle = Interpolate(junction, end, .5);
                if (!TryPlaceLocalWitness(a, b, series, direction, middle.First, roundoff, out var located) &&
                    !TryPolishConnector(a, b, series, direction, box, junction, end, roundoff, out located))
                    return false;
                var startSite = Input(junction);
                var endSite = Input(end);
                var middleSite = Input(located);
                _segments.Add(new(startSite, middleSite, endSite, a.Surface.Evaluate(junction.First.X, junction.First.Y),
                    a.Surface.Evaluate(end.First.X, end.First.Y), new(0, 1), t => Interpolate(startSite, endSite, t)));
            }
            hasBranches = ends.Count > 0;
            return true;

            SectionUvPair Input(SectionUvPair pair) => new(a.ToInput(pair.First), b.ToInput(pair.Second));
        }

        private bool TryPolishConnector(BezierSectionPatch a, BezierSectionPatch b, SplineSeparationSeries series,
            Vector3d direction, Bounds2d core, SectionUvPair junction, SectionUvPair end, double roundoff, out SectionUvPair result)
        {
            var delta = end.First.OffsetFrom(junction.First);
            var across = new Vector2d(-delta.Y, delta.X);
            var uv = Interpolate(junction, end, .5).First;
            var seed = end.Second;
            for (var i = 0; i < 8; i++)
            {
                if (!TryReadDirectionalStationary(a.Surface, b.Surface, direction, uv, seed, 0, out var local))
                    break;
                if (Math.Abs(local.Hit.LineParameter) <= roundoff)
                    return TryPlaceLocalWitness(a, b, series, direction, uv, roundoff, out result);
                var slope = local.Gradient.Dot(across);
                if (slope == 0)
                    break;
                var next = uv.Along(across, -local.Hit.LineParameter / slope);
                if (!core.Contains(next) || next == uv)
                    break;
                (uv, seed) = (next, local.Hit.Parameters);
            }
            result = default;
            return false;
        }

        private static bool TryPlaceLocalWitness(BezierSectionPatch a, BezierSectionPatch b, SplineSeparationSeries series,
            Vector3d direction, Point2d uv, double band, out SectionUvPair result)
        {
            result = default;
            var point = a.Surface.Evaluate(uv.X, uv.Y);
            if (!TryReadLocalRay(b.Surface, series, direction, uv, point, out var hit) ||
                Math.Abs(hit.LineParameter) > band || !UnitSquare.Contains(hit.Parameters, 1e-8))
                return false;
            var st = UnitSquare.Clamp(hit.Parameters);
            if (point.OffsetFrom(b.Surface.Evaluate(st.X, st.Y)).Length > band)
                return false;
            result = new(uv, st);
            return true;
        }
    }
}
