// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the ruling-wise plane reduction of surface/surf_of_extrusion/p2.rs in spline charts.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TryTraceRuledPlane(BSplineSurface surface, Bounds2d active, PlanarSurface3d plane,
            Bounds2d planeDomain, bool planeFirst, double scale)
        {
            var swap = surface.DegreeV != 1 && surface.DegreeU == 1 && surface.ControlPointCountU == 2;
            if (swap)
            {
                surface = surface.SwapUV();
                active = active.Transpose();
            }
            if (surface.DegreeV != 1 || surface.ControlPointCountV != 2 || surface.DegreeU < 2)
                return false;

            try
            {
                var firstRail = surface.CreateIsoCurveAtV(active.V.Min).Extract(active.U);
                var secondRail = surface.CreateIsoCurveAtV(active.V.Max).Extract(active.U);
                var cut = new Plane3d(plane.Origin, plane.Normal);
                var cuts = new SortedSet<double>(firstRail.Knots.ToArray());
                var railContacts = new List<CurvePlaneIntersection>();
                var resolution = Math.Min(tolerance / 128, 64 * AngularRoundoff * scale);
                if (!AddRailCuts(firstRail) || !AddRailCuts(secondRail))
                    return false;

                var curves = new List<SplineSurfaceIntersectionCurve>();
                var spatial = new List<BSplineJoinSegment>();
                var trim = new List<BSplineJoinSegment>();
                var bound = 0d;
                var sites = cuts.ToArray();
                for (var i = 1; i < sites.Length; i++)
                {
                    var span = new ParameterInterval(sites[i - 1], sites[i]);
                    var a = firstRail.Extract(span);
                    var b = secondRail.Extract(span);
                    var (aboveA, aboveB) = (Height(a.Evaluate(span.Midpoint)), Height(b.Evaluate(span.Midpoint)));
                    if (Math.Sign(aboveA) == Math.Sign(aboveB))
                    {
                        // Leave isolated contacts and unresolved signs to the unrestricted tracer.
                        if (Math.Abs(aboveA) <= resolution || Math.Abs(aboveB) <= resolution ||
                            !HasSign(a, Math.Sign(aboveA)) || !HasSign(b, Math.Sign(aboveB)) || !Emit())
                            return false;
                        continue;
                    }
                    if (!TryReadRulingSection(a, b, active.V, cut, aboveB > aboveA ? 1 : -1, swap,
                        resolution, out var xyz, out var uv, out var error) || error > tolerance / 4)
                        return false;
                    if (spatial.Count != 0 && (xyz.ControlPoints[0].OffsetFrom(spatial[^1].Curve.ControlPoints[^1]).Length > resolution ||
                        uv.ControlPoints[0].OffsetFrom(trim[^1].Curve.ControlPoints[^1]).Length > resolution) && !Emit())
                        return false;
                    spatial.Add(new(xyz));
                    trim.Add(new(uv));
                    bound = Math.Max(bound, error);
                }
                var parameterResolution = 8 * AngularRoundoff * active.U.MaximumMagnitude;
                if (!Emit() || curves.Count == 0 || railContacts.Any(hit => UnitSquare.Contains(ProjectToPlane(plane, hit.Point), AngularRoundoff) &&
                    !curves.Any(section => new ParameterInterval(section.Curve.DomainStart, section.Curve.DomainEnd)
                        .Contains(hit.Parameters.Min, parameterResolution))))
                    return false;
                _curves.AddRange(curves);
                return true;

                bool AddRailCuts(BSplineCurve rail)
                {
                    foreach (var hit in rail.IntersectPlane(cut, coplanarTolerance: resolution))
                    {
                        if (hit.IsRange)
                            return false;
                        railContacts.Add(hit);
                        AddSectionCut(rail, cuts, hit.Parameters.Min);
                    }
                    return true;
                }

                double Height(Point3d point) => point.OffsetFrom(cut.Origin).Dot(cut.Normal);

                bool HasSign(BSplineCurve rail, int sign)
                {
                    foreach (var point in rail.ControlPoints)
                        if (sign * Height(point) < -resolution)
                            return false;
                    return true;
                }

                bool Emit()
                {
                    if (spatial.Count == 0)
                        return true;
                    if (BSplineCurve.Join(spatial.ToArray()) is not { } xyz || BSplineCurve.Join(trim.ToArray()) is not { } uv)
                        return false;
                    var (onPlane, planeError) = ProjectSectionToPlane(plane, xyz, tolerance / 4);
                    var (kept, events, _) = BSplineSurface.ClipUvCurveToRectangle(onPlane, UnitSquare);
                    if (events.Any(t => !kept.Any(r => r.Contains(t)) && IsInsidePlane(t)))
                        return false;
                    var mapped = MapTrim(onPlane, new(UnitSquare, false, false, false), new(planeDomain, false, false, false));
                    var projectedError = Math.BitIncrement(planeError + resolution);
                    var liftedError = Math.BitIncrement(bound + resolution);
                    foreach (var interval in kept)
                    {
                        var piece = xyz.Extract(interval);
                        if (piece.GetEdgeControlBounds(interval).Size.Length <= resolution)
                            return false;
                        var onSurface = uv.Extract(interval);
                        var other = mapped.Extract(interval);
                        curves.Add(planeFirst
                            ? new(piece, other, onSurface, projectedError, liftedError, SplineSectionKind.Crossing)
                            : new(piece, onSurface, other, liftedError, projectedError, SplineSectionKind.Crossing));
                    }
                    spatial.Clear();
                    trim.Clear();
                    bound = 0;
                    return true;

                    bool IsInsidePlane(double parameter)
                    {
                        var uv = onPlane.Evaluate(parameter);
                        return UnitSquare.Contains(new(uv.X, uv.Y), AngularRoundoff);
                    }
                }
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException)
            {
                return false;
            }
        }

        private static bool TryReadRulingSection(BSplineCurve lower, BSplineCurve upper, ParameterInterval heights,
            Plane3d cut, int sign, bool swap, double resolution, out BSplineCurve spatial, out BSplineCurve trim, out double error)
        {
            spatial = trim = null!;
            error = 0;
            var count = lower.ControlPoints.Length;
            var a = ReadRail(lower);
            var b = ReadRail(upper);
            var h0 = Heights(a, -sign);
            var h1 = Heights(b, sign);
            var d = new Interval[count];
            for (var i = 0; i < count; i++)
            {
                d[i] = h0[i] + h1[i];
                if (h0[i].Low < -resolution * a.W[i].High || h1[i].Low < -resolution * b.W[i].High || !(d[i].Low > 0))
                    return false;
            }

            // In homogeneous coordinates the plane section is H1 times the lower
            // rail plus H0 times the upper rail. Its UV coordinate across a ruling is H0 / (H0 + H1).
            var world = new RadialLift(Blend(a.X, b.X), Blend(a.Y, b.Y), Blend(a.Z, b.Z), Blend(a.W, b.W));
            var along = RoundedBernstein.Product(d, [(Interval)lower.DomainStart, lower.DomainEnd]);
            var across = new Interval[d.Length];
            for (var i = 0; i < across.Length; i++)
                across[i] = d[i] * heights.Min + h0[i] * ((Interval)heights.Max - heights.Min);
            var cross = RoundedBernstein.Product(across, [(Interval)1, 1]);
            var weight = RoundedBernstein.Product(d, [(Interval)1, 1]);
            var atlas = new RadialLift(swap ? cross : along, swap ? along : cross, new Interval[along.Length], weight);
            var domain = new ParameterInterval(lower.DomainStart, lower.DomainEnd);
            if (!ReadForm(world, cut.Origin, out spatial, out var worldBound) || !ReadForm(atlas, default, out trim, out var uvBound))
                return false;

            var radius = 0d;
            foreach (var point in lower.ControlPoints)
                radius = Math.Max(radius, point.OffsetFrom(cut.Origin).Length);
            foreach (var point in upper.ControlPoints)
                radius = Math.Max(radius, point.OffsetFrom(cut.Origin).Length);
            var ratio = Math.Max(a.W.Max(w => w.High), b.W.Max(w => w.High)) / Math.Min(a.W.Min(w => w.Low), b.W.Min(w => w.Low));
            // Differentiate the positive-weight Bézier quotient on this cell.
            var slope = 4 * radius * ratio * (lower.Degree / domain.Length + 1 / heights.Length);
            error = Math.BitIncrement(worldBound + uvBound * slope);
            return double.IsFinite(error);

            RadialLift ReadRail(BSplineCurve curve)
            {
                var x = new Interval[count];
                var y = new Interval[count];
                var z = new Interval[count];
                var w = new Interval[count];
                for (var i = 0; i < count; i++)
                {
                    var p = curve.ControlPoints[i];
                    w[i] = curve.Weights.IsEmpty ? 1 : curve.Weights[i];
                    x[i] = ((Interval)p.X - cut.Origin.X) * w[i];
                    y[i] = ((Interval)p.Y - cut.Origin.Y) * w[i];
                    z[i] = ((Interval)p.Z - cut.Origin.Z) * w[i];
                }
                return new(x, y, z, w);
            }

            Interval[] Heights(RadialLift rail, int side)
            {
                var values = new Interval[count];
                for (var i = 0; i < count; i++)
                    values[i] = (rail.X[i] * cut.Normal.X + rail.Y[i] * cut.Normal.Y + rail.Z[i] * cut.Normal.Z) * side;
                return values;
            }

            Interval[] Blend(Interval[] x, Interval[] y)
            {
                var p = RoundedBernstein.Product(h1, x);
                var q = RoundedBernstein.Product(h0, y);
                for (var i = 0; i < p.Length; i++)
                    p[i] += q[i];
                return p;
            }

            bool ReadForm(RadialLift form, Point3d origin, out BSplineCurve curve, out double deviation)
            {
                curve = null!;
                deviation = 0;
                var points = new Point3d[form.W.Length];
                var weights = new double[points.Length];
                for (var i = 0; i < points.Length; i++)
                {
                    var w = form.W[i];
                    if (!(w.Low > 0))
                        return false;
                    weights[i] = Mid(w);
                    points[i] = new(origin.X + Mid(form.X[i] / w), origin.Y + Mid(form.Y[i] / w), origin.Z + Mid(form.Z[i] / w));
                    if (!points[i].IsFinite || !(weights[i] > 0 && double.IsFinite(weights[i])))
                        return false;
                }
                deviation = BoundRadialResidual(form, points, weights, origin);
                curve = new BSplineCurve(points.Length - 1, points, BernsteinPolynomial.UnitKnots(points.Length), weights).Reparameterize(domain);
                return true;

                static double Mid(Interval x) => double.Lerp(x.Low, x.High, .5);
            }
        }
    }
}
