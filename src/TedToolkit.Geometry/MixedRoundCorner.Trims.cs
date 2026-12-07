// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the mixed corner's round-to-rail-wall intersection in SolidCore's blend_corner/mixed.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal sealed record MixedRoundTrim(BSplineSurface Wall, SplineSurfaceIntersectionCurve Section,
    HomogeneousBSplineCurve Boundary, HomogeneousBSplineCurve CrossDerivative)
{
    internal (HomogeneousBSplineCurve Boundary, HomogeneousBSplineCurve Parameters, HomogeneousBSplineCurve CrossDerivative) AlignBoundary()
    {
        var uv = HomogeneousBSplineCurve.FromCartesianCurve(Section.FirstParameters);
        var aligned = Boundary.AlignContinuity([uv, CrossDerivative.ElevateDegree(Boundary.Degree)]);
        return (aligned[0], aligned[1], aligned[2]);
    }
}

internal static partial class MixedRoundCorner
{
    // Trace from the common-plane crossing to the wall rail in the chart of the round.
    internal static bool TryCreateTrim(BSplineSurface round, BSplineSurface oppositeRound, Plane3d plane, Point3d vertex,
        MixedRoundRailPlacement rail, MixedRoundRailPlacement oppositeRail, double tolerance, [NotNullWhen(true)] out MixedRoundTrim? trim)
    {
        trim = null;
        if (!plane.IsValid || !(tolerance > 0 && double.IsFinite(tolerance)) || rail.PlaneV == rail.WallV)
            return false;

        try
        {
            var crossing = rail.Crossing.Point;
            var end = rail.TrimEnd.Point;
            var extension = crossing.OffsetFrom(vertex).Length + 1;
            var reach = 4 * extension;
            if (!double.IsFinite(reach))
                return false;
            var wallBase = ExtendRail(oppositeRound.CreateIsoCurveAtV(oppositeRail.PlaneV), extension);
            var shift = plane.Normal.Scale(reach);
            var sweep = new BSplineCurve(1, [shift.Scale(-1).AsPoint(), shift.AsPoint()], [-reach, -reach, reach, reach]);
            var wall = BSplineSurface.CreateTranslationalSweep(wallBase, sweep);
            var projection = PlaneProjection3d.Parallel(plane.Origin, plane.Normal);
            var cache = new Dictionary<double, (Point2d Round, Point2d Wall)>();
            var initial = SurfaceIntersections.FitMonotoneSplineSection(round, round.ActiveSurfaceBounds,
                wall, wall.ActiveSurfaceBounds, crossing, new(0, 1), Read, tolerance, Differentiate);
            // The intersection's traversal affects the later ribbon interpolation. Use model-space
            // distance along the trim, whose normalization is independent of the round's V chart.
            var length = initial.Curve.GetArcLength(relativeTolerance: 1e-10);
            var parameters = new Dictionary<double, (double Fraction, double Rate)>();
            var section = SurfaceIntersections.FitMonotoneSplineSection(round, round.ActiveSurfaceBounds,
                wall, wall.ActiveSurfaceBounds, crossing, new(0, 1), t => Read(AtDistance(t).Fraction), tolerance, ByDistance);
            var unit = new ParameterInterval(0, 1);
            var firstParameters = section.FirstParameters.Reparameterize(unit);
            var (boundary, crossDerivative) = round.ComposeHomogeneousTrim(firstParameters);
            trim = new(wall, section with
            {
                Curve = section.Curve.Reparameterize(unit),
                FirstParameters = firstParameters,
                SecondParameters = section.SecondParameters.Reparameterize(unit),
            }, boundary, crossDerivative);
            return true;

            (double Fraction, double Rate) AtDistance(double fraction)
            {
                if (!parameters.TryGetValue(fraction, out var map))
                {
                    var parameter = fraction == 1 ? initial.Curve.DomainEnd :
                        initial.Curve.FindParameterAtArcLength(initial.Curve.DomainStart, fraction * length, 1e-10).Parameter;
                    var (uv, derivative) = initial.FirstParameters.EvaluateWithDerivative(parameter);
                    var transverse = rail.WallV - rail.PlaneV;
                    var speed = initial.Curve.EvaluateWithDerivative(parameter).Derivative.Length;
                    var rate = derivative.Y / transverse * (length / speed);
                    if (!(rate > 0 && double.IsFinite(rate)))
                        throw new ArithmeticException("The round intersection has no regular arc-length parameter.");
                    map = (fraction is 0 or 1 ? fraction : Math.Clamp((uv.Y - rail.PlaneV) / transverse, 0, 1), rate);
                    parameters.Add(fraction, map);
                }
                return map;
            }

            (Vector2d First, Vector2d Second) ByDistance(double fraction)
            {
                var (t, scale) = AtDistance(fraction);
                var (first, second) = Differentiate(t);
                return (new(first.X * scale, first.Y * scale), new(second.X * scale, second.Y * scale));
            }

            (Point2d Round, Point2d Wall) Read(double fraction)
            {
                if (fraction == 0)
                    return Endpoint(rail.Crossing, rail.PlaneV, oppositeRail.Crossing.U);
                if (fraction == 1)
                    return Endpoint(rail.TrimEnd, rail.WallV, rail.TrimEndOnOppositeRailU);
                if (cache.TryGetValue(fraction, out var known))
                    return known;
                var v = double.Lerp(rail.PlaneV, rail.WallV, fraction);
                var seed = crossing.Along(end.OffsetFrom(crossing), fraction);
                var profile = round.CreateIsoCurveAtV(v);
                if (!TryCrossRailWall(profile, wallBase, projection, seed, reach, tolerance / 32, out var witness))
                    throw new ArithmeticException("The round trim lost its crossing of the opposite rail wall.");
                var height = witness.FirstPoint.OffsetFrom(witness.SecondPoint).Dot(plane.Normal);
                (Point2d Round, Point2d Wall) result = (new(witness.FirstParameter, v), new(witness.SecondParameter, height));
                cache.Add(fraction, result);
                return result;
            }

            (Point2d Round, Point2d Wall) Endpoint(MixedRoundRailSite site, double v, double wallU)
            {
                var wallPoint = wallBase.Evaluate(wallU);
                var height = site.Point.OffsetFrom(wallPoint).Dot(plane.Normal);
                if (Math.Abs(height) > reach)
                    throw new ArithmeticException("The anchored trim endpoint leaves the rail wall.");
                return (new(site.U, v), new(wallU, height));
            }

            (Vector2d First, Vector2d Second) Differentiate(double fraction)
            {
                var (uvA, uvB) = Read(fraction);
                var (_, du, dv) = round.EvaluateWithDerivatives(uvA.X, uvA.Y);
                var (_, ds, dt) = wall.EvaluateWithDerivatives(uvB.X, uvB.Y);
                var vRate = rail.WallV - rail.PlaneV;
                var forcing = dv.Scale(vRate);
                var normal = ds.Cross(dt);
                var determinant = du.Dot(normal);
                if (!(Math.Abs(determinant) > 1e-12 * du.Length * ds.Length * dt.Length))
                    throw new ArithmeticException("The round and rail wall have no regular crossing derivative.");
                return (new(-forcing.Dot(normal) / determinant, vRate),
                    new(forcing.Dot(dt.Cross(du)) / determinant, forcing.Dot(du.Cross(ds)) / determinant));
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }
}
