// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports SolidCore d8b62e4fedef39826d12e5956c7ebcd4402c23e6,
// surface/surface_point_solve/p2.rs: FindPolygonGuess, FindRoughGuess and RefinePatchByGrid.

namespace TedToolkit.Geometry;

internal readonly record struct NativeImportMinimumGuess(Point2d Parameters, int IndexU, int IndexV);

public sealed partial class BSplineSurface
{
    /// <summary>Reads the SolidCraft flat-provider rough Minimize guess and its control-net cell.</summary>
    /// <remarks>
    /// A clamped polynomial STEP carrier imported through SMLib's flat arrays carries explicit unit
    /// weights and activates the rational-net suspicion check in <c>Net::shape</c>. The caller
    /// supplies this property of the temporary provider representation. Refinement and local
    /// solving follow the returned guess.
    /// </remarks>
    internal NativeImportMinimumGuess ReadNativeImportMinimumGuess(Point3d target, Bounds2d chart,
        double callerZone, bool providerHasRationalNet)
    {
        const double bigDistance = 1e20;
        const double zero = 1e-12;
        var triangle = ReadControlNetPointSeed(target, chart);
        var polygon = new NativeImportMinimumGuess(triangle.Parameters, triangle.IndexU, triangle.IndexV);
        if (!providerHasRationalNet && !triangle.IsSuspicious)
            return polygon;

        var spacing = 0d;
        var legs = 0;
        var bestDistance = bigDistance;
        var bestU = 0;
        var bestV = 0;
        var tiedU = -1;
        var tiedV = -1;
        var ties = 0;
        for (var u = 0; u < ControlPointCountU; u++)
        for (var v = 0; v < ControlPointCountV; v++)
        {
            var site = Control(u, v);
            if (u > 0)
            {
                spacing += Distance(site, Control(u - 1, v));
                legs++;
            }
            if (v > 0)
            {
                spacing += Distance(site, Control(u, v - 1));
                legs++;
            }
            var distance = Distance(target, site);
            if (distance < bestDistance - zero)
            {
                bestDistance = distance;
                (bestU, bestV) = (u, v);
                ties = 0;
                (tiedU, tiedV) = (-1, -1);
            }
            else if (distance < bestDistance + zero)
            {
                ties++;
                (tiedU, tiedV) = (bestU, bestV);
                (bestU, bestV) = (u, v);
            }
        }

        var polygonScore = Score(polygon.Parameters);
        var near = (spacing / legs) / 100.0;
        if (triangle.Distance < near && polygonScore < near)
            return polygon;

        (bestU, bestV) = ChooseControlNetSeam(bestU, bestV, target);
        var leg = LegGuess(bestU, bestV);
        if (ties >= 2 && ties == ControlPointCountU - 1 && tiedV == bestV)
            ChooseTiedLeg(alongU: true);
        else if (ties >= 2 && ties == ControlPointCountV - 1 && tiedU == bestU)
            ChooseTiedLeg(alongU: false);
        leg = chart.Clamp(leg);
        var legScore = Score(leg);
        if (!(polygonScore < legScore))
        {
            polygon = new(leg, bestU, bestV);
            polygonScore = legScore;
        }

        var gridU = Math.Min(7, ControlPointCountU);
        var gridV = Math.Min(7, ControlPointCountV);
        var subdomain = chart;
        var domainWidth = chart.Width;
        var domainHeight = chart.Height;
        var grid = chart.Min;
        var gridScore = bigDistance;
        var longStepSquared = (0.10 * 0.10) * (chart.Width * chart.Width + chart.Height * chart.Height);
        for (var pass = 0; pass < 3; pass++)
        {
            for (var u = 0; u < gridU; u++)
            for (var v = 0; v < gridV; v++)
            {
                var point = new Point2d(subdomain.U.Evaluate((double)u / (gridU - 1)),
                    subdomain.V.Evaluate((double)v / (gridV - 1)));
                var score = Score(point);
                if (TryPlaneStep(point, out var stride))
                {
                    var first = chart.Clamp(new(point.X + stride.X, point.Y + stride.Y));
                    var firstScore = Score(first);
                    if (stride.LengthSquared > longStepSquared && TryPlaneStep(first, out var correction))
                    {
                        var second = chart.Clamp(new(first.X + correction.X, first.Y + correction.Y));
                        var secondScore = Score(second);
                        if (secondScore < firstScore)
                            (first, firstScore) = (second, secondScore);
                    }
                    if (firstScore < score)
                        (point, score) = (first, firstScore);
                }
                if (score < gridScore)
                    (grid, gridScore) = (point, score);
            }

            domainWidth *= 1.0 / (gridU - 1) + 0.01;
            domainHeight *= 1.0 / (gridV - 1) + 0.01;
            subdomain = new(chart.Clamp(new(grid.X - domainWidth, grid.Y - domainHeight)),
                chart.Clamp(new(grid.X + domainWidth, grid.Y + domainHeight)));
            gridU -= (gridU > 4 ? 1 : 0) + (gridU > 2 ? 1 : 0);
            gridV -= (gridV > 4 ? 1 : 0) + (gridV > 2 ? 1 : 0);
        }

        return gridScore < polygonScore ? polygon with { Parameters = grid } : polygon;

        Point3d Control(int u, int v) => _controlPoints[u * _countV + v];

        Point2d LegGuess(int u, int v)
        {
            var an = Control(u, v);
            var downU = u > 0 ? Shift(Control(u - 1, v)) : 0;
            var upU = u + 1 < ControlPointCountU ? Shift(Control(u + 1, v)) : 0;
            var downV = v > 0 ? Shift(Control(u, v - 1)) : 0;
            var upV = v + 1 < ControlPointCountV ? Shift(Control(u, v + 1)) : 0;
            return new(InterpolateLeg(_knotsU, DegreeU, u, upU - downU),
                InterpolateLeg(_knotsV, DegreeV, v, upV - downV));

            double Shift(Point3d neighbor)
            {
                var direction = neighbor.OffsetFrom(an);
                var squared = direction.LengthSquared;
                return squared < 1e-24 ? 0 : Math.Clamp(target.OffsetFrom(an).Dot(direction) / squared, 0, .5);
            }
        }

        void ChooseTiedLeg(bool alongU)
        {
            var best = bigDistance;
            var limit = alongU ? ControlPointCountU : ControlPointCountV;
            for (var i = 0; i < limit; i++)
            {
                var candidate = alongU ? LegGuess(i, bestV) : LegGuess(bestU, i);
                var score = Score(candidate);
                if (score < best)
                {
                    best = score;
                    leg = candidate;
                    if (alongU)
                        bestU = i;
                    else
                        bestV = i;
                    if (score < callerZone)
                        return;
                }
            }
        }

        double Score(Point2d point) => Distance(target, Evaluate(point.X, point.Y));

        bool TryPlaneStep(Point2d point, out Vector2d stride)
        {
            var (s, su, sv) = EvaluateWithDerivatives(point.X, point.Y, SplineKnotSide.Right, SplineKnotSide.Right);
            var gap = target.OffsetFrom(s);
            var uu = su.Dot(su);
            var uv = su.Dot(sv);
            var vv = sv.Dot(sv);
            var determinant = uu * vv - uv * uv;
            var f = su.Dot(gap);
            var g = sv.Dot(gap);
            var du = f * vv - g * uv;
            var dv = uu * g - uv * f;
            stride = default;
            if (determinant == 0 || Math.Abs(determinant) < Math.Abs(du) * zero ||
                Math.Abs(determinant) < Math.Abs(dv) * zero)
                return false;
            stride = new(du / determinant, dv / determinant);
            return true;
        }

        static double InterpolateLeg(ReadOnlySpan<double> knots, int degree, int index, double shift)
        {
            var start = Greville(knots, degree, index);
            if (Math.Abs(shift) <= 1e-6)
                return start;
            var other = Greville(knots, degree, index + Math.Sign(shift));
            shift = Math.Abs(shift);
            return (1 - shift) * start + shift * other;

            static double Greville(ReadOnlySpan<double> knots, int degree, int index)
            {
                var sum = 0d;
                for (var i = 1; i <= degree; i++)
                    sum += knots[index + i];
                return sum / degree;
            }
        }

        static double Distance(Point3d a, Point3d b) => Math.Sqrt(a.OffsetFrom(b).LengthSquared);
    }
}
