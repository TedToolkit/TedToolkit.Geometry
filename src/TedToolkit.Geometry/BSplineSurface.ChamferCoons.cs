// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts coons_chamfer and coons_bilinear in SolidCore's blend/blend_corner/mixed/algebra.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal static BSplineSurface CreateChamferCoonsPatch(HomogeneousBSplineCurve uAtMinimumV,
        HomogeneousBSplineCurve uAtMaximumV, HomogeneousBSplineCurve vAtMinimumU,
        HomogeneousBSplineCurve vAtMaximumU, double tolerance)
    {
        var (degreeU, knotsU, uParameters, c0, c1) = PrepareChamferAxis(uAtMinimumV, uAtMaximumV);
        var (degreeV, knotsV, vParameters, d0, d1) = PrepareChamferAxis(vAtMinimumU, vAtMaximumU);
        var x = c0[0];
        var a = c0[^1];
        var v = c1[0];
        var p = c1[^1];
        if (!a.TryGetCartesianPoint(out var wallStart) || !v.TryGetCartesianPoint(out var seamStart) ||
            !p.TryGetCartesianPoint(out var seamEnd))
            throw new ArgumentException("The chamfer boundaries require finite corners.");

        var wallNormal = seamStart.OffsetFrom(seamEnd).Cross(wallStart.OffsetFrom(seamEnd));
        var weighted = wallNormal.TryNormalizeDirection(out var normal);
        var heightAtStart = Height(d0[0]);
        weighted = weighted && OnWall(uAtMaximumV) && OnWall(vAtMaximumU) &&
            Math.Abs(heightAtStart / x.Weight) > tolerance;
        var transverse = new double[d0.Length];
        for (var j = 0; j < transverse.Length; j++)
            transverse[j] = weighted && j != transverse.Length - 1 ? Height(d0[j]) / heightAtStart : 1 - vParameters[j];

        var points = new Point3d[checked(c0.Length * d0.Length)];
        var weights = new double[points.Length];
        for (var i = 0; i < c0.Length; i++)
        {
            var u = uParameters[i];
            var lowerChord = Chord(x, a, u);
            var upperChord = Chord(v, p, u);
            var lowerDelta = c0[i].Numerator.Subtract(lowerChord.Numerator);
            var upperDelta = c1[i].Numerator.Subtract(upperChord.Numerator);
            for (var j = 0; j < d0.Length; j++)
            {
                // Scaling the lower correction by the side's height keeps the patch behind the wall.
                var phi = transverse[j];
                var strip = Chord(d0[j], d1[j], u);
                var control = new HomogeneousPoint3d(
                    strip.Numerator.Add(lowerDelta.Scale(phi)).Add(upperDelta.Scale(1 - phi)),
                    strip.Weight + phi * (c0[i].Weight - lowerChord.Weight) + (1 - phi) * (c1[i].Weight - upperChord.Weight));
                var index = i * d0.Length + j;
                if (control.Weight <= 0 || !control.TryGetCartesianPoint(out points[index]))
                    throw new ArithmeticException("The chamfer patch has an invalid homogeneous control.");
                weights[index] = control.Weight;
            }
        }
        return new(degreeU, degreeV, points, knotsU, knotsV, weights);

        double Height(HomogeneousPoint3d point) =>
            point.Numerator.Subtract(seamEnd.OffsetFrom(default).Scale(point.Weight)).Dot(normal);

        bool OnWall(HomogeneousBSplineCurve curve)
        {
            foreach (var control in curve.ControlPoints)
                if (control.Weight <= 0 || !(Math.Abs(Height(control) / control.Weight) <= tolerance))
                    return false;
            return true;
        }

        static HomogeneousPoint3d Chord(HomogeneousPoint3d start, HomogeneousPoint3d end, double t) =>
            new(start.Numerator.Scale(1 - t).Add(end.Numerator.Scale(t)), (1 - t) * start.Weight + t * end.Weight);
    }

    private static (int Degree, double[] Knots, double[] Parameters, HomogeneousPoint3d[] First,
        HomogeneousPoint3d[] Last) PrepareChamferAxis(HomogeneousBSplineCurve first, HomogeneousBSplineCurve last)
    {
        if (first.DomainStart != 0 || first.DomainEnd != 1 || last.DomainStart != 0 || last.DomainEnd != 1)
            throw new ArgumentException("Every chamfer side must have the domain [0, 1].");

        var breaks = new SortedSet<double> { 0, 1 };
        AddBreaks(first.Knots);
        AddBreaks(last.Knots);
        var stations = breaks.ToArray();
        var degree = Math.Max(1, Math.Max(first.Degree, last.Degree));
        var count = checked((stations.Length - 1) * degree + 1);
        var knots = new double[checked(count + degree + 1)];
        var parameters = new double[count];
        var firstControls = new HomogeneousPoint3d[count];
        var lastControls = new HomogeneousPoint3d[count];
        for (var span = 0; span < stations.Length - 1; span++)
        {
            var interval = new ParameterInterval(stations[span], stations[span + 1]);
            var index = span * degree;
            knots.AsSpan(index + 1, degree).Fill(interval.Min);
            first.Extract(interval).ElevateDegree(degree).ControlPoints.CopyTo(firstControls.AsSpan(index));
            last.Extract(interval).ElevateDegree(degree).ControlPoints.CopyTo(lastControls.AsSpan(index));
            for (var i = 0; i < degree; i++)
                parameters[index + i] = interval.Evaluate((double)i / degree);
        }
        parameters[^1] = 1;
        knots.AsSpan(count).Fill(1);
        return (degree, knots, parameters, firstControls, lastControls);

        void AddBreaks(ReadOnlySpan<double> knots)
        {
            foreach (var knot in knots)
                if (knot is > 0 and < 1)
                    breaks.Add(knot);
        }
    }
}
