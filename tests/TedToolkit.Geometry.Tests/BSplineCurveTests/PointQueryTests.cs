// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors my_test_cp_nurb in tests/prog_test/src/smCurveTest.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class PointQueryTests
{
    [Test]
    public async Task Should_solve_the_original_point_query_grids_on_planar_and_transformed_curves()
    {
        await CheckGrid(-8, CurvePointQuery.Closest, 5, 19, 1);
        await CheckGrid(-8, CurvePointQuery.Closest, 5, 1, 19, transformed: true);
        await CheckGrid(-4, CurvePointQuery.Normal, 5, 5, 1);
        await CheckGrid(-4, CurvePointQuery.Normal, 5, 1, 5, transformed: true, yScale: .5);
        await CheckGrid(0, CurvePointQuery.Farthest, 5, 5, 1);
        await CheckGrid(0, CurvePointQuery.Farthest, 5, 1, 5, transformed: true);
        await CheckGrid(4, CurvePointQuery.AtDistance, 5, 5, 1);
        await CheckGrid(4, CurvePointQuery.AtDistance, 5, 1, 5, transformed: true);
    }

    private static async Task CheckGrid(double xOffset, CurvePointQuery query, int countX, int countY, int countZ,
        bool transformed = false, double yScale = 1)
    {
        const int degree = 3;
        const int count = 21;
        const double tolerance = 1e-5;
        int[] xPattern = [-1, 0, 1, 0];
        var points = new Point3d[count];
        for (var i = 0; i < count; i++)
        {
            var x = xPattern[i % 4] + xOffset;
            var y = Math.Clamp(i * .5, .5, 9.5) - 5;
            points[i] = transformed ? new(x, 7, yScale * y - 5) : new(x, y, 0);
        }
        var knots = new double[count + degree + 1];
        for (var i = degree + 1; i < count; i++)
            knots[i] = (i - degree) / (double)(count - degree + 1);
        knots.AsSpan(count).Fill(1);
        var curve = new BSplineCurve(degree, points, knots);
        var bounds = points.Aggregate(Bounds3d.Empty, (box, point) => box.Include(point));
        var diagonal = Distance(bounds.Min, bounds.Max) / 10;
        var options = new CurvePointSearchOptions(query, tolerance,
            DistanceLimit: query is CurvePointQuery.Closest or CurvePointQuery.Farthest ? diagonal : null)
        {
            TargetDistance = diagonal,
        };
        for (var i = 0; i < countX; i++)
        {
            for (var j = 0; j < countY; j++)
            {
                for (var k = 0; k < countZ; k++)
                {
                    var target = new Point3d(AtGrid(bounds.X, countX, i), AtGrid(bounds.Y, countY, j),
                        AtGrid(bounds.Z, countZ, k));
                    var solutions = curve.SolvePoint(target, options);
                    foreach (var solution in solutions)
                    {
                        var (parameter, point, distance) = (solution.Parameters.Min, solution.Point, solution.Distance);
                        var jet = curve.EvaluateWithDerivative(parameter, solution.Side);
                        await Assert.That(parameter is >= 0 and <= 1 && point == jet.Point).IsTrue();
                        await Assert.That(Math.Abs(distance - Distance(target, point))).IsLessThanOrEqualTo(1e-12);
                        if (query == CurvePointQuery.AtDistance)
                            await Assert.That(Math.Abs(distance - diagonal)).IsLessThanOrEqualTo(tolerance);
                        if (query == CurvePointQuery.Normal)
                            await Assert.That(NormalResidual(target, jet.Point, jet.Derivative)).IsLessThanOrEqualTo(1e-9);
                    }
                    if (query == CurvePointQuery.Farthest)
                        await Assert.That(solutions.Length > 0).IsTrue();
                }
            }
        }
    }

    private static double AtGrid(ParameterInterval bounds, int count, int index) =>
        count < 2 ? bounds.Min : bounds.Min + index * (bounds.Length / (count - 1 + 1e-12));

    private static double Distance(Point3d first, Point3d second) =>
        double.Hypot(double.Hypot(first.X - second.X, first.Y - second.Y), first.Z - second.Z);

    private static double NormalResidual(Point3d target, Point3d point, Vector3d tangent)
    {
        var length = double.Hypot(double.Hypot(tangent.X, tangent.Y), tangent.Z);
        return length == 0 ? 0 : Math.Abs((point.X - target.X) * (tangent.X / length) +
            (point.Y - target.Y) * (tangent.Y / length) + (point.Z - target.Z) * (tangent.Z / length));
    }
}
