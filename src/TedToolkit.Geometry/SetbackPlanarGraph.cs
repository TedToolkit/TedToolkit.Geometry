// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the G1 graph's energy, degree search, and certification in SolidCore's blend/blend_setback/graph.rs.

namespace TedToolkit.Geometry;

internal sealed record SetbackFill(int Degree, BSplineSurface[] Patches);

internal readonly record struct SetbackGraphWork(int Solves, long RowsBuilt, int PeakRowsHeld, long Steps)
{
    internal SetbackGraphWork Accumulate(SetbackGraphWork other) => new(
        Solves + other.Solves, RowsBuilt + other.RowsBuilt, Math.Max(PeakRowsHeld, other.PeakRowsHeld),
        Steps + other.Steps);
}

internal static class SetbackPlanarGraph
{
    private const int HighestDegree = 9;
    private const int LowestDegree = 3;

    internal static SetbackFill? Create(SetbackGraphBoundary boundary, double tolerance) =>
        Create(boundary, tolerance, out _, out _);

    internal static SetbackFill? Create(SetbackGraphBoundary boundary, double tolerance, out SetbackGraphWork work,
        out bool uncertified)
    {
        work = default;
        uncertified = false;
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var count = boundary.Rounds.Length;
        var cycle = Enumerable.Range(0, count).ToArray();
        SetbackBezierNet[]? degreeNine = null;
        foreach (var degree in new[] { HighestDegree }.Concat(Enumerable.Range(LowestDegree, HighestDegree - LowestDegree)))
        {
            var model = SetbackGraphModel.Create(boundary, degree);
            var magnitude = 0d;
            foreach (var offset in model.PlaneOffsets)
                magnitude = Math.Max(magnitude, Math.Abs(offset));
            var affine = SetbackAffineSystem.Solve(model.PlaneEquations, model.PlaneOffsets, 1e-9 * (1 + magnitude));
            if (affine is null || affine.FreeDirections.RowCount == 0)
                continue;

            var rows = SetbackSectorConstraints.CreatePlanarRows(model.Patches, boundary.Axis, model.SingularAngles,
                affine.Particular, affine.FreeDirections, out _);
            if (rows is null)
                return null;
            var (hessian, linear) = SetbackBendingEnergy.ReadQuadratic(model.Patches, affine, boundary.Axis);
            var result = SetbackQuadraticProgram.Solve(hessian, linear, rows, 1e-13, accountForRounding: false, out var qp);
            work = work.Accumulate(new(1, qp.Materializations, qp.PeakRowsHeld, qp.Steps));
            if (result.Status == SetbackQuadraticStatus.ProvenInfeasible && degree == HighestDegree)
                break;
            if (result.Solution is not { } solution)
                continue;
            var variables = affine.Evaluate(solution);
            var nets = new SetbackBezierNet[model.Patches.Length];
            for (var i = 0; i < nets.Length; i++)
                nets[i] = model.Patches[i].Evaluate(variables, boundary.Axis);
            if (!SnapFaceColumns(nets, boundary.Planes, count, tolerance))
                return null;
            var onPlane = SetbackPatchConvexity.ReadPlanarSeams(nets, count, boundary.Planes, cycle);
            if (SetbackPatchConvexity.FindFirstUncertified(nets, onPlane, boundary.Axis) is not null)
                continue;
            if (degree == HighestDegree)
                degreeNine = nets;
            else
                return ToWorld(nets, boundary, degree);
        }
        if (degreeNine is not null)
            return ToWorld(degreeNine, boundary, HighestDegree);
        uncertified = true;
        return null;
    }

    private static bool SnapFaceColumns(SetbackBezierNet[] nets, SetbackSupportPlane[] planes, int count, double? tolerance)
    {
        for (var patch = 0; patch < count; patch++)
        {
            var net = nets[patch];
            var points = net.Controls.ToArray();
            var width = net.DegreeV + 1;
            for (var row = 2; row <= net.DegreeU; row++)
            for (var column = 0; column <= 1; column++)
            for (var side = 0; side <= 1; side++)
            {
                var plane = planes[(patch + side) % count];
                var i = row * width + (side == 0 ? column : width - 1 - column);
                if (tolerance is { } limit && !(Math.Abs(SetbackGraphBoundary.Offset(points[i], plane)) <= limit * points[i].Weight))
                    return false;
                points[i] = SetbackGraphBoundary.Snap(points[i], plane);
            }
            nets[patch] = new(net.DegreeU, net.DegreeV, points);
        }
        return true;
    }

    private static SetbackFill ToWorld(SetbackBezierNet[] nets, SetbackGraphBoundary boundary, int degree)
    {
        var origin = boundary.Origin.OffsetFrom(default);
        for (var i = 0; i < nets.Length; i++)
        {
            var net = nets[i];
            var points = net.Controls.ToArray();
            for (var j = 0; j < points.Length; j++)
                points[j] = new(points[j].Numerator.Add(origin.Scale(points[j].Weight)), points[j].Weight);
            nets[i] = new(net.DegreeU, net.DegreeV, points);
        }
        SnapFaceColumns(nets, boundary.WorldPlanes, boundary.Rounds.Length, tolerance: null);
        return new(degree, Array.ConvertAll(nets, net => net.ToSurface()));
    }
}
