// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar G2 branch of fill_hole_with in SolidCore's blend/blend_setback.rs.

namespace TedToolkit.Geometry;

internal static class SetbackHahnFill
{
    internal static SetbackFill? Create(SetbackHahnBoundary boundary, double tolerance)
    {
        for (var degree = SetbackHahnBoundary.PatchDegree; degree <= 9; degree++)
        {
            var model = new SetbackHahnModel(boundary, degree);
            var variables = new double[model.VariableCount];
            var basis = model.Evaluate(variables);
            var fixedConditions = ReadConditions(basis, boundary);
            var fixedEnergy = ReadEnergy(basis);
            var conditions = new DenseMatrix(fixedConditions.Length, variables.Length);
            var energy = new DenseMatrix(fixedEnergy.Length, variables.Length);
            for (var i = 0; i < variables.Length; i++)
            {
                variables[i] = 1;
                var unit = model.Evaluate(variables);
                variables[i] = 0;
                var conditionColumn = ReadConditions(unit, boundary);
                var energyColumn = ReadEnergy(unit);
                for (var j = 0; j < conditionColumn.Length; j++)
                    conditions[j, i] = conditionColumn[j] - fixedConditions[j];
                for (var j = 0; j < energyColumn.Length; j++)
                    energy[j, i] = energyColumn[j] - fixedEnergy[j];
            }

            var size = MaximumMagnitude(fixedConditions);
            var affine = SetbackAffineSystem.Solve(conditions, Array.ConvertAll(fixedConditions, c => -c), 1e-9 * (1 + size));
            if (affine is null || affine.FreeDirections.RowCount == 0)
                continue;
            var solution = MinimizeEnergy(affine, energy, fixedEnergy);
            if (solution is null)
                continue;
            var fill = model.Evaluate(affine.Evaluate(solution));
            if (!(MaximumMagnitude(ReadConditions(fill, boundary)) <= 1e-3 * tolerance))
                continue;

            var patches = Array.ConvertAll(fill, net => net.ToSurface());
            CheckRegularity(fill, patches, boundary.Planes, tolerance);
            return new(degree, patches);
        }
        return null;
    }

    private static double[] ReadConditions(SetbackBezierNet[] nets, SetbackHahnBoundary boundary)
    {
        var planes = boundary.Planes;
        var result = new double[planes.Length * 6 * (boundary.FaceOrder + 1)];
        var row = 0;
        for (var i = 0; i < planes.Length; i++)
        {
            var net = nets[i];
            var next = (i + 1) % planes.Length;
            for (var u = 3; u <= net.DegreeU; u++)
            for (var v = 0; v <= boundary.FaceOrder; v++)
            {
                result[row++] = SetbackGraphBoundary.Offset(net[u, v], planes[i]);
                result[row++] = SetbackGraphBoundary.Offset(net[u, net.DegreeV - v], planes[next]);
            }
        }
        return result;
    }

    private static double[] ReadEnergy(SetbackBezierNet[] nets)
    {
        var samples = SetbackBendingEnergy.SampleCount;
        var result = new double[nets.Length * samples];
        for (var i = 0; i < nets.Length; i++)
            SetbackBendingEnergy.Read(nets[i], result.AsSpan(i * samples, samples));
        return result;
    }

    private static double[]? MinimizeEnergy(SetbackAffineSystem affine, DenseMatrix energy, double[] constant)
    {
        var directions = affine.FreeDirections;
        var matrix = new DenseMatrix(energy.RowCount, directions.RowCount);
        var right = new double[energy.RowCount];
        for (var i = 0; i < energy.RowCount; i++)
        {
            var row = energy.GetRowSpan(i);
            var offset = constant[i];
            for (var j = 0; j < row.Length; j++)
                offset += row[j] * affine.Particular[j];
            right[i] = -offset;
            for (var j = 0; j < directions.RowCount; j++)
            {
                var direction = directions.GetRowSpan(j);
                var dot = 0d;
                for (var k = 0; k < row.Length; k++)
                    dot += row[k] * direction[k];
                matrix[i, j] = dot;
            }
        }
        return SetbackLeastSquares.Solve(matrix, right, 1e-12);
    }

    private static void CheckRegularity(SetbackBezierNet[] nets, BSplineSurface[] patches, SetbackSupportPlane[] planes, double tolerance)
    {
        var outward = default(Vector3d);
        foreach (var plane in planes)
            outward = outward.Add(plane.Normal);
        if (!outward.TryNormalizeDirection(out var cornerNormal))
            throw new ArgumentException("The support planes do not define an outward normal.");
        var facing = 0;
        for (var i = 0; i < nets.Length; i++)
        {
            var direction = cornerNormal;
            if (i < planes.Length && !planes[i].Normal.Add(planes[(i + 1) % planes.Length].Normal).TryNormalizeDirection(out direction))
                throw new ArgumentException("Two support planes fold onto each other.");
            var sign = SetbackPatchConvexity.CertifyNormalSide(nets[i], direction);
            if (sign == 0 || (facing != 0 && facing != sign))
                throw new ArgumentException("The G2 fill's normals are not certified regular and consistently oriented.");
            facing = sign;
        }

        for (var i = 0; i < planes.Length; i++)
        {
            var p = patches[i].Evaluate(1, .25);
            var q = patches[planes.Length + i].Evaluate(1, .5);
            if (!(p.OffsetFrom(q).Length <= tolerance))
                throw new ArgumentException("A G2 setback patch does not meet the interior.");
        }
    }

    private static double MaximumMagnitude(ReadOnlySpan<double> values)
    {
        var result = 0d;
        foreach (var value in values)
            result = Math.Max(result, Math.Abs(value));
        return result;
    }
}
