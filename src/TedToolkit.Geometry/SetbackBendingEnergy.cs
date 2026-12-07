// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the common bending energy in SolidCore's blend/blend_setback.rs.

namespace TedToolkit.Geometry;

internal static class SetbackBendingEnergy
{
    // SolidCore's eight-point Gauss rule is already mapped to [0, 1].
    private static readonly GaussLegendreNode[] Integration =
    [
        new(.019855071751231856, .05061426814518813), new(.10166676129318664, .11119051722668724),
        new(.2372337950418355, .15685332293894363), new(.4082826787521751, .18134189168918100),
        new(.5917173212478249, .18134189168918100), new(.7627662049581645, .15685332293894363),
        new(.8983332387068134, .11119051722668724), new(.9801449282487681, .05061426814518813),
    ];

    internal static int SampleCount => Integration.Length * Integration.Length * 9;

    internal static void Read(SetbackBezierNet net, Span<double> rows, bool includeControlNet = false)
    {
        var surface = new HomogeneousBSplineSurface(net.DegreeU, net.DegreeV, net.Controls,
            BernsteinPolynomial.UnitKnots(net.DegreeU + 1), BernsteinPolynomial.UnitKnots(net.DegreeV + 1));
        var index = 0;
        var rootTwo = Math.Sqrt(2);
        foreach (var u in Integration)
        foreach (var v in Integration)
        {
            var jet = surface.EvaluateJet(u.Location, v.Location);
            var weight = Math.Sqrt(u.Weight * v.Weight);
            rows[index++] = weight * jet.DerivativeUU.X;
            rows[index++] = weight * rootTwo * jet.DerivativeUV.X;
            rows[index++] = weight * jet.DerivativeVV.X;
            rows[index++] = weight * jet.DerivativeUU.Y;
            rows[index++] = weight * rootTwo * jet.DerivativeUV.Y;
            rows[index++] = weight * jet.DerivativeVV.Y;
            rows[index++] = weight * jet.DerivativeUU.Z;
            rows[index++] = weight * rootTwo * jet.DerivativeUV.Z;
            rows[index++] = weight * jet.DerivativeVV.Z;
        }
        if (includeControlNet)
            ReadControlNet(net, rows[index..]);
    }

    internal static (DenseMatrix Hessian, double[] Linear) ReadQuadratic(SetbackAffinePatch[] patches,
        SetbackAffineSystem affine, Vector3d axis, bool includeControlNet = false)
    {
        var count = affine.Particular.Length;
        var offsets = new int[patches.Length + 1];
        for (var p = 0; p < patches.Length; p++)
            offsets[p + 1] = checked(offsets[p] + SampleCount + (includeControlNet ? CountControlRows(patches[p].Base) : 0));
        var samplesAcrossPatches = offsets[^1];
        var fixedEnergy = new double[samplesAcrossPatches];
        var energy = new DenseMatrix(samplesAcrossPatches, count);
        var unit = new double[count];
        for (var p = 0; p < patches.Length; p++)
        {
            var patch = patches[p];
            var start = offsets[p];
            var samples = offsets[p + 1] - start;
            var buffer = new double[samples];
            var baseRows = fixedEnergy.AsSpan(start, samples);
            Read(patch.Base, baseRows, includeControlNet);
            foreach (var height in patch.Heights)
            {
                var variable = height.Variable;
                unit[variable] = 1;
                Read(patch.Evaluate(unit, axis), buffer, includeControlNet);
                unit[variable] = 0;
                for (var i = 0; i < samples; i++)
                    energy[start + i, variable] += buffer[i] - baseRows[i];
            }
        }

        var free = affine.FreeDirections.RowCount;
        var reduced = new DenseMatrix(samplesAcrossPatches, free);
        for (var i = 0; i < samplesAcrossPatches; i++)
        {
            var row = energy.GetRowSpan(i);
            for (var variable = 0; variable < count; variable++)
                fixedEnergy[i] += row[variable] * affine.Particular[variable];
            for (var f = 0; f < free; f++)
            {
                var direction = affine.FreeDirections.GetRowSpan(f);
                var sum = 0d;
                for (var variable = 0; variable < count; variable++)
                    sum += row[variable] * direction[variable];
                reduced[i, f] = sum;
            }
        }

        var hessian = new DenseMatrix(free, free);
        var linear = new double[free];
        var trace = 0d;
        for (var i = 0; i < free; i++)
        {
            for (var j = i; j < free; j++)
            {
                var sum = 0d;
                for (var sample = 0; sample < samplesAcrossPatches; sample++)
                    sum += reduced[sample, i] * reduced[sample, j];
                hessian[j, i] = hessian[i, j] = 2 * sum;
            }
            var linearSum = 0d;
            for (var sample = 0; sample < samplesAcrossPatches; sample++)
                linearSum += reduced[sample, i] * fixedEnergy[sample];
            linear[i] = 2 * linearSum;
            trace += hessian[i, i];
        }
        for (var i = 0; i < free; i++)
            hessian[i, i] += 1e-12 * trace / free;
        return (hessian, linear);
    }

    private static int CountControlRows(SetbackBezierNet net)
    {
        var (u, v) = (net.DegreeU, net.DegreeV);
        return checked(3 * (Math.Max(0, u - 1) * (v + 1) + u * v + (u + 1) * Math.Max(0, v - 1)));
    }

    private static void ReadControlNet(SetbackBezierNet net, Span<double> rows)
    {
        var (u, v) = (net.DegreeU, net.DegreeV);
        var width = v + 1;
        var points = new Vector3d[net.Controls.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var control = net.Controls[i];
            points[i] = control.Numerator.Divide(control.Weight);
        }
        var weightU = Math.Sqrt((double)u * u * Math.Max(0, u - 1) / (v + 1));
        var weightMixed = Math.Sqrt(2d * u * v);
        var weightV = Math.Sqrt((double)v * v * Math.Max(0, v - 1) / (u + 1));
        var index = 0;
        for (var i = 1; i < u; i++)
        for (var j = 0; j <= v; j++)
            Append(rows, ref index, At(i + 1, j).Subtract(At(i, j).Scale(2)).Add(At(i - 1, j)), weightU);
        for (var i = 0; i < u; i++)
        for (var j = 0; j < v; j++)
            Append(rows, ref index, At(i + 1, j + 1).Subtract(At(i + 1, j)).Subtract(At(i, j + 1)).Add(At(i, j)), weightMixed);
        for (var i = 0; i <= u; i++)
        for (var j = 1; j < v; j++)
            Append(rows, ref index, At(i, j + 1).Subtract(At(i, j).Scale(2)).Add(At(i, j - 1)), weightV);

        Vector3d At(int i, int j) => points[i * width + j];

        static void Append(Span<double> target, ref int position, Vector3d vector, double weight)
        {
            target[position++] = weight * vector.X;
            target[position++] = weight * vector.Y;
            target[position++] = weight * vector.Z;
        }
    }
}
