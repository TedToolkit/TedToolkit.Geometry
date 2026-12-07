// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the homogeneous fundamental forms and certificate in SolidCore's blend/blend_setback/certify.rs.

namespace TedToolkit.Geometry;

internal sealed class SetbackBezierNet
{
    private readonly HomogeneousPoint3d[] _controls;

    internal SetbackBezierNet(int degreeU, int degreeV, ReadOnlySpan<HomogeneousPoint3d> controls)
    {
        if (degreeU < 0 || degreeV < 0 || controls.Length != (degreeU + 1L) * (degreeV + 1L))
            throw new ArgumentException("The control grid must match the two degrees.", nameof(controls));
        DegreeU = degreeU;
        DegreeV = degreeV;
        _controls = controls.ToArray();
    }

    internal int DegreeU { get; }
    internal int DegreeV { get; }
    internal ReadOnlySpan<HomogeneousPoint3d> Controls => _controls;
    internal HomogeneousPoint3d this[int u, int v] => _controls[u * (DegreeV + 1) + v];

    internal BernsteinTensor[] ReadHomogeneousCoordinates()
    {
        double[][] coefficients = [new double[_controls.Length], new double[_controls.Length], new double[_controls.Length],
            new double[_controls.Length]];
        for (var i = 0; i < _controls.Length; i++)
        {
            coefficients[0][i] = _controls[i].Numerator.X;
            coefficients[1][i] = _controls[i].Numerator.Y;
            coefficients[2][i] = _controls[i].Numerator.Z;
            coefficients[3][i] = _controls[i].Weight;
        }
        return Array.ConvertAll(coefficients, data => new BernsteinTensor(DegreeU, DegreeV, data));
    }

    internal static SetbackBezierNet FromSurface(BSplineSurface surface)
    {
        if (surface.ControlPointCountU != surface.DegreeU + 1 || surface.ControlPointCountV != surface.DegreeV + 1)
            throw new ArgumentException("A setback patch needs a single Bézier span in each direction.", nameof(surface));
        var points = surface.ControlPoints;
        var weights = surface.Weights;
        var controls = new HomogeneousPoint3d[points.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = HomogeneousPoint3d.FromCartesian(points[i], weights.IsEmpty ? 1 : weights[i]);
        return new(surface.DegreeU, surface.DegreeV, controls);
    }

    internal BSplineSurface ToSurface()
    {
        var points = new Point3d[_controls.Length];
        var weights = new double[_controls.Length];
        var rational = false;
        for (var i = 0; i < _controls.Length; i++)
        {
            var control = _controls[i];
            if (!(control.Weight > 0) || !control.TryGetCartesianPoint(out points[i]))
                throw new ArgumentException("The patch controls need finite projections and positive weights.");
            weights[i] = control.Weight;
            rational |= control.Weight != 1;
        }
        return new(DegreeU, DegreeV, points, BernsteinPolynomial.UnitKnots(DegreeU + 1),
            BernsteinPolynomial.UnitKnots(DegreeV + 1), rational ? weights : []);
    }
}

internal readonly record struct SetbackHeightBasis(int Variable, BernsteinTensor Coefficients);

internal sealed record SetbackAffinePatch(SetbackBezierNet Base, SetbackHeightBasis[] Heights)
{
    internal SetbackBezierNet Evaluate(ReadOnlySpan<double> variables, Vector3d axis)
    {
        var points = Base.Controls.ToArray();
        foreach (var basis in Heights)
        {
            var height = variables[basis.Variable];
            if (height == 0)
                continue;
            var coefficients = basis.Coefficients.Controls;
            for (var i = 0; i < points.Length; i++)
                points[i] = new(points[i].Numerator.Add(axis.Scale(height * coefficients[i])), points[i].Weight);
        }
        return new(Base.DegreeU, Base.DegreeV, points);
    }
}

internal readonly record struct SetbackSupportPlane(Point3d Point, Vector3d Normal);

internal sealed record SetbackCurvatureNumerators(BernsteinTensor L, BernsteinTensor M, BernsteinTensor N, BernsteinTensor Orientation);

// Each array in HeightTerms corresponds to L, M, or N. Its terms follow the patch's height basis order.
internal sealed record SetbackAffineCurvatures(SetbackCurvatureNumerators Base, BernsteinTensor[][] HeightTerms);

internal static class SetbackPatchConvexity
{
    private const double RelativeCertificateTolerance = 1e-12;
    internal const int GraphSubdivisionDepth = 6;

    internal static SetbackCurvatureNumerators ReadCurvature(SetbackBezierNet net, Vector3d axis)
    {
        var products = new BernsteinTensor.Products();
        var rows = PatchRows.Create(net, axis);
        var minors = ReadMinors(rows.H, rows.U, rows.V, products);
        return new(ExpandDeterminant(rows.Second[0], minors, products), ExpandDeterminant(rows.Second[1], minors, products),
            ExpandDeterminant(rows.Second[2], minors, products), ExpandDeterminant(rows.Axis, minors, products));
    }

    internal static int CertifyNormalSide(SetbackBezierNet net, Vector3d direction)
    {
        var orientation = ReadNormalNumerator(net, direction);
        var margin = 1e-9 * orientation.MaximumMagnitude();
        if (!(margin > 0))
            return 0;
        var lower = BernsteinTensor.Constant(margin);
        if (orientation.AddScaled(-1, lower).CheckNonnegative(0, GraphSubdivisionDepth) == BernsteinSign.Nonnegative)
            return 1;
        return orientation.Scale(-1).AddScaled(-1, lower).CheckNonnegative(0, GraphSubdivisionDepth) ==
            BernsteinSign.Nonnegative ? -1 : 0;
    }

    internal static BernsteinTensor ReadNormalNumerator(SetbackBezierNet net, Vector3d direction)
    {
        var products = new BernsteinTensor.Products();
        var rows = PatchRows.Create(net, direction);
        // A homogeneous weight in the last column gives the determinant
        // the opposite sign of the projected Cartesian normal.
        return ExpandDeterminant(rows.Axis, ReadMinors(rows.H, rows.U, rows.V, products), products).Scale(-1);
    }

    internal static BernsteinTensor ReadFieldDeterminant(BernsteinTensor[] h, ReadOnlySpan<BernsteinTensor> field,
        BernsteinTensor.Products products)
    {
        var u = Array.ConvertAll(h, t => t.Differentiate(SurfaceParameterAxis.U));
        var v = Array.ConvertAll(h, t => t.Differentiate(SurfaceParameterAxis.V));
        return ExpandDeterminant(field, ReadMinors(h, u, v, products), products);
    }

    internal static SetbackAffineCurvatures ReadAffineCurvature(SetbackAffinePatch patch, Vector3d axis)
    {
        var products = new BernsteinTensor.Products();
        var rows = PatchRows.Create(patch.Base, axis);
        var minors = ReadMinors(rows.H, rows.U, rows.V, products);
        var orientation = ExpandDeterminant(rows.Axis, minors, products);

        var heightRows = new HeightRows[patch.Heights.Length];
        for (var i = 0; i < heightRows.Length; i++)
        {
            var z = patch.Heights[i].Coefficients;
            if (z.DegreeU != patch.Base.DegreeU || z.DegreeV != patch.Base.DegreeV)
                throw new ArgumentException("Height basis dimensions must match the patch.", nameof(patch));
            var u = z.Differentiate(SurfaceParameterAxis.U);
            var v = z.Differentiate(SurfaceParameterAxis.V);
            heightRows[i] = new(u, v, products.Scale(z), products.Scale(u), products.Scale(v));
        }

        var fixedTerms = new BernsteinTensor[3];
        var heightTerms = new BernsteinTensor[3][];
        for (var k = 0; k < fixedTerms.Length; k++)
        {
            var last = rows.Second[k];
            fixedTerms[k] = ExpandDeterminant(last, minors, products);
            // Replacing any one of the rows by (axis, 0) gives the share of its
            // height or height derivative. Two such replacements vanish.
            var fromHeight = ReadReplacement(rows.Axis, rows.U, rows.V);
            var fromU = ReadReplacement(rows.H, rows.Axis, rows.V);
            var fromV = ReadReplacement(rows.H, rows.U, rows.Axis);
            var fromSecond = products.Scale(orientation);
            var terms = new BernsteinTensor[heightRows.Length];
            for (var i = 0; i < terms.Length; i++)
            {
                var row = heightRows[i];
                var second = k switch
                {
                    0 => row.U.Differentiate(SurfaceParameterAxis.U),
                    1 => row.U.Differentiate(SurfaceParameterAxis.V),
                    _ => row.V.Differentiate(SurfaceParameterAxis.V),
                };
                terms[i] = products.Multiply(row.ScaledValue, fromHeight)
                    .AddScaled(1, products.Multiply(row.ScaledU, fromU))
                    .AddScaled(1, products.Multiply(row.ScaledV, fromV))
                    .AddScaled(1, products.Multiply(products.Scale(second), fromSecond));
            }
            heightTerms[k] = terms;

            BernsteinTensor.Scaled ReadReplacement(BernsteinTensor[] a, BernsteinTensor[] b, BernsteinTensor[] c) =>
                products.Scale(ExpandDeterminant(last, ReadMinors(a, b, c, products), products));
        }
        return new(new(fixedTerms[0], fixedTerms[1], fixedTerms[2], orientation), heightTerms);
    }

    internal static bool[] ReadPlanarSeams(ReadOnlySpan<SetbackBezierNet> nets, int roundCount,
        ReadOnlySpan<SetbackSupportPlane> planes, ReadOnlySpan<int> supportCycle)
    {
        var seams = new bool[checked(2 * nets.Length)];
        if (roundCount > supportCycle.Length)
            return seams;
        for (var patch = 0; patch < Math.Min(roundCount, nets.Length); patch++)
        for (var side = 0; side < 2; side++)
        {
            var index = supportCycle[(patch + side) % roundCount];
            if ((uint)index < planes.Length)
                seams[2 * patch + side] = IsOnPlane(nets[patch], planes[index], side == 1);
        }
        return seams;
    }

    internal static int? FindFirstUncertified(ReadOnlySpan<SetbackBezierNet> nets, ReadOnlySpan<bool> planarSeams,
        Vector3d axis, int subdivisionDepth = GraphSubdivisionDepth)
    {
        var products = new BernsteinTensor.Products();
        for (var i = 0; i < nets.Length; i++)
        {
            var curvature = ReadCurvature(nets[i], axis);
            var start = 2 * i < planarSeams.Length && planarSeams[2 * i];
            var end = 2 * i + 1 < planarSeams.Length && planarSeams[2 * i + 1];
            // At a seam tangent to a plane, its normal is constant in U,
            // so the L and M rows vanish by construction.
            var l = curvature.L.ClearVSides(start, end);
            var m = curvature.M.ClearVSides(start, end);
            var sign = ReadOrientation(curvature.Orientation, subdivisionDepth);
            if (sign == 0)
                return i;
            var discriminant = products.Multiply(l, curvature.N).AddScaled(-1, products.Multiply(m, m));
            if (!IsNonnegative(l.Scale(sign), subdivisionDepth) || !IsNonnegative(curvature.N.Scale(sign), subdivisionDepth) ||
                !IsNonnegative(discriminant, subdivisionDepth))
                return i;
        }
        return null;
    }

    internal static int ReadOrientation(BernsteinTensor orientation, int depth)
    {
        if (IsNonnegative(orientation, depth))
            return 1;
        return IsNonnegative(orientation.Scale(-1), depth) ? -1 : 0;
    }

    private static bool IsNonnegative(BernsteinTensor tensor, int depth) =>
        tensor.CheckNonnegative(RelativeCertificateTolerance * tensor.MaximumMagnitude(), depth) == BernsteinSign.Nonnegative;

    private static bool IsOnPlane(SetbackBezierNet net, SetbackSupportPlane plane, bool end)
    {
        if (net.DegreeV < 1 || !plane.Normal.TryNormalizeDirection(out var normal))
            return false;
        var originSize = plane.Point.OffsetFrom(default).Length;
        for (var i = 0; i <= net.DegreeU; i++)
        for (var sideColumn = 0; sideColumn < 2; sideColumn++)
        {
            var column = end ? net.DegreeV - sideColumn : sideColumn;
            if (!net[i, column].TryGetCartesianPoint(out var point))
                return false;
            var scale = 1 + point.OffsetFrom(default).Length + originSize;
            if (!(Math.Abs(point.OffsetFrom(plane.Point).Dot(normal)) <= RelativeCertificateTolerance * scale))
                return false;
        }
        return true;
    }

    private static BernsteinTensor[] ReadMinors(BernsteinTensor[] a, BernsteinTensor[] b, BernsteinTensor[] c,
        BernsteinTensor.Products products)
    {
        var result = new BernsteinTensor[4];
        Span<int> columns = stackalloc int[3];
        for (var skip = 0; skip < result.Length; skip++)
        {
            for (var j = 0; j < columns.Length; j++)
                columns[j] = j < skip ? j : j + 1;
            var det = BernsteinTensor.Constant(0);
            for (var j = 0; j < columns.Length; j++)
            {
                var first = columns[(j + 1) % columns.Length];
                var second = columns[(j + 2) % columns.Length];
                var minor = products.Multiply(b[first], c[second]).AddScaled(-1, products.Multiply(b[second], c[first]));
                det = det.AddScaled(1, products.Multiply(a[columns[j]], minor));
            }
            result[skip] = det;
        }
        return result;
    }

    private static BernsteinTensor ExpandDeterminant(ReadOnlySpan<BernsteinTensor> last, BernsteinTensor[] minors,
        BernsteinTensor.Products products)
    {
        var det = BernsteinTensor.Constant(0);
        for (var i = 0; i < last.Length; i++)
            det = det.AddScaled(i % 2 == 0 ? -1 : 1, products.Multiply(last[i], minors[i]));
        return det;
    }

    private readonly record struct HeightRows(BernsteinTensor U, BernsteinTensor V, BernsteinTensor.Scaled ScaledValue,
        BernsteinTensor.Scaled ScaledU, BernsteinTensor.Scaled ScaledV);

    private sealed record PatchRows(BernsteinTensor[] H, BernsteinTensor[] U, BernsteinTensor[] V,
        BernsteinTensor[][] Second, BernsteinTensor[] Axis)
    {
        internal static PatchRows Create(SetbackBezierNet net, Vector3d axis)
        {
            var h = net.ReadHomogeneousCoordinates();
            var u = Differentiate(h, SurfaceParameterAxis.U);
            var v = Differentiate(h, SurfaceParameterAxis.V);
            return new(h, u, v,
                [Differentiate(u, SurfaceParameterAxis.U), Differentiate(u, SurfaceParameterAxis.V), Differentiate(v, SurfaceParameterAxis.V)],
                [BernsteinTensor.Constant(axis.X), BernsteinTensor.Constant(axis.Y), BernsteinTensor.Constant(axis.Z), BernsteinTensor.Constant(0)]);

            static BernsteinTensor[] Differentiate(BernsteinTensor[] tensors, SurfaceParameterAxis direction) =>
                Array.ConvertAll(tensors, polynomial => polynomial.Differentiate(direction));
        }
    }
}
