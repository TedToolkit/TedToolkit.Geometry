// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/nurbs/srf_tool/p3.rs::join (SCX 134).

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Joins the end of this patch to the start of the next patch along the selected axis.</summary>
    /// <param name="next">The patch that follows this one, with its cross direction oriented the same way.</param>
    /// <param name="axis">The direction in which to append the second patch.</param>
    /// <param name="tolerance">Finite deviation allowed when removing seam knots. A negative value retains the seam.</param>
    /// <returns>A surface with a shared transverse basis and a translated second parameter interval.</returns>
    /// <remarks>The boundary controls are averaged in homogeneous coordinates even when the edges differ.
    /// The tolerance governs knot removal only. Check edge coincidence separately when required.</remarks>
    /// <exception cref="ArgumentNullException">The next surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The axis or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The grids cannot share a transverse basis or the translated knots are invalid.</exception>
    public BSplineSurface Join(BSplineSurface next, SurfaceParameterAxis axis, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(next);
        if (!double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (axis == SurfaceParameterAxis.U)
            return SwapUV().Join(next.SwapUV(), SurfaceParameterAxis.V, tolerance).SwapUV();
        if (axis != SurfaceParameterAxis.V)
            throw new ArgumentOutOfRangeException(nameof(axis));

        var a = ExtractAxis(false, ActiveSurfaceBounds.V);
        var b = next.ExtractAxis(false, next.ActiveSurfaceBounds.V);
        // Equal counts can hide different cross knots. Merge before indexing the two rows together.
        if (!a.KnotsU.SequenceEqual(b.KnotsU) && a.KnotsU[0] == b.KnotsU[0] && a.KnotsU[^1] == b.KnotsU[^1])
        {
            var pair = MakeCompatible([a, b], SurfaceParameterAxis.U);
            a = pair[0];
            b = pair[1];
        }
        if (a.ControlPointCountU != b.ControlPointCountU || a.DegreeU != b.DegreeU)
            throw new ArgumentException("The transverse control grids are incompatible.", nameof(next));

        var degree = Math.Max(a.DegreeV, b.DegreeV);
        a = a.ElevateDegreeV(degree);
        b = b.ElevateDegreeV(degree);
        var columns = checked(a._countV - 1 + b._countV);
        var knots = new double[checked(columns + degree + 1)];
        a.KnotsV[..^1].CopyTo(knots);
        var seam = a.KnotsV[^1];
        var shift = seam - b.KnotsV[0];
        for (var j = degree + 1; j < b.KnotsV.Length; j++)
            knots[a._countV - 1 + j] = b.KnotsV[j] + shift;

        var points = new Point3d[checked(a.ControlPointCountU * columns)];
        var weights = a.Weights.IsEmpty && b.Weights.IsEmpty ? Array.Empty<double>() : new double[points.Length];
        for (var i = 0; i < a.ControlPointCountU; i++)
        {
            var left = i * a._countV;
            var right = i * b._countV;
            var start = i * columns;
            var joint = start + a._countV - 1;
            a.ControlPoints.Slice(left, a._countV - 1).CopyTo(points.AsSpan(start));
            b.ControlPoints.Slice(right + 1, b._countV - 1).CopyTo(points.AsSpan(joint + 1));
            var last = left + a._countV - 1;
            var wa = a.Weights.IsEmpty ? 1 : a.Weights[last];
            var wb = b.Weights.IsEmpty ? 1 : b.Weights[right];
            var weight = .5 * wa + .5 * wb;
            var pa = a.ControlPoints[last];
            var pb = b.ControlPoints[right];
            points[joint] = new Point3d(
                (.5 * (pa.X * wa) + .5 * (pb.X * wb)) / weight,
                (.5 * (pa.Y * wa) + .5 * (pb.Y * wb)) / weight,
                (.5 * (pa.Z * wa) + .5 * (pb.Z * wb)) / weight);
            if (weights.Length == 0)
                continue;

            var row = weights.AsSpan(start, columns);
            row.Fill(1);
            if (!a.Weights.IsEmpty)
                a.Weights.Slice(left, a._countV - 1).CopyTo(row);
            row[a._countV - 1] = weight;
            if (!b.Weights.IsEmpty)
                b.Weights.Slice(right + 1, b._countV - 1).CopyTo(row[a._countV..]);
        }

        var joined = FromControlNet(a.DegreeU, degree, points, a.KnotsU, knots, weights);
        return tolerance < 0 ? joined : joined.ReduceJoinSeam(a._countV - 1, tolerance);
    }

    // p2.rs::remove_conditional_rows uses one budget for the entire homogeneous
    // net. The model-space deviation test in RemoveKnotV has a different contract.
    private BSplineSurface ReduceJoinSeam(int seam, double tolerance)
    {
        var rational = _weights.Length != 0;
        var net = new BSplineCurve.RemovalControl[_controlPoints.Length];
        var minimum = double.PositiveInfinity;
        var maximum = 0d;
        for (var i = 0; i < net.Length; i++)
        {
            var p = _controlPoints[i].OffsetFrom(default);
            var w = rational ? _weights[i] : 1d;
            var numerator = p.Scale(w);
            net[i] = new(numerator, rational ? w : 0, i);
            if (rational)
            {
                minimum = Math.Min(minimum, w);
                maximum = Math.Max(maximum, numerator.Divide(w).Length);
            }
        }
        if (rational)
            tolerance = tolerance * minimum / (1 + maximum);

        var degree = DegreeV;
        var span = seam + degree;
        var t = _knotsV[span];
        if (!(t > _knotsV[0] && t < _knotsV[^1]))
            return this;
        var active = (double[])_knotsV.Clone();
        var work = new BSplineCurve.RemovalControl[checked(2 * degree + 1)];
        var removed = 0;
        for (; removed < degree; removed++)
        {
            var first = seam - removed;
            var last = seam + removed;
            var offset = first - 1;
            for (var row = 0; row < ControlPointCountU; row++)
            {
                var line = net.AsSpan(row * _countV);
                var (i, j, left, right) = SplineControlNet.RecoverKnotRemovalSides<BSplineCurve.RemovalControl>(
                    active, degree, line[offset..], work, first, last, removed, t, BSplineCurve.RemovalControl.Recover);
                var delta = (t - active[i]) / (active[i + degree + 1] - active[i]);
                var a = work[i - offset - 1];
                var b = work[j - offset + 1];
                double error;
                if (j - i < removed)
                {
                    var blend = left / (left + right);
                    var influence = Math.Max(blend * left * Peak(i - 1), (1 - blend) * (1 - delta) * Peak(i));
                    error = influence * Gap(a, b);
                    work[j - offset + 1] = BSplineCurve.RemovalControl.Combine(b, a, blend);
                }
                else
                {
                    var restored = BSplineCurve.RemovalControl.Combine(b, a, delta);
                    error = Peak(i) * Gap(line[i], restored);
                }
                if (!double.IsFinite(error) || error > tolerance)
                    return Finish();

                for (int x = first, y = last; y - x > removed; x++, y--)
                {
                    if (rational && (!InRange(work[x - offset].Weight) || !InRange(work[y - offset].Weight)))
                        return Finish();
                }
                // Upstream keeps even the rows saved before a later row rejects
                // this pass. Only a successful pass shifts the knot vector.
                for (int x = first, y = last; y - x > removed; x++, y--)
                {
                    line[x] = work[x - offset];
                    line[y] = work[y - offset];
                }
            }
            var knot = span - removed;
            active.AsSpan(knot + 1, active.Length - removed - knot - 1).CopyTo(active.AsSpan(knot));
        }
        return Finish();

        // MaximumValue already substitutes the safe influence one when the
        // peak search fails. Join retains this net even with that NLib status.
        double Peak(int index) => SplineBasis.MaximumValue(active, degree, index);

        static bool InRange(double weight) => weight is >= .001 and <= 100;

        static double Gap(BSplineCurve.RemovalControl a, BSplineCurve.RemovalControl b)
        {
            var xyz = a.Numerator.Subtract(b.Numerator);
            var weight = a.Weight - b.Weight;
            return Math.Sqrt(xyz.LengthSquared + weight * weight);
        }

        BSplineSurface Finish()
        {
            var columns = _countV - removed;
            var hole = seam - Math.Max(0, removed - 1) / 2;
            var points = new Point3d[checked(ControlPointCountU * columns)];
            var weights = rational ? new double[points.Length] : Array.Empty<double>();
            for (var row = 0; row < ControlPointCountU; row++)
                for (var col = 0; col < columns; col++)
                {
                    var q = net[row * _countV + (col < hole ? col : col + removed)];
                    var destination = row * columns + col;
                    points[destination] = q.SourceIndex >= 0 ? _controlPoints[q.SourceIndex] :
                        rational ? q.Numerator.Divide(q.Weight).AsPoint() : q.Numerator.AsPoint();
                    if (rational)
                        weights[destination] = q.Weight;
                }
            return FromControlNet(DegreeU, degree, points, _knotsU, active.AsSpan(0, active.Length - removed), weights);
        }
    }
}
