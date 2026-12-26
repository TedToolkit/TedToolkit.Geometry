// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-nurbs/src/tspline/extract.rs::bezier_elements and
// parameter_line.rs::basis_bezier. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A rational Bézier chart of a T-spline surface.</summary>
/// <param name="Chart">The rectangle in the original parameters.</param>
/// <param name="Surface">The clamped Bézier patch on the unit square. The first index varies along U.</param>
public readonly record struct TSplineBezierElement(Bounds2d Chart, BSplineSurface Surface);

public sealed partial class TSplineSurface3d
{
    /// <summary>Extracts every positive-area Bézier rectangle in the active chart.</summary>
    /// <param name="cancellationToken">Cancels marking and extraction between control batches.</param>
    /// <returns>Rational elements in row order, each with the original and local parameter charts.</returns>
    /// <remarks>Map each unit parameter to its interval in the chart before comparing a patch with
    /// the original surface. At a repeated knot a patch keeps the limit from inside its rectangle.
    /// A neighbouring patch can use a different limit. Local basis support can split an authored
    /// cell into several elements. This operation preserves the input cage.</remarks>
    /// <exception cref="NotSupportedException">The work limits or positive finite control requirements are exceeded.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public IReadOnlyList<TSplineBezierElement> GetBezierElements(CancellationToken cancellationToken = default) =>
        ExtractLocalPatches(cancellationToken).AsReadOnly();

    // Support knots, not the authored edges, decide the element boundaries.
    // A ray that crosses a junction can carry a knot into the next square.
    internal List<TSplineBezierElement> ExtractLocalPatches(CancellationToken cancellationToken)
    {
        const int maximumWork = 1 << 26;
        var width = _mesh.Nu;
        var height = _mesh.Nv;
        var columns = new bool[width * height];
        var rows = new bool[columns.Length];
        var work = 0;
        var entered = new List<int>?[height];
        var left = new List<int>?[height];
        for (var k = 0; k < _controls.Length; k++)
        {
            if ((k & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var s = LocalU(k);
            var t = LocalV(k);
            work += s.Length * (t[^1] - t[0]) + t.Length * (s[^1] - s[0]);
            if (work > maximumWork)
                throw new NotSupportedException("Marking local T-spline knots exceeds the extraction budget.");
            foreach (var i in s)
                for (var j = (int)t[0]; j < t[^1]; j++)
                    columns[j * width + i] = true;
            foreach (var j in t)
                for (var i = (int)s[0]; i < s[^1]; i++)
                    rows[j * width + i] = true;
            (entered[t[0]] ??= []).Add(k);
            (left[t[^1]] ??= []).Add(k);
        }

        // Sweep in knot order and preserve the original vertex accumulation order.
        // A block has no basis change in its interior, so a contributing V support
        // must already cover its first strip (also after zero-width knot lines).
        var active = new SortedSet<int>();
        var occupied = new bool[columns.Length];
        var patches = new List<TSplineBezierElement>();
        var endU = width - 1 - DegreeU / 2;
        var endV = height - 1 - DegreeV / 2;
        var remaining = maximumWork;
        var uKnots = UnitChartKnots(DegreeU);
        var vKnots = UnitChartKnots(DegreeV);
        for (var j = 0; j < endV; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (left[j] is { } outgoing)
                active.ExceptWith(outgoing);
            if (entered[j] is { } incoming)
                active.UnionWith(incoming);
            if (j < DegreeV / 2)
                continue;
            for (var i = DegreeU / 2; i < endU; i++)
            {
                if (occupied[j * width + i])
                    continue;
                var right = i + 1;
                while (right < endU && !occupied[j * width + right] && !columns[j * width + right])
                    right++;
                var top = j + 1;
                while (top < endV && CanGrow(i, right, top))
                    top++;
                for (var y = j; y < top; y++)
                    occupied.AsSpan(y * width + i, right - i).Fill(true);

                if (!(_mesh.U[i] < _mesh.U[right] && _mesh.V[j] < _mesh.V[top]))
                    continue;
                var chart = new Bounds2d(_mesh.U[i], _mesh.V[j], _mesh.U[right], _mesh.V[top]);
                var surface = ExtractLocalPatch(chart, active, uKnots, vKnots, ref remaining, cancellationToken);
                patches.Add(new(chart, surface));
            }
        }
        return patches;

        bool CanGrow(int first, int end, int row)
        {
            for (var k = first; k < end; k++)
            {
                var at = row * width + k;
                if (occupied[at] || rows[at] || k > first && columns[at])
                    return false;
            }
            return true;
        }

        static double[] UnitChartKnots(int degree)
        {
            var knots = new double[2 * (degree + 1)];
            knots.AsSpan(degree + 1).Fill(1);
            return knots;
        }
    }

    private BSplineSurface ExtractLocalPatch(Bounds2d chart, SortedSet<int> active, double[] uKnots, double[] vKnots,
        ref int remaining, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var net = new HomogeneousPoint3d[(DegreeU + 1) * (DegreeV + 1)];
        Span<double> ku = stackalloc double[DegreeU + 2];
        Span<double> kv = stackalloc double[DegreeV + 2];
        Span<double> a = stackalloc double[DegreeU + 1];
        Span<double> b = stackalloc double[DegreeV + 1];
        var scanned = 0;
        foreach (var k in active)
        {
            if ((scanned++ & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var s = LocalU(k);
            var t = LocalV(k);
            if (_mesh.U[s[^1]] <= chart.Min.X || _mesh.U[s[0]] >= chart.Max.X ||
                _mesh.V[t[^1]] <= chart.Min.Y || _mesh.V[t[0]] >= chart.Max.Y)
                continue;
            remaining -= net.Length;
            if (remaining < 0)
                throw new NotSupportedException("T-spline patch accumulation exceeds the extraction budget.");
            CopyKnots(s, _mesh.U, ku);
            CopyKnots(t, _mesh.V, kv);
            BernsteinRow(ku, chart.U, a);
            BernsteinRow(kv, chart.V, b);
            var point = _controls[k];
            for (var j = 0; j < b.Length; j++)
                for (var i = 0; i < a.Length; i++)
                {
                    ref var slot = ref net[i * b.Length + j];
                    var scale = a[i] * b[j];
                    slot = new(slot.Numerator.Add(point.Numerator.Scale(scale)), slot.Weight + point.Weight * scale);
                }
        }
        var points = new Point3d[net.Length];
        var weights = new double[net.Length];
        for (var k = 0; k < net.Length; k++)
        {
            if (!(net[k].Weight > MinimumNormalWeight) || !net[k].TryGetCartesianPoint(out points[k]))
                throw new NotSupportedException("A T-spline element has no positive finite rational control net.");
            weights[k] = net[k].Weight;
        }
        return new(DegreeU, DegreeV, points, uKnots, vKnots, weights);
    }

    private static void BernsteinRow(ReadOnlySpan<double> support, ParameterInterval interval, Span<double> row)
    {
        foreach (var knot in support)
            if (interval.Min < knot && knot < interval.Max)
                throw new NotSupportedException("A blending knot crosses the interior of an extraction cell.");
        row.Clear();
        var work = 0;
        Insert(support, interval.Min, interval.Max, row, 1, ref work);

        // Each insertion drops at least one exterior support knot in either
        // surviving child. With degree at most 15 the recursion is bounded.
        static void Insert(ReadOnlySpan<double> knots, double a, double b, Span<double> output,
            double coefficient, ref int steps)
        {
            if (++steps > 1 << 12)
                throw new NotSupportedException("A local blending function exceeds the knot insertion budget.");
            var low = knots[0];
            var high = knots[^1];
            if (high <= a || low >= b || coefficient == 0)
                return;
            if (low == a && high == b)
            {
                var slot = 0;
                while (knots[^(slot + 2)] == b)
                    slot++;
                output[slot] += coefficient;
                return;
            }

            var value = low < a ? a : b;
            var i = 0;
            while (knots[i] <= value)
                i++;
            Span<double> expanded = stackalloc double[knots.Length + 1];
            knots[..i].CopyTo(expanded);
            expanded[i] = value;
            knots[i..].CopyTo(expanded[(i + 1)..]);
            var first = value >= knots[^2] ? 1 : (value - low) / (knots[^2] - low);
            var second = value <= knots[1] ? 1 : (high - value) / (high - knots[1]);
            Insert(expanded[1..], a, b, output, coefficient * second, ref steps);
            Insert(expanded[..^1], a, b, output, coefficient * first, ref steps);
        }
    }
}
