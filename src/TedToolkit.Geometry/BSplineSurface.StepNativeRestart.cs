// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports solidcore-step/src/assembly/seams.rs::restarted and eval/pcurve.rs::{segment,insert_knot} for polynomial surfaces.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Restarts an authored polynomial STEP surface at an interior U parameter using native knot insertion.</summary>
    internal BSplineSurface? RestartNativeStepPolynomialU(double start)
    {
        var (first, last) = DomainU;
        var degree = DegreeU;
        if (!(first < start && start < last) || _weights.Length != 0 || _knotsU[0] != first || _knotsU[^1] != last ||
            _knotsV[0] != DomainV.Start || _knotsV[^1] != DomainV.End || !SplineClosure.GetClosedAxes(this).U)
            return null;

        const int maximumKnots = 1 << 14;
        var knots = _knotsU;
        var controls = _controlPoints;
        var multiplicity = SplineBasis.ReadKnotMultiplicity(knots, start);
        for (var k = multiplicity; k < degree; k++)
        {
            if (knots.Length >= maximumKnots || controls.Length > Array.MaxLength - _countV)
                return null;
            var span = SplineBasis.FindSpan(knots, degree, start, SplineKnotSide.Right);
            var insertedKnots = new double[knots.Length + 1];
            knots.AsSpan(0, span + 1).CopyTo(insertedKnots);
            insertedKnots[span + 1] = start;
            knots.AsSpan(span + 1).CopyTo(insertedKnots.AsSpan(span + 2));

            var insertedControls = new Point3d[controls.Length + _countV];
            var firstKeep = (span - degree + 1) * _countV;
            var lastKeep = span * _countV;
            controls.AsSpan(0, firstKeep).CopyTo(insertedControls);
            controls.AsSpan(lastKeep).CopyTo(insertedControls.AsSpan(lastKeep + _countV));
            for (var i = span - degree + 1; i <= span; i++)
            {
                var low = knots[i];
                var high = knots[i + degree];
                var alpha = high > low ? (start - low) / (high - low) : 1;
                var beta = 1 - alpha;
                for (var j = 0; j < _countV; j++)
                {
                    var slot = i * _countV + j;
                    var x = controls[slot];
                    var y = controls[slot - _countV];
                    // Both polynomial CPoint weights are one. Native blends the
                    // Euclidean coordinates in this order and the weight remains one.
                    insertedControls[slot] = new(x.X * alpha + y.X * beta, x.Y * alpha + y.Y * beta, x.Z * alpha + y.Z * beta);
                }
            }
            (knots, controls) = (insertedKnots, insertedControls);
        }

        var firstSeamKnot = Array.IndexOf(knots, start);
        var lastSeamKnot = Array.LastIndexOf(knots, start);
        var tail = controls.AsSpan((lastSeamKnot - degree) * _countV);
        var head = controls.AsSpan(_countV, (firstSeamKnot - 1) * _countV);
        var rotatedControls = new Point3d[tail.Length + head.Length];
        tail.CopyTo(rotatedControls);
        head.CopyTo(rotatedControls.AsSpan(tail.Length));

        var period = last - first;
        var end = start + period;
        var rotatedKnots = new double[rotatedControls.Length / _countV + degree + 1];
        rotatedKnots.AsSpan(0, degree + 1).Fill(start);
        var oldEnd = knots.AsSpan(lastSeamKnot + 1, knots.Length - lastSeamKnot - 2);
        oldEnd.CopyTo(rotatedKnots.AsSpan(degree + 1));
        var next = degree + 1 + oldEnd.Length;
        for (var i = degree + 1; i < firstSeamKnot; i++)
            rotatedKnots[next++] = knots[i] + period;
        rotatedKnots.AsSpan(next).Fill(end);

        if (!(double.IsFinite(end) && last < end))
            return null;
        try
        {
            return new(DegreeU, DegreeV, rotatedControls, rotatedKnots, _knotsV);
        }
        catch (ArgumentException)
        {
            return null;
        }
    }
}
