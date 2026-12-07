// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the polynomial surface certificate in SolidCore's nurbs/srf_deviation.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int MaximumDeviationDegree = 17;

    /// <summary>Bounds the distance between two polynomial surfaces at corresponding UV parameters.</summary>
    /// <param name="other">A clamped polynomial surface over the same parameter rectangle.</param>
    /// <param name="cancellationToken">Cancels the search between knot cells.</param>
    /// <returns>An upper bound in model units, including the rounding of the certificate.</returns>
    /// <remarks>Both degrees must be at most 17. The certificate compares Bézier pieces across the union
    /// of the knot partitions, including the boundary values of each piece.</remarks>
    /// <exception cref="ArgumentNullException">The other surface is null.</exception>
    /// <exception cref="ArgumentException">A degree, spline representation, or parameter rectangle is unsupported.</exception>
    /// <exception cref="ArithmeticException">The bound exceeds the finite coordinate range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public double GetCertifiedDeviationBound(BSplineSurface other, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(other);
        cancellationToken.ThrowIfCancellationRequested();
        RequirePolynomialDeviationSurface();
        other.RequirePolynomialDeviationSurface();
        var domain = ActiveSurfaceBounds;
        if (domain != other.ActiveSurfaceBounds)
            throw new ArgumentException("The surfaces must share a parameter rectangle.", nameof(other));
        if (DegreeU == other.DegreeU && DegreeV == other.DegreeV && KnotsU.SequenceEqual(other.KnotsU) &&
            KnotsV.SequenceEqual(other.KnotsV) && ControlPoints.SequenceEqual(other.ControlPoints))
            return 0;

        var u = CommonPatchCuts(KnotsU, other.KnotsU, domain.U);
        var v = CommonPatchCuts(KnotsV, other.KnotsV, domain.V);
        var origin = ControlPoints[0];
        var degreeU = Math.Max(DegreeU, other.DegreeU);
        var degreeV = Math.Max(DegreeV, other.DegreeV);
        var bound = 0d;
        for (var i = 1; i < u.Length; i++)
            for (var j = 1; j < v.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var cell = new Bounds2d(u[i - 1], v[j - 1], u[i], v[j]);
                var a = ReadPolynomialDeviationPatch(cell, origin, degreeU, degreeV);
                var b = other.ReadPolynomialDeviationPatch(cell, origin, degreeU, degreeV);
                for (var index = 0; index < a.Length; index++)
                {
                    var left = a[index];
                    var right = b[index];
                    var gap = new RoundedVector3d(Difference(left.X, right.X), Difference(left.Y, right.Y), Difference(left.Z, right.Z));
                    bound = Math.Max(bound, EncloseDeviationLength(gap));
                }
            }
        return bound;

        static Interval Difference(Interval a, Interval b) => a == b && a.Low == a.High ? default : a.TightSubtract(b);
    }

    private void RequirePolynomialDeviationSurface()
    {
        if (!Weights.IsEmpty || DegreeU is < 1 or > MaximumDeviationDegree || DegreeV is < 1 or > MaximumDeviationDegree ||
            !IsClamped(KnotsU, DegreeU, ControlPointCountU) || !IsClamped(KnotsV, DegreeV, ControlPointCountV))
            throw new ArgumentException("A clamped polynomial surface of degrees one through 17 is required.");
    }

    private RoundedSplineControl[] ReadPolynomialDeviationPatch(Bounds2d cell, Point3d origin, int u, int v)
    {
        var spanU = SplineBasis.FindSpan(_knotsU, DegreeU, cell.U.Min);
        var spanV = SplineBasis.FindSpan(_knotsV, DegreeV, cell.V.Min);
        var firstU = spanU - DegreeU;
        var firstV = spanV - DegreeV;
        var countU = DegreeU + 1;
        var countV = DegreeV + 1;
        var controls = new RoundedSplineControl[countU * countV];
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < countV; j++)
            {
                var point = _controlPoints[(firstU + i) * _countV + firstV + j];
                controls[i * countV + j] = new(((Interval)point.X).TightSubtract(origin.X),
                    ((Interval)point.Y).TightSubtract(origin.Y), ((Interval)point.Z).TightSubtract(origin.Z), 1);
            }
        controls = ExtractAxis(controls, countU, countV, firstU, _knotsU, cell.U.Min, cell.U.Max, alongU: true);
        controls = ExtractAxis(controls, countU, countV, firstV, _knotsV, cell.V.Min, cell.V.Max, alongU: false);
        for (var degree = DegreeU; degree < u; degree++)
            controls = ElevateDeviationAxis(controls, degree, DegreeV, alongU: true);
        for (var degree = DegreeV; degree < v; degree++)
            controls = ElevateDeviationAxis(controls, u, degree, alongU: false);
        return controls;
    }

    private static RoundedSplineControl[] ElevateDeviationAxis(RoundedSplineControl[] source, int u, int v, bool alongU)
    {
        var degree = alongU ? u : v;
        var lines = (alongU ? v : u) + 1;
        var stride = alongU ? lines : 1;
        var step = alongU ? 1 : degree + 1;
        var target = new RoundedSplineControl[source.Length + lines];
        for (var line = 0; line < lines; line++)
        {
            var from = line * step;
            var to = alongU ? line : line * (step + 1);
            target[to] = source[from];
            for (var i = 1; i <= degree; i++)
                target[to + i * stride] = RoundedSplineControl.Blend(source[from + i * stride], source[from + (i - 1) * stride],
                    (Interval)i / (degree + 1));
            target[to + (degree + 1) * stride] = source[from + degree * stride];
        }
        return target;
    }

    private static double EncloseDeviationLength(RoundedVector3d gap)
    {
        if (!gap.IsFinite)
            throw new ArithmeticException("A surface deviation coefficient exceeds the finite range.");
        var magnitude = Math.Max(gap.X.Magnitude, Math.Max(gap.Y.Magnitude, gap.Z.Magnitude));
        if (magnitude == 0)
            return 0;
        var scale = Math.ScaleB(1d, Math.Clamp(Math.ILogB(magnitude), -1022, 1022));
        var bound = Math.BitIncrement((gap / scale).Length().High * scale);
        return double.IsFinite(bound) ? bound : throw new ArithmeticException("The surface deviation bound exceeds the finite range.");
    }
}
