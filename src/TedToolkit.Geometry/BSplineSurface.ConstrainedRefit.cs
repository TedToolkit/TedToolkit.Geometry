// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the per-face planning and fitting in SolidCore's surface_cvs/edit.rs::edit_faces.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Refits a polynomial patch on its own chart while holding selected boundary curves.</summary>
    /// <param name="degreeU">U degree from one through 17.</param>
    /// <param name="degreeV">V degree from one through 17.</param>
    /// <param name="spansU">Uniform U span count before installing any held knots.</param>
    /// <param name="spansV">Uniform V span count before installing any held knots.</param>
    /// <param name="held">Sides to retain by degree elevation and refinement of the original rows.</param>
    /// <param name="maximumDeviation">Finite positive limit at corresponding UV coordinates.</param>
    /// <param name="cancellationToken">Cancels sampling, fitting or certification.</param>
    /// <returns>The fitted patch and its certified bound. The patch is null if the bound exceeds the limit.</returns>
    /// <remarks>The held rows keep their own knot values at rounded matches. The bound is measured
    /// after the held controls and their knots are installed. Each axis supports at most 4096 controls.
    /// The sample count and the certificate size are each limited to 1,048,576.</remarks>
    /// <exception cref="ArgumentException">The source, basis, sides, tolerance or work budget is invalid.</exception>
    /// <exception cref="NotSupportedException">A held row does not fit the requested space.</exception>
    /// <exception cref="ArithmeticException">The fit or certificate exceeds the finite range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public (BSplineSurface? Surface, double DeviationBound) RefitWithHeldBoundaries(int degreeU, int degreeV,
        int spansU, int spansV, SurfaceBoundarySides held, double maximumDeviation, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        RequireRefitTolerance(maximumDeviation);
        var (u, v) = PlanHeldRefit(degreeU, degreeV, spansU, spansV, held);
        return RefitWithHeldBoundaries(degreeU, degreeV, u, v, held, maximumDeviation, cancellationToken);
    }

    /// <summary>Refits a polynomial patch with the final knot vectors planned for its shared boundaries.</summary>
    /// <param name="degreeU">U degree from one through 17.</param>
    /// <param name="degreeV">V degree from one through 17.</param>
    /// <param name="knotsU">Expanded, clamped U knots with simple interior knots on this patch's original U domain.</param>
    /// <param name="knotsV">Expanded, clamped V knots with simple interior knots on this patch's original V domain.</param>
    /// <param name="held">Sides that must retain their exact boundary row on the supplied knots.</param>
    /// <param name="maximumDeviation">Finite positive limit at corresponding UV coordinates.</param>
    /// <param name="cancellationToken">Cancels sampling, fitting or certification.</param>
    /// <returns>The patch on the installed knots and its certified bound, with a null patch past the limit.</returns>
    /// <remarks>As in a multi-face edit, the least-squares fit uses uniform spans. The supplied knots replace
    /// the uniform ones before installing the held rows. Use the knot vectors from <see cref="GetHeldBoundary"/>
    /// for a held direction. An incompatible knot vector is refused before the fit.</remarks>
    /// <exception cref="ArgumentException">The source, knots, sides, tolerance or work budget is invalid.</exception>
    /// <exception cref="NotSupportedException">The planned knots cannot retain a requested boundary exactly.</exception>
    /// <exception cref="ArithmeticException">The fit or certificate exceeds the finite range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public (BSplineSurface? Surface, double DeviationBound) RefitWithHeldBoundaries(int degreeU, int degreeV,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, SurfaceBoundarySides held, double maximumDeviation,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        RequireRefitTolerance(maximumDeviation);
        var patch = FitWithHeldBoundaries(degreeU, degreeV, knotsU, knotsV, held, cancellationToken);
        var bound = GetCertifiedDeviationBound(patch, cancellationToken);
        return (bound > maximumDeviation ? null : patch, bound);
    }

    private static void RequireRefitTolerance(double maximumDeviation)
    {
        if (!(maximumDeviation > 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
    }

    // A face with a held row contributes its actual knot vector as the possible leader of
    // its seam group. The same chart runs along opposite sides, whichever of them is held.
    internal (double[] KnotsU, double[] KnotsV) PlanHeldRefit(int degreeU, int degreeV, int spansU, int spansV,
        SurfaceBoundarySides held)
    {
        RequirePolynomialDeviationSurface();
        var nu = RebuildControlCount(degreeU, spansU, nameof(degreeU), nameof(spansU));
        var nv = RebuildControlCount(degreeV, spansV, nameof(degreeV), nameof(spansV));
        RequireRefitSamples(nu, nv);
        var u = UniformRefitKnots(nu, degreeU, DomainU);
        var v = UniformRefitKnots(nv, degreeV, DomainV);
        foreach (var side in HeldSides(held))
        {
            var alongU = side is SurfaceBoundarySides.MinimumV or SurfaceBoundarySides.MaximumV;
            var row = RequireHeldRow(side, alongU ? degreeU : degreeV, alongU ? u : v);
            if (alongU)
                u = row.Knots.ToArray();
            else
                v = row.Knots.ToArray();
        }
        return (u, v);
    }

    // edit.rs::certificates runs on planned vectors before fitting and on the installed
    // vectors afterwards. Callers can also sum these counts across all selected faces.
    internal (int Samples, long CertificatePoints) GetConstrainedRefitBudget(int degreeU, int degreeV,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV)
    {
        RequirePolynomialDeviationSurface();
        var nu = CheckAxis(knotsU, degreeU, DomainU, nameof(knotsU));
        var nv = CheckAxis(knotsV, degreeV, DomainV, nameof(knotsV));
        return (RequireRefitSamples(nu, nv), RequireRefitCertificate(degreeU, degreeV, knotsU, knotsV));

        static int CheckAxis(ReadOnlySpan<double> knots, int degree, (double Start, double End) domain, string name)
        {
            if (degree is < 1 or > MaximumDeviationDegree || knots.Length < 2 * (degree + 1))
                throw new ArgumentException("A target degree from one through 17 and a complete knot vector are required.", name);
            var count = RebuildControlCount(degree, knots.Length - 2 * degree - 1, name, name);
            SplineBasis.ValidateKnots(knots, degree, count, name);
            if (knots[0] != domain.Start || knots[^1] != domain.End)
                throw new ArgumentException("Planned knots must preserve the authored domain.", name);

            // nurbs_crv.rs::knots_fixup_would_move. A changed bit in a knot would
            // invalidate the row and certificate computed for the planned space.
            var zero = Math.Max(ControlSeamParameterTolerance, 1e-12 * (1 + Math.Max(Math.Abs(domain.Start), Math.Abs(domain.End))));
            for (var i = 1; i < knots.Length; i++)
            {
                var gap = knots[i] - knots[i - 1];
                if (gap < zero && BitConverter.DoubleToInt64Bits(knots[i]) != BitConverter.DoubleToInt64Bits(knots[i - 1]) ||
                    gap == 0 && i > degree && i < count)
                    throw new ArgumentException("Planned spans must be distinct and stable through knot fixup.", name);
            }
            return count;
        }
    }

    // A batch caller agrees the shared control rows and corners on these fitted nets
    // before taking the bound. The one-patch entry certifies this result directly.
    internal BSplineSurface FitWithHeldBoundaries(int degreeU, int degreeV, ReadOnlySpan<double> knotsU,
        ReadOnlySpan<double> knotsV, SurfaceBoundarySides held, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        _ = GetConstrainedRefitBudget(degreeU, degreeV, knotsU, knotsV);
        var rows = new List<(SurfaceBoundarySides Side, BSplineCurve Curve)>();
        foreach (var side in HeldSides(held))
        {
            var alongU = side is SurfaceBoundarySides.MinimumV or SurfaceBoundarySides.MaximumV;
            var target = alongU ? knotsU : knotsV;
            var curve = RequireHeldRow(side, alongU ? degreeU : degreeV, target);
            if (!curve.Knots.SequenceEqual(target))
                throw new NotSupportedException($"The planned knots would move the held boundary at {side}.");
            rows.Add((side, curve));
        }

        var nu = knotsU.Length - degreeU - 1;
        var nv = knotsV.Length - degreeV - 1;
        var fit = FitUniformGrid(degreeU, degreeV, UniformRefitKnots(nu, degreeU, DomainU),
            UniformRefitKnots(nv, degreeV, DomainV), cancellationToken);
        var controls = fit.ControlPoints.ToArray();
        foreach (var (side, curve) in rows)
        {
            var row = new BoundaryControlRow(fit, side);
            for (var i = 0; i < row.Count; i++)
            {
                var index = row.Index(i);
                controls[index.U * nv + index.V] = curve.ControlPoints[i];
            }
        }
        cancellationToken.ThrowIfCancellationRequested();
        var result = new BSplineSurface(degreeU, degreeV, controls, knotsU, knotsV);
        _ = GetConstrainedRefitBudget(degreeU, degreeV, result.KnotsU, result.KnotsV);
        return result;
    }

    private BSplineCurve RequireHeldRow(SurfaceBoundarySides side, int degree, ReadOnlySpan<double> knots) =>
        GetHeldBoundary(side, degree, knots) ?? throw new NotSupportedException($"The requested space cannot hold the boundary at {side}.");

    private static IEnumerable<SurfaceBoundarySides> HeldSides(SurfaceBoundarySides held)
    {
        if ((held & ~SurfaceBoundarySides.All) != 0)
            throw new ArgumentOutOfRangeException(nameof(held));
        foreach (var side in new[] { SurfaceBoundarySides.MinimumU, SurfaceBoundarySides.MinimumV,
            SurfaceBoundarySides.MaximumU, SurfaceBoundarySides.MaximumV })
            if ((held & side) != 0)
                yield return side;
    }
}
