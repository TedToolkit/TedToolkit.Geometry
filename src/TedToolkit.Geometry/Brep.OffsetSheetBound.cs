// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/offset_wall.rs::sheet_offset_bound and surface/offset_wall.rs::offset_bound.

using Exact = TedToolkit.Geometry.BooleanSplineExactRational;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Bounds the deviation of a sheet face from the inward normal offset of a wall face.</summary>
    /// <param name="face">The wall face on this body. Its outward use determines the sign.</param>
    /// <param name="sheet">The body carrying the proposed offset sheet.</param>
    /// <param name="sheetFace">The proposed face in <paramref name="sheet"/>.</param>
    /// <param name="depth">The finite positive distance into the material, in model units.</param>
    /// <param name="budget">The finite positive maximum permitted deviation, in model units.</param>
    /// <param name="cancellationToken">Cancels the surface and certificate calculations.</param>
    /// <returns>An upper bound on the deviation over the complete modeled rectangles, or null when the
    /// surface representations, orientation or proof cannot establish a bound within the budget.</returns>
    /// <remarks>Fits the inward offset over the source spline chart. Compares a clamped polynomial candidate
    /// of degrees one through seventeen after aligning its axes, with a certificate over the common knot grid.
    /// Retained normal-offset definitions must pass their own certificates. The rectangles include points
    /// outside the trim loops.</remarks>
    /// <exception cref="ArgumentNullException">The sheet body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID, offset depth or deviation budget is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public double? GetOffsetSheetBound(BrepFaceId face, Brep sheet, BrepFaceId sheetFace, double depth, double budget,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(sheet);
        if (!(double.IsFinite(depth) && depth > 0))
            throw new ArgumentOutOfRangeException(nameof(depth));
        if (!(double.IsFinite(budget) && budget > 0))
            throw new ArgumentOutOfRangeException(nameof(budget));
        cancellationToken.ThrowIfCancellationRequested();
        var wall = RequireFaceForQuery(face);
        var made = sheet.RequireFaceForQuery(sheetFace);
        var quarter = .25 * budget;
        if (!(quarter > 0) || !made.Surface.Weights.IsEmpty || made.Surface.DegreeU > 17 || made.Surface.DegreeV > 17)
            return null;

        try
        {
            if (!ReadSheetProofSide(this, face, wall, cancellationToken, out var reversed, out var baseBound) ||
                !ReadSheetProofSide(sheet, sheetFace, made, cancellationToken, out _, out var sheetBound))
                return null;

            // The signed displacement follows the form's normal where the outer use is reversed.
            if (!wall.Surface.TryFitNormalOffset(reversed ? depth : -depth, quarter, out var fit, out var error, cancellationToken))
                return null;
            var prior = ((RoundedInterval)baseBound).TightAdd(sheetBound).TightAdd(error);
            if (!(prior.High < budget))
                return null;
            var aligned = AlignWallSheet(fit, made.Surface, cancellationToken);
            if (aligned is null || !HasSheetBoundCapacity(fit, aligned, cancellationToken))
                return null;
            // The comparison restricts to the union of the break sets directly. There is
            // no second rounded knot-insertion net to charge against the sheet's budget.
            var gap = fit.GetCertifiedDeviationBound(aligned, cancellationToken);
            var bound = prior.TightAdd(gap);
            return bound.IsFinite && bound.High <= budget ? bound.High : null;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool ReadSheetProofSide(Brep body, BrepFaceId id, BrepFace face, CancellationToken token,
        out bool reversed, out double bound)
    {
        reversed = default;
        bound = 0;
        token.ThrowIfCancellationRequested();
        // A spline crop made from a different authored chart would need its own lift certificate.
        if (!ReferenceEquals(face.Surface, face.NurbsForm) || face.SurfaceLabel is not (null or OffsetFaceDefinition) ||
            face.ProceduralSweep is not null || face.ProceduralBlend is not null || face.ScrewSweepDefinition is not null ||
            face.DraftedSurface is not null ||
            LazyInitializer.EnsureInitialized(ref body._outwardFaceSides, body.ReadOutwardSides)[id.Index] is not { } sense ||
            !body.TryGetFaceNormalAtUv(new(id, sense), face.Surface.ActiveSurfaceBounds.Midpoint, out _))
            return false;
        reversed = sense;
        if (face.OffsetDefinition is not { } definition)
            return true;
        if (!definition.CertifyForm(face.NurbsForm, token))
            return false;
        bound = definition.FormDeviationBound;
        return true;
    }

    private static bool HasSheetBoundCapacity(BSplineSurface fit, BSplineSurface sheet, CancellationToken token)
    {
        // Apply the native 512 × 512 work ceiling to the common knot grid before
        // computing polynomial enclosures. Shared knots contribute just one cut.
        const int maximumControls = 1 << 18;
        long u = CountBreaks(fit.KnotsU, sheet.KnotsU);
        long v = CountBreaks(fit.KnotsV, sheet.KnotsV);
        return (u + fit.DegreeU) * (v + fit.DegreeV) <= maximumControls &&
            (u + sheet.DegreeU) * (v + sheet.DegreeV) <= maximumControls;

        int CountBreaks(ReadOnlySpan<double> a, ReadOnlySpan<double> b)
        {
            var i = 0;
            var j = 0;
            var count = -1;
            while (i < a.Length || j < b.Length)
            {
                token.ThrowIfCancellationRequested();
                var next = j == b.Length || i < a.Length && a[i] < b[j] ? a[i] : b[j];
                while (i < a.Length && a[i] == next)
                    i++;
                while (j < b.Length && b[j] == next)
                    j++;
                count++;
            }
            return count;
        }
    }

    private static BSplineSurface? AlignWallSheet(BSplineSurface fit, BSplineSurface sheet, CancellationToken token)
    {
        // Keep the native corner order and tie rule. The four corners choose a correspondence,
        // while the full common-grid enclosure certifies it.
        var reference = Corners(fit);
        var candidate = Corners(sheet);
        var best = double.PositiveInfinity;
        var selected = -1;
        for (var chart = 0; chart < 8; chart++)
        {
            token.ThrowIfCancellationRequested();
            var sum = 0d;
            for (var i = 0; i < 4; i++)
            {
                var corner = i ^ (chart & 3);
                if ((chart & 4) != 0)
                    corner = (corner & 1) * 2 + (corner >> 1);
                sum += candidate[corner].OffsetFrom(reference[i]).Length;
            }
            if (sum < best)
            {
                best = sum;
                selected = chart;
            }
        }
        if (selected < 0)
            return null;

        var source = (selected & 4) == 0 ? sheet : sheet.SwapUV();
        var aligned = source;
        if ((selected & 1) != 0)
            aligned = aligned.ReverseU();
        if ((selected & 2) != 0)
            aligned = aligned.ReverseV();
        aligned = aligned.Reparameterize(fit.ActiveSurfaceBounds);
        // A reparameterization can round interior knots. Only compare the transformed net
        // when both affine maps preserve the authored chart exactly.
        return SameStations(source.KnotsU, aligned.KnotsU, (selected & 1) != 0) &&
            SameStations(source.KnotsV, aligned.KnotsV, (selected & 2) != 0) ? aligned : null;

        static Point3d[] Corners(BSplineSurface surface)
        {
            var (u0, u1) = surface.DomainU;
            var (v0, v1) = surface.DomainV;
            return [surface.Evaluate(u0, v0), surface.Evaluate(u1, v0), surface.Evaluate(u0, v1), surface.Evaluate(u1, v1)];
        }

        bool SameStations(ReadOnlySpan<double> a, ReadOnlySpan<double> b, bool flip)
        {
            if (!flip && a.SequenceEqual(b))
                return true;
            var start = Exact.FromDouble(flip ? a[^1] : a[0]);
            var width = Exact.FromDouble(flip ? a[0] : a[^1]) - start;
            var target = Exact.FromDouble(b[0]);
            var length = Exact.FromDouble(b[^1]) - target;
            for (var i = 0; i < b.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var station = Exact.FromDouble(a[flip ? a.Length - 1 - i : i]);
                if ((station - start) * length != (Exact.FromDouble(b[i]) - target) * width)
                    return false;
            }
            return true;
        }
    }
}
