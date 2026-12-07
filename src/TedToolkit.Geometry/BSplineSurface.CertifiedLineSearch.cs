// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular-box subdivision in solidcore/src/surface/surface/certified_line.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The proved crossings and unresolved parameter boxes from a bounded spline-line search.</summary>
/// <param name="Crossings">The unique crossings of the decided boxes, sorted by increasing line parameter.</param>
/// <param name="UnresolvedBoxes">The UV boxes that may still contain intersections in the supplied line range.</param>
/// <param name="ExaminedBoxes">The number of parameter boxes examined.</param>
public sealed record SplineLineSearchResult(ImmutableArray<SplineLineIntersectionCertificate> Crossings,
    ImmutableArray<Bounds2d> UnresolvedBoxes, int ExaminedBoxes)
{
    /// <summary>Whether the result accounts for the entire search region.</summary>
    public bool IsComplete => UnresolvedBoxes.IsEmpty;
}

public sealed partial class BSplineSurface
{
    private const int MaximumLineSearchDepth = 32;

    /// <summary>Searches a bounded spline chart for transverse intersections with a line.</summary>
    /// <param name="line">The line with a finite origin and a finite nonzero direction.</param>
    /// <param name="surfaceRange">The positive UV rectangle inside the surface's active domain.</param>
    /// <param name="lineRange">The finite positive-width range in the line's original parameter.</param>
    /// <param name="boxBudget">The maximum number of boxes examined, including enlarged proof boxes.</param>
    /// <param name="cancellationToken">Cancels the search between boxes.</param>
    /// <returns>The proved crossings and any parts of the chart still requiring a decision.</returns>
    /// <remarks>Search boxes are split at interior knots first. Roots on the supplied boundary or a nonsmooth knot, tangencies, and coincident strips can leave unresolved boxes.</remarks>
    /// <exception cref="ArgumentException">The origin or direction of the line is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A range or the box budget is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public SplineLineSearchResult SearchCertifiedLineIntersections(Line3d line, Bounds2d surfaceRange, ParameterInterval lineRange,
        int boxBudget = 4096, CancellationToken cancellationToken = default)
    {
        ValidateLineSearchArguments(line, surfaceRange, lineRange, boxBudget);

        line.Direction.TryNormalizeDirection(out var unit);
        var direction = new RoundedVector3d(unit);
        var crossings = new List<(SplineLineIntersectionCertificate Proof, Bounds2d UniqueIn)>();
        var unresolved = ImmutableArray.CreateBuilder<Bounds2d>();
        var pending = new Stack<(Bounds2d Range, int Depth)>();
        pending.Push((surfaceRange, 0));
        var examined = 0;
        while (examined < boxBudget && pending.TryPop(out var item))
        {
            cancellationToken.ThrowIfCancellationRequested();
            examined++;
            var (range, depth) = item;
            var proof = CertifyLineIntersection(line, range, lineRange, out var jet, out var touchesProofBox);
            var uniquenessRegion = range;
            if (touchesProofBox && examined < boxBudget)
            {
                uniquenessRegion = ExpandLineSearchBox(range, surfaceRange);
                if (uniquenessRegion != range)
                {
                    examined++;
                    proof = CertifyLineIntersection(line, uniquenessRegion, lineRange, out _, out _, allowSmoothKnots: true);
                }
            }
            if (proof.Status == SplineLineIntersectionStatus.UniqueCrossing)
            {
                // The same UV point has one line parameter. A root enclosed in
                // another root's uniqueness region must be that same root.
                if (!crossings.Any(crossing => ContainsRoot(crossing.UniqueIn, proof.SurfaceParameters) ||
                        ContainsRoot(uniquenessRegion, crossing.Proof.SurfaceParameters)))
                    crossings.Add((proof, uniquenessRegion));
                continue;
            }
            if (proof.Status == SplineLineIntersectionStatus.Excluded)
                continue;

            if (depth >= MaximumLineSearchDepth || !TrySplitLineSearchBox(range, surfaceRange, direction, jet, out var lower, out var upper))
                unresolved.Add(range);
            else
            {
                pending.Push((upper, depth + 1));
                pending.Push((lower, depth + 1));
            }
        }
        foreach (var item in pending)
            unresolved.Add(item.Range);
        return new([.. crossings.Select(crossing => crossing.Proof).OrderBy(proof => proof.LineParameter.Min)],
            unresolved.ToImmutable(), examined);

        static bool ContainsRoot(Bounds2d domain, Bounds2d root) => domain.Contains(root.Min) && domain.Contains(root.Max);
    }

    private Bounds2d ExpandLineSearchBox(Bounds2d range, Bounds2d original) =>
        new(ExpandAcrossSmoothKnots(range.U, original.U, _knotsU, DegreeU),
            ExpandAcrossSmoothKnots(range.V, original.V, _knotsV, DegreeV));

    private static ParameterInterval ExpandAcrossSmoothKnots(ParameterInterval range, ParameterInterval original,
        ReadOnlySpan<double> knots, int degree)
    {
        var pad = range.Length / 8;
        var expanded = new ParameterInterval(Math.Max(original.Min, range.Min - pad), Math.Min(original.Max, range.Max + pad));
        if (!SurfaceCertification.CrossesFirstDerivativeBreak(knots, degree, new(expanded.Min, expanded.Max)))
            return expanded;
        var span = SplineBasis.FindSpan(knots, degree, range.Min);
        return new(Math.Max(expanded.Min, knots[span]), Math.Min(expanded.Max, knots[span + 1]));
    }

    private void ValidateLineSearchArguments(Line3d line, Bounds2d surfaceRange, ParameterInterval lineRange, int boxBudget)
    {
        if (!line.Origin.IsFinite || !line.Direction.IsFinite || line.Direction == default)
            throw new ArgumentException("Use a finite line with a nonzero direction.", nameof(line));
        var (min, max) = (surfaceRange.Min, surfaceRange.Max);
        var (u, v) = (DomainU, DomainV);
        if (!(u.Start <= min.X && min.X < max.X && max.X <= u.End && v.Start <= min.Y && min.Y < max.Y && max.Y <= v.End &&
              double.IsFinite(surfaceRange.Width) && double.IsFinite(surfaceRange.Height)))
            throw new ArgumentOutOfRangeException(nameof(surfaceRange));
        if (!(lineRange.Length > 0 && double.IsFinite(lineRange.Length)))
            throw new ArgumentOutOfRangeException(nameof(lineRange));
        if (boxBudget <= 0)
            throw new ArgumentOutOfRangeException(nameof(boxBudget));
    }

    private bool TrySplitLineSearchBox(Bounds2d range, Bounds2d original, RoundedVector3d direction,
        SurfaceCertification.GapSurfaceJet jet, out Bounds2d lower, out Bounds2d upper, double minimumTransverseWidth = 0)
    {
        var u = range.U;
        var v = range.V;
        var uKnot = FindLineSearchKnot(_knotsU, DegreeU, u);
        var vKnot = FindLineSearchKnot(_knotsV, DegreeV, v);
        var acrossU = jet.U.Cross(direction).ScaledLength().High * u.Length;
        var acrossV = jet.V.Cross(direction).ScaledLength().High * v.Length;
        var preferU = double.IsFinite(acrossU) && double.IsFinite(acrossV) && acrossU != acrossV
            ? acrossU > acrossV : u.Length / original.Width >= v.Length / original.Height;
        var alongU = uKnot.HasValue != vKnot.HasValue ? uKnot.HasValue : preferU;
        var x = uKnot ?? u.Midpoint;
        var y = vKnot ?? v.Midpoint;
        var canSplitU = u.Min < x && x < u.Max &&
            (uKnot.HasValue || minimumTransverseWidth == 0 || !(acrossU <= minimumTransverseWidth));
        var canSplitV = v.Min < y && y < v.Max &&
            (vKnot.HasValue || minimumTransverseWidth == 0 || !(acrossV <= minimumTransverseWidth));
        if ((alongU || !canSplitV) && canSplitU)
        {
            lower = new(new ParameterInterval(u.Min, x), v);
            upper = new(new ParameterInterval(x, u.Max), v);
            return true;
        }
        if (canSplitV)
        {
            lower = new(u, new ParameterInterval(v.Min, y));
            upper = new(u, new ParameterInterval(y, v.Max));
            return true;
        }
        lower = upper = default;
        return false;
    }

    private static double? FindLineSearchKnot(ReadOnlySpan<double> knots, int degree, ParameterInterval range)
    {
        var middle = range.Midpoint;
        var span = SplineBasis.FindSpan(knots, degree, middle);
        var left = knots[span];
        var right = knots[span + 1];
        if (range.Min < left && (right >= range.Max || middle - left <= right - middle))
            return left;
        return right < range.Max ? right : null;
    }
}
