// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts proved_singular and largest_wall in SolidCore's offset/construction/sheets.rs.

namespace TedToolkit.Geometry;

/// <summary>Reports a location where a normal offset reaches or exceeds a principal curvature radius.</summary>
/// <param name="Parameters">The parameter location of the observed curvature radius.</param>
/// <param name="Radius">The principal curvature radius on the displaced side, in model units.</param>
/// <param name="IsCollapse">True when the radius equals the offset magnitude within the requested resolution.</param>
/// <param name="SideU">The side used to evaluate the U derivative at a knot.</param>
/// <param name="SideV">The side used to evaluate the V derivative at a knot.</param>
public readonly record struct SurfaceOffsetSingularity(Point2d Parameters, double Radius, bool IsCollapse,
    SplineKnotSide SideU, SplineKnotSide SideV);

public sealed partial class BSplineSurface
{
    /// <summary>Searches the surface for a principal curvature radius reached by its normal offset.</summary>
    /// <param name="distance">The offset distance along the oriented U-by-V normal.</param>
    /// <param name="resolution">The finite nonnegative model-space tolerance for classifying collapse.</param>
    /// <param name="singularity">The smallest radius found on the displaced side and its location on success.</param>
    /// <param name="domain">The search rectangle, or the active surface domain.</param>
    /// <param name="cancellationToken">Cancels the search.</param>
    /// <returns>True when the search finds a radius that the offset reaches within the resolution.</returns>
    /// <remarks>A finite set of samples and a local refinement select the witness. When a location is singular
    /// on the basis surface, the search skips it. A negative result leaves global regularity undecided.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance, resolution, or search rectangle is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryFindOffsetSingularity(double distance, double resolution, out SurfaceOffsetSingularity singularity,
        Bounds2d? domain = null, CancellationToken cancellationToken = default)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(resolution >= 0 && double.IsFinite(resolution)))
            throw new ArgumentOutOfRangeException(nameof(resolution));
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        cancellationToken.ThrowIfCancellationRequested();
        singularity = default;
        if (distance == 0 || !TryFindOffsetRadius(bounds, distance > 0, cancellationToken, out var best))
            return false;
        var gap = best.Radius - Math.Abs(distance);
        if (gap > resolution)
            return false;
        var point = new Point2d(best.U.Evaluate(best.Local.X), best.V.Evaluate(best.Local.Y));
        singularity = new(point, best.Radius, gap >= -resolution,
            SideOfSample(point.X, best.U), SideOfSample(point.Y, best.V));
        return true;
    }

    private bool TryFindOffsetRadius(Bounds2d bounds, bool positive, CancellationToken cancellationToken, out RadiusSite site)
    {
        site = default;
        var best = new RadiusSite(double.PositiveInfinity, default, default, default);
        var firstU = SplineBasis.FindSpan(_knotsU, DegreeU, bounds.U.Min, SplineKnotSide.Right);
        var lastU = SplineBasis.FindSpan(_knotsU, DegreeU, bounds.U.Max, SplineKnotSide.Left);
        var firstV = SplineBasis.FindSpan(_knotsV, DegreeV, bounds.V.Min, SplineKnotSide.Right);
        var lastV = SplineBasis.FindSpan(_knotsV, DegreeV, bounds.V.Max, SplineKnotSide.Left);
        for (var i = firstU; i <= lastU; i++)
        {
            var u = new ParameterInterval(Math.Max(_knotsU[i], bounds.U.Min), Math.Min(_knotsU[i + 1], bounds.U.Max));
            if (u.Length <= 0)
                continue;
            for (var j = firstV; j <= lastV; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var v = new ParameterInterval(Math.Max(_knotsV[j], bounds.V.Min), Math.Min(_knotsV[j + 1], bounds.V.Max));
                if (v.Length <= 0)
                    continue;

                const int divisions = 8;
                for (var a = 0; a <= divisions; a++)
                for (var b = 0; b <= divisions; b++)
                    TestSite(u, v, new(a / (double)divisions, b / (double)divisions));
            }
        }
        if (!double.IsFinite(best.Radius))
            return false;

        var step = 1d / 16;
        for (var i = 0; i < 60; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var previous = best.Radius;
            TestNeighbor(-step, 0);
            TestNeighbor(step, 0);
            TestNeighbor(0, -step);
            TestNeighbor(0, step);
            if (best.Radius == previous)
                step *= .5;
        }

        site = best;
        return true;

        void TestNeighbor(double du, double dv) => TestSite(best.U, best.V,
            new(Math.Clamp(best.Local.X + du, 0, 1), Math.Clamp(best.Local.Y + dv, 0, 1)));

        void TestSite(ParameterInterval u, ParameterInterval v, Point2d site)
        {
            var parameterU = u.Evaluate(site.X);
            var parameterV = v.Evaluate(site.Y);
            var radius = ReadOffsetRadius(parameterU, parameterV,
                SideOfSample(parameterU, u), SideOfSample(parameterV, v), positive);
            if (radius < best.Radius)
                best = new(radius, u, v, site);
        }
    }

    private static SplineKnotSide SideOfSample(double parameter, ParameterInterval range) =>
        parameter == range.Max ? SplineKnotSide.Left : SplineKnotSide.Right;

    private double ReadOffsetRadius(double u, double v, SplineKnotSide sideU, SplineKnotSide sideV, bool positive)
    {
        if (!TryEvaluateCurvatureCore(u, v, sideU, sideV, out var curvature, allowLimitingNormal: false))
            return double.PositiveInfinity;
        var principal = positive ? curvature.MaximumCurvature : curvature.MinimumCurvature;
        var sign = positive ? 1d : -1d;
        return sign * principal.Significand > 0
            ? ScaledNumber.From(sign).Divide(principal).ToDouble()
            : double.PositiveInfinity;
    }

    private readonly record struct RadiusSite(double Radius, ParameterInterval U, ParameterInterval V, Point2d Local);
}
