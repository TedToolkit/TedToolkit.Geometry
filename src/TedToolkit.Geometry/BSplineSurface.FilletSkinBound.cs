// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// The straight, equal-radius ball family in blend/fillet_intersector/skin_bound.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Bounds the skin's absolute signed distance to the envelope of equal-radius balls along a finite straight spine.</summary>
    /// <param name="centers">The segment swept by the centers of the solved ball family.</param>
    /// <param name="radius">The nonnegative ball radius in model units.</param>
    /// <param name="tolerance">The model-space bound below which subdivision can stop.</param>
    /// <param name="bound">An upper bound over the entire rectangle, or positive infinity if unproved.</param>
    /// <param name="rectangle">An active UV rectangle, or null for the whole surface.</param>
    /// <param name="cancellationToken">Cancels knot-cell extraction and subdivision.</param>
    /// <returns>True when a finite bound was proved. It can exceed the requested tolerance.</returns>
    /// <remarks>The signed distance at a point is its distance to the finite center segment minus the radius.
    /// The proof uses positive rational Bernstein weights and supports spline degrees one through eight.</remarks>
    public bool TryBoundStraightFilletSkin(LineSegment3d centers, double radius, double tolerance, out double bound,
        Bounds2d? rectangle = null, CancellationToken cancellationToken = default)
    {
        const int pieceLimit = 256;
        cancellationToken.ThrowIfCancellationRequested();
        bound = double.PositiveInfinity;
        var area = rectangle ?? ActiveSurfaceBounds;
        if (!centers.Start.IsFinite || !centers.End.IsFinite || !(radius >= 0 && double.IsFinite(radius)) ||
            !(tolerance > 0 && double.IsFinite(tolerance)) || DegreeU > ProjectedBoundDegree || DegreeV > ProjectedBoundDegree ||
            !IsContinuousDomain(KnotsU, DegreeU, area.Min.X, area.Max.X) || !IsContinuousDomain(KnotsV, DegreeV, area.Min.Y, area.Max.Y))
            return false;
        var origin = new RoundedVector3d(centers.Start);
        var direction = new RoundedVector3d(centers.End) - origin;
        var length = direction.ScaledLength();
        if (!length.IsFinite || !(length.Low > 0))
            return false;
        var axis = direction / length;
        var us = ReadSpans(KnotsU, DegreeU, area.U);
        var vs = ReadSpans(KnotsV, DegreeV, area.V);
        if (us.Length == 0 || vs.Length == 0 || (long)us.Length * vs.Length > pieceLimit)
            return false;
        var product = new SquareBernsteinGrid(DegreeU, DegreeV);
        var queue = new Queue<(ProofControl[] Net, bool AlongU)>();
        foreach (var (u, iu) in us)
        foreach (var (v, iv) in vs)
        {
            cancellationToken.ThrowIfCancellationRequested();
            queue.Enqueue((ReadRadialProofCell(origin, u, iu, v, iv), true));
        }
        var made = queue.Count;
        var worst = 0d;
        while (queue.TryDequeue(out var cell))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryReadSkinDistance(cell.Net, product, axis, length, radius, out var range))
                return false;
            // The lower end also bounds the absolute error from below throughout this cell.
            // Subdivision cannot bring a uniformly offset tube under tolerance.
            var underLimit = range.High <= tolerance;
            var tight = range.High - range.Low <= Math.Max(tolerance, range.High) * 1e-8;
            if (underLimit || tight || made + 2 > pieceLimit)
            {
                worst = Math.Max(worst, range.High);
                continue;
            }
            var (a, b) = BisectControlGrid(cell.Net, DegreeU, DegreeV, cell.AlongU);
            queue.Enqueue((a, !cell.AlongU));
            queue.Enqueue((b, !cell.AlongU));
            made += 2;
        }
        bound = worst;
        return true;
    }

    private static bool TryReadSkinDistance(ProofControl[] controls, SquareBernsteinGrid product, RoundedVector3d axis,
        Interval length, double radius, out Interval absolute)
    {
        absolute = default;
        var x = new Interval[controls.Length];
        var y = new Interval[controls.Length];
        var z = new Interval[controls.Length];
        var weights = new Interval[controls.Length];
        var excess = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            var (p, w) = controls[i];
            if (!p.IsFinite || !w.IsFinite || !(w.Low > 0))
                return false;
            var transverse = p.Cross(axis);
            (x[i], y[i], z[i], weights[i]) = (transverse.X, transverse.Y, transverse.Z, w);
            var along = p.Dot(axis).TightDivide(w);
            if (!along.IsFinite) return false;
            excess = Math.Max(excess, Math.Max(-along.Low, along.TightSubtract(length).High));
        }
        var xx = product.Square(x);
        var yy = product.Square(y);
        var zz = product.Square(z);
        var ww = product.Square(weights);
        var low = double.PositiveInfinity;
        var high = 0d;
        for (var i = 0; i < ww.Length; i++)
        {
            // Positive denominator coefficients make the quotient a convex combination of these ratios.
            var quotient = xx[i].TightAdd(yy[i]).TightAdd(zz[i]).TightDivide(ww[i]);
            if (!(ww[i].Low > 0 && quotient.IsFinite)) return false;
            low = Math.Min(low, quotient.Low);
            high = Math.Max(high, quotient.High);
        }
        // Beyond either endpoint the squared distance gains the squared axial excess.
        var upper = ((Interval)high).TightAdd(((Interval)excess).TightMultiply(excess));
        if (!upper.IsFinite) return false;
        var distance = new Interval(Math.Max(0, Math.BitDecrement(Math.Sqrt(Math.Max(0, low)))),
            Math.BitIncrement(Math.Sqrt(upper.High))).TightSubtract(radius);
        if (!distance.IsFinite) return false;
        absolute = new(Math.Max(0, Math.Max(distance.Low, -distance.High)), distance.Magnitude);
        return true;
    }
}
