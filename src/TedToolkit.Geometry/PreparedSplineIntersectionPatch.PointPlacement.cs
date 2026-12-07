// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the point placement on Bézier pieces in crates/ssi/src/invert.rs.

namespace TedToolkit.Geometry;

public sealed partial class PreparedSplineIntersectionPatch
{
    private readonly double _size;

    /// <summary>Recovers parameters that reproduce a spatial point on this chart or a nearby end-cell continuation.</summary>
    /// <param name="point">The finite spatial point.</param>
    /// <param name="parameters">The recovered UV coordinates on success.</param>
    /// <param name="hint">An optional prior witness used to start the local solve.</param>
    /// <returns>True when the recovered chart coordinates reproduce the point within 10⁻⁹ of the chart size.</returns>
    /// <remarks>
    /// On a closed chart, an in-domain solution is preferred to a continuation beyond its seam.
    /// When inverse refinement is singular, a bounded witness is accepted if its evaluated point already reproduces the query.
    /// </remarks>
    /// <exception cref="ArgumentException">The spatial point or hint is nonfinite.</exception>
    public bool TryPlacePoint(Point3d point, out Point2d parameters, Point2d? hint = null)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The point must be finite.", nameof(point));
        if (hint is { } uv && !IsFinite(uv))
            throw new ArgumentException("The hint must be finite.", nameof(hint));
        parameters = default;
        if (!double.IsFinite(_size))
            return false;

        var domain = Surface.ActiveSurfaceBounds;
        var found = hint is { } seed && TryLocal(point, seed, out parameters);
        if (found && (ClosedDirections == SurfaceSeamDirections.None || domain.Contains(parameters)))
            return true;
        try
        {
            if (Surface.TryGetClosestDrop(point, double.PositiveInfinity, null, out var drop))
            {
                if (!TryLocal(point, drop.Parameters, out var recovered))
                {
                    if (!ReproducesPoint(drop.Distance))
                        return found;
                    recovered = drop.Parameters;
                }
                if (!found || Margin(recovered) > Margin(parameters))
                {
                    parameters = recovered;
                    return true;
                }
            }
        }
        catch (ArithmeticException)
        {
            return found;
        }
        return found;

        double Margin(Point2d p) => Math.Min(Math.Min(p.X - domain.Min.X, domain.Max.X - p.X) / domain.Width,
            Math.Min(p.Y - domain.Min.Y, domain.Max.Y - p.Y) / domain.Height);
    }

    private bool TryLocal(Point3d point, Point2d seed, out Point2d parameters)
    {
        parameters = default;
        var bounds = Surface.ActiveSurfaceBounds;
        for (var round = 0; round < 4; round++)
        {
            var bounded = bounds.Clamp(seed);
            BSplineSurface? piece = null;
            foreach (var candidate in Pieces.Span)
                if (candidate.Surface.ActiveSurfaceBounds.Contains(bounded))
                {
                    piece = candidate.Surface;
                    break;
                }
            if (piece is null || !TryPlaceOnCell(piece, point, seed, out var uv))
                return false;
            if (!bounds.Contains(uv) || piece.ActiveSurfaceBounds.Contains(uv))
            {
                parameters = uv;
                return true;
            }
            // On another knot span, the piece's continuation may parameterize the same shape differently.
            seed = uv;
        }
        return false;
    }

    private bool TryPlaceOnCell(BSplineSurface piece, Point3d point, Point2d seed, out Point2d parameters)
    {
        parameters = default;
        var cell = piece.ActiveSurfaceBounds;
        var x = (seed.X - cell.Min.X) / cell.Width;
        var y = (seed.Y - cell.Min.Y) / cell.Height;
        Span<Vector3d> partials = stackalloc Vector3d[2];
        try
        {
            for (var i = 0; i < 40; i++)
            {
                if (!(Math.Abs(x) <= 3 && Math.Abs(y) <= 3))
                    return false;
                var u = cell.U.Evaluate(x);
                var v = cell.V.Evaluate(y);
                var at = piece.EvaluateContinuedEndSpans(u, v, 1, partials, SplineKnotSide.Right, SplineKnotSide.Right);
                var a = partials[1].Scale(cell.Width);
                var b = partials[0].Scale(cell.Height);
                var scale = Math.Max(a.MaximumMagnitude, b.MaximumMagnitude);
                if (!(scale > 0 && double.IsFinite(scale)))
                    return false;
                a = a.Divide(scale);
                b = b.Divide(scale);
                var delta = point.OffsetFrom(at).Divide(scale);
                var aa = a.Dot(a);
                var ab = a.Dot(b);
                var bb = b.Dot(b);
                var damping = 1e-24 * (aa + bb);
                var det = a.Cross(b).LengthSquared + damping * (aa + bb + damping);
                var da = a.Dot(delta);
                var db = b.Dot(delta);
                var dx = ((bb + damping) * da - ab * db) / det;
                var dy = ((aa + damping) * db - ab * da) / det;
                x += dx;
                y += dy;
                if (Math.Max(Math.Abs(dx), Math.Abs(dy)) < 1e-15)
                    break;
            }
            if (!(Math.Abs(x) <= 3 && Math.Abs(y) <= 3))
                return false;
            var uv = new Point2d(cell.U.Evaluate(x), cell.V.Evaluate(y));
            var hit = piece.EvaluateContinuedEndSpans(uv.X, uv.Y, 1, partials, SplineKnotSide.Right, SplineKnotSide.Right);
            if (!ReproducesPoint(hit.OffsetFrom(point).Length))
                return false;
            parameters = uv;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private bool ReproducesPoint(double distance) => distance <= _size * 1e-9;

    private static bool IsFinite(Point2d uv) => double.IsFinite(uv.X) && double.IsFinite(uv.Y);
}
