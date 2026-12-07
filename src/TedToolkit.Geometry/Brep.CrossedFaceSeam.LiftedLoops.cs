// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts whole-period UV continuation in topology/face/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryLiftPeriodicFaceLoops(BrepFaceId id, BrepFace face, out Brep body, CancellationToken cancellationToken,
        SurfaceSeamDirections axes = SurfaceSeamDirections.Both)
    {
        body = this;
        var domain = face.Surface.ActiveSurfaceBounds;
        var resolution = FaceUvRegion.ReadResolution(domain);
        var periods = new Vector2d((axes & SurfaceSeamDirections.U) != 0 ? domain.Width : 0,
            (axes & SurfaceSeamDirections.V) != 0 ? domain.Height : 0);
        var outerBounds = Bounds2d.Empty;
        BrepLoop[]? rewritten = null;
        for (var i = 0; i < face.Loops.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loopId = face.Loops[i];
            var original = GetLoop(loopId);
            if (original.Vertex.HasValue)
                continue;
            if (!TryLiftPeriodicLoop(original, periods, resolution, out var lifted, out var bounds, cancellationToken))
                return false;

            if (i == 0)
                outerBounds = bounds;
            else
            {
                // Align each hole with the copy of the parameter chart used by the outer loop.
                if (!TryPlaceInside(outerBounds.U, bounds.U, periods.X, out var u) ||
                    !TryPlaceInside(outerBounds.V, bounds.V, periods.Y, out var v))
                    return false;
                if (u != 0 || v != 0)
                {
                    var trims = new BrepTrim[lifted.TrimCount];
                    for (var k = 0; k < trims.Length; k++)
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        var trim = lifted.GetTrim(k);
                        var curve = trim.ParameterCurve;
                        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                        var spline = BrepCurveGeometry.ToBoundedSpline(curve, range, resolution);
                        trims[k] = trim with { ParameterCurve = TranslateUvSpline(spline, new(u, v)).Reparameterize(range) };
                    }
                    lifted = new(trims);
                }
            }

            if (ReferenceEquals(lifted, original))
                continue;
            for (var k = 0; k < _faces.Length; k++)
                if (k != id.Index && _faces[k].Loops.Contains(loopId))
                    return false;
            rewritten ??= (BrepLoop[])_loops.Clone();
            rewritten[loopId.Index] = lifted;
        }

        if (rewritten is not null)
            body = new(_vertices, _edges, rewritten, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return true;

        bool TryPlaceInside(ParameterInterval outer, ParameterInterval inner, double period, out double shift)
        {
            if (period == 0)
            {
                shift = 0;
                return inner.Min >= outer.Min - resolution * 8 && inner.Max <= outer.Max + resolution * 8;
            }
            var minimum = Math.Ceiling((outer.Min - inner.Min - resolution * 8) / period);
            var maximum = Math.Floor((outer.Max - inner.Max + resolution * 8) / period);
            shift = minimum * period;
            return minimum == maximum && double.IsFinite(shift);
        }
    }

    private static bool TryLiftPeriodicLoop(BrepLoop loop, Vector2d periods, double resolution, out BrepLoop result,
        out Bounds2d bounds, CancellationToken cancellationToken)
    {
        result = loop;
        bounds = Bounds2d.Empty;
        if (loop.TrimCount == 0)
            return false;

        var tolerance = resolution * 8;
        var trims = new BrepTrim[loop.TrimCount];
        Point3d? first = null;
        var previous = default(Point3d);
        var changed = false;
        for (var i = 0; i < trims.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            var curve = trim.ParameterCurve;
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var spline = BrepCurveGeometry.ToBoundedSpline(curve, range, resolution);
            var knots = new List<double> { spline.DomainStart };
            foreach (var knot in spline.Knots)
                if (knot > knots[^1] && spline.HasPointQueryBreak(knot))
                    knots.Add(knot);
            knots.Add(spline.DomainEnd);
            var pieces = new BSplineCurve[knots.Count - 1];
            var replace = pieces.Length > 1;
            for (var j = 0; j < pieces.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var index = trim.IsReversed ? pieces.Length - 1 - j : j;
                var piece = replace ? spline.Extract(new(knots[index], knots[index + 1])) : spline;
                var low = piece.Evaluate(piece.DomainStart);
                var high = piece.Evaluate(piece.DomainEnd, SplineKnotSide.Left);
                var start = trim.IsReversed ? high : low;
                var end = trim.IsReversed ? low : high;
                var shift = default(Vector2d);
                if (first is null)
                    first = start;
                else
                {
                    shift = new(Place(previous.X - start.X, periods.X), Place(previous.Y - start.Y, periods.Y));
                    if (!double.IsFinite(shift.X) || !double.IsFinite(shift.Y) ||
                        double.Hypot(start.X + shift.X - previous.X, start.Y + shift.Y - previous.Y) > tolerance)
                        return false;
                }

                // At a full knot both clamped sides must have the same endpoint after lifting.
                // Reuse the previous endpoint within the UV roundoff bound and keep the authored knot positions.
                if (shift != default || j != 0)
                {
                    piece = TranslateUvSpline(piece, shift, j == 0 ? null : previous, trim.IsReversed);
                    replace = true;
                }
                pieces[index] = piece;
                previous = new(end.X + shift.X, end.Y + shift.Y, 0);
                foreach (var point in piece.ControlPoints)
                    bounds = bounds.Include(new(point.X, point.Y));
            }

            if (replace)
                trim = trim with { ParameterCurve = JoinConsecutiveClampedSpans(pieces).Reparameterize(range) };
            trims[i] = trim;
            changed |= replace;
        }

        if (first is not { } startPoint || double.Hypot(previous.X - startPoint.X, previous.Y - startPoint.Y) > tolerance)
            return false;
        if (changed)
            result = new(trims);
        return true;

        static double Place(double distance, double period) => period > 0 ? Math.Round(distance / period) * period : 0;
    }

    private static BSplineCurve TranslateUvSpline(BSplineCurve curve, Vector2d shift, Point3d? sharedEnd = null, bool reversed = false)
    {
        var points = curve.ControlPoints.ToArray();
        for (var i = 0; i < points.Length; i++)
        {
            points[i] = new(points[i].X + shift.X, points[i].Y + shift.Y, 0);
            if (!points[i].IsFinite)
                throw new ArithmeticException("The lifted trim exceeds the finite parameter range.");
        }
        if (sharedEnd is { } point)
            points[reversed ? points.Length - 1 : 0] = point;
        return BSplineCurve.FromControlNet(curve.Degree, points, curve.Knots, curve.Weights);
    }

    private static BSplineCurve JoinConsecutiveClampedSpans(BSplineCurve[] pieces)
    {
        if (pieces.Length == 1)
            return pieces[0];
        var points = new List<Point3d>();
        var knots = new List<double>();
        var weighted = !pieces[0].Weights.IsEmpty;
        var weights = new List<double>();
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            points.AddRange(piece.ControlPoints.ToArray());
            knots.AddRange(piece.Knots[(i == 0 ? 0 : piece.Degree + 1)..].ToArray());
            if (weighted)
                weights.AddRange(piece.Weights.ToArray());
        }
        return BSplineCurve.FromControlNet(pieces[0].Degree, points.ToArray(), knots.ToArray(), weights.ToArray());
    }
}
