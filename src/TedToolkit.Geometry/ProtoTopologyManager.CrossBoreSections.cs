// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Supplies regular paired section curves for the through-drill in fork_eb883ad_keep_features.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    internal void PrepareCrossBoreSections(ProtoBodyFaceIntersections pair, BrepFaceId outerId, BrepFaceId innerId,
        double tolerance, CancellationToken token)
    {
        var outer = pair.First.GetFace(outerId);
        var inner = pair.Second.GetFace(innerId);
        if (outer.SurfaceLabel is not CylinderFaceLabel stock || inner.SurfaceLabel is not CylinderFaceLabel drill ||
            !(stock.Radius > drill.Radius + tolerance) || Math.Abs(stock.Frame.ZAxis.Dot(drill.Frame.ZAxis)) > 1e-12 ||
            Math.Abs(drill.Frame.Origin.OffsetFrom(stock.Frame.Origin).Dot(stock.Frame.ZAxis.Cross(drill.Frame.ZAxis))) > tolerance ||
            !outer.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(stock.Frame, stock.Radius)) ||
            !inner.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(drill.Frame, drill.Radius)))
            return;
        var updates = new List<(ProtoEdgeId Id, ProtoEdge Replacement)>();
        foreach (var id in pair.Edges)
        {
            token.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge.IsSplitPart || edge.PrimaryGeometry.HasValue || !edge.OtherCurves.IsEmpty ||
                edge.Definition is not { FirstTrim: BSplineCurve2d a, SecondTrim: BSplineCurve2d b, Sources: { } sources } definition ||
                sources.First.Witness.Face != outerId || sources.Second.Witness.Face != innerId ||
                !ReferenceEquals(sources.First.Body, pair.First) || !ReferenceEquals(sources.Second.Body, pair.Second))
                return;
            var limit = Math.Min(tolerance, Math.Min(edge.Tolerance, definition.Tolerance));
            if (!(limit > 0) || FitCrossBoreSection(stock, outer.Surface, inner.Surface, edge, a, b, limit, token) is not { } section)
                return;
            updates.Add((id, edge with
            {
                Curve = section.Model,
                Definition = definition with
                {
                    FirstTrim = BSplineCurve2d.FromPolynomialFit(section.Stock),
                    SecondTrim = BSplineCurve2d.FromPolynomialFit(section.Drill),
                },
            }));
        }
        foreach (var (id, replacement) in updates) _edges[id.Index] = replacement;
    }

    private sealed record CrossBoreCurves(BSplineCurve Model, BSplineCurve Stock, BSplineCurve Drill);
    private readonly record struct CrossBoreSample(Point3d Model, Point3d Stock, Point3d Drill);

    private static CrossBoreCurves? FitCrossBoreSection(CylinderFaceLabel carrier, BSplineSurface stock, BSplineSurface drill,
        ProtoEdge source, BSplineCurve2d stockGuide, BSplineCurve2d drillGuide, double tolerance, CancellationToken token)
    {
        var range = source.Interval;
        var bounds = drill.ActiveSurfaceBounds;
        var stockBounds = stock.ActiveSurfaceBounds;
        var from = drillGuide.Evaluate(range.Min).X;
        var to = drillGuide.Evaluate(range.Max).X;
        var turns = Math.Abs(to - from) / bounds.Width;
        if (!(turns > 0 && turns <= 1 + 1e-12)) return null;
        var spans = Math.Max(1, (int)Math.Ceiling(128 * turns - 1e-10));
        var knots = new List<double>(3 * spans + 5);
        var model = new List<Point3d>(3 * spans + 1);
        var outer = new List<Point3d>(3 * spans + 1);
        var inner = new List<Point3d>(3 * spans + 1);
        // Both closed cut rims are regular in the drill's circumferential parameter. The original
        // section clock can stop at an extremum of the other cylinder and fold a fitted UV guide.
        for (var i = 0; i <= spans; ++i)
        {
            token.ThrowIfCancellationRequested();
            var x = (double)i / spans;
            var before = Math.Max(0, x - 1e-5 / spans);
            var after = Math.Min(1, x + 1e-5 / spans);
            if (Sample(x) is not { } point || Sample(before) is not { } lower || Sample(after) is not { } upper)
                return null;
            var tangentScale = 1 / (3 * spans * (after - before));
            AddControls(model, point.Model, upper.Model.OffsetFrom(lower.Model).Scale(tangentScale));
            AddControls(outer, point.Stock, upper.Stock.OffsetFrom(lower.Stock).Scale(tangentScale));
            AddControls(inner, point.Drill, upper.Drill.OffsetFrom(lower.Drill).Scale(tangentScale));
            for (var j = 0; j < (i == 0 || i == spans ? 4 : 3); ++j) knots.Add(range.Evaluate(x));

            void AddControls(List<Point3d> controls, Point3d position, Vector3d offset)
            {
                if (i > 0) controls.Add(position.Along(offset, -1));
                controls.Add(position);
                if (i < spans) controls.Add(position.Along(offset, 1));
            }
        }
        var spatial = new BSplineCurve(3, model.ToArray(), knots.ToArray());
        if (spatial.Evaluate(range.Min).OffsetFrom(source.Curve.Evaluate(range.Min)).Length > tolerance ||
            spatial.Evaluate(range.Max).OffsetFrom(source.Curve.Evaluate(range.Max)).Length > tolerance) return null;
        var a = new BSplineCurve(3, outer.ToArray(), spatial.Knots);
        var b = new BSplineCurve(3, inner.ToArray(), spatial.Knots);
        return Fits(a, stock) && Fits(b, drill) ? new(spatial, a, b) : null;

        bool Fits(BSplineCurve trim, BSplineSurface face) =>
            spatial.TryBoundLiftGap(trim, face, out var gap, range, resolution: tolerance / 100,
                sufficientBound: tolerance, cancellationToken: token) && gap <= tolerance;

        CrossBoreSample? Sample(double fraction)
        {
            var u = double.Lerp(from, to, fraction);
            if (u < bounds.U.Min || u > bounds.U.Max) return null;
            var start = drill.Evaluate(u, bounds.V.Min);
            var ruling = drill.Evaluate(u, bounds.V.Max).OffsetFrom(start);
            var axis = carrier.Frame.ZAxis;
            var radial = start.OffsetFrom(carrier.Frame.Origin).Cross(axis);
            var transverse = ruling.Cross(axis);
            var linear = radial.Dot(transverse);
            var quadratic = transverse.LengthSquared;
            var discriminant = linear * linear - quadratic * (radial.LengthSquared - carrier.Radius * carrier.Radius);
            if (!(quadratic > 0 && discriminant > 0 && double.IsFinite(discriminant))) return null;
            var root = Math.Sqrt(discriminant);
            var lo = (-linear - root) / quadratic;
            var hi = (-linear + root) / quadratic;
            var t = range.Evaluate(fraction);
            var expected = drillGuide.Evaluate(t).Y;
            var v = Math.Abs(bounds.V.Evaluate(lo) - expected) < Math.Abs(bounds.V.Evaluate(hi) - expected) ? lo : hi;
            if (!(v > 0 && v < 1)) return null;
            var point = start.Along(ruling, v);
            var uv = stockGuide.Evaluate(t);
            for (var step = 0; step < 3; ++step)
            {
                if (!stockBounds.Contains(uv)) return null;
                var (foot, du, dv) = stock.EvaluateWithDerivatives(uv.X, uv.Y);
                var residual = point.OffsetFrom(foot);
                var mix = du.Dot(dv);
                var det = du.LengthSquared * dv.LengthSquared - mix * mix;
                if (!(det > 0 && double.IsFinite(det))) return null;
                uv = new(uv.X + (residual.Dot(du) * dv.LengthSquared - residual.Dot(dv) * mix) / det,
                    uv.Y + (residual.Dot(dv) * du.LengthSquared - residual.Dot(du) * mix) / det);
            }
            if (!stockBounds.Contains(uv)) return null;
            return new(point, new(uv.X, uv.Y, 0), new(u, bounds.V.Evaluate(v), 0));
        }
    }
}
