namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TryIntersectAffineProjection(BSplineSurface a, BSplineSurface b, SplineChartMap mapA, SplineChartMap mapB,
            double roundoff, double scale)
        {
            if (!HasConstantWeights(a) || !HasConstantWeights(b))
                return false;
            var origin = a.Evaluate(0, 0);
            var east = a.Evaluate(1, 0).OffsetFrom(origin);
            var north = a.Evaluate(0, 1).OffsetFrom(origin);
            var direction = FindHeightDirection(a, b, roundoff);
            if (!direction.TryNormalizeDirection(out var normal))
                return false;
            var across = north.Cross(normal);
            var along = normal.Cross(east);
            var determinant = east.Dot(across);
            if (Math.Abs(determinant) <= AngularRoundoff * east.Length * north.Length)
                return false;
            across = across.Divide(determinant);
            along = along.Divide(determinant);
            var errorU = across.Length * roundoff;
            var errorV = along.Length * roundoff;

            var start = Project(b.Evaluate(0, 0));
            var end = Project(b.Evaluate(1, 1));
            var extent = new Vector2d(end.X - start.X, end.Y - start.Y);
            if (!(extent.X > errorU && extent.Y > errorV) || !Matches(a, default, new(1, 1)) || !Matches(b, start, extent))
                return false;

            // Both planar maps are affine and injective. The overlap of
            // their natural rectangles defines aligned tensor domains.
            if (!UnitSquare.TryIntersect(new(start, end), out var commonA))
                return true;
            if (!(commonA.Width > 0 && commonA.Height > 0))
                return false;
            var commonB = new Bounds2d(InSecond(commonA.Min), InSecond(commonA.Max));
            var alignedA = a.Extract(commonA).Reparameterize(UnitSquare);
            var alignedB = b.Extract(commonB).Reparameterize(UnitSquare);
            if (!TryBuildResidual(alignedA, alignedB, roundoff, scale, out var residual))
                return false;
            TraceClippedResidual(residual, mapA with { WorkingRange = commonA }, mapB with { WorkingRange = commonB }, scale);
            return true;

            Point2d Project(Point3d p)
            {
                var vector = p.OffsetFrom(origin);
                return new(vector.Dot(across), vector.Dot(along));
            }

            Point2d InSecond(Point2d p) =>
                UnitSquare.Clamp(new((p.X - start.X) / extent.X, (p.Y - start.Y) / extent.Y));

            bool Matches(BSplineSurface spline, Point2d offset, Vector2d width)
            {
                for (var i = 0; i < spline.ControlPointCountU; i++)
                for (var j = 0; j < spline.ControlPointCountV; j++)
                {
                    var q = Project(spline.ControlPoints[i * spline.ControlPointCountV + j]);
                    var u = Math.FusedMultiplyAdd(width.X, Greville(spline.KnotsU, i, spline.DegreeU), offset.X);
                    var v = Math.FusedMultiplyAdd(width.Y, Greville(spline.KnotsV, j, spline.DegreeV), offset.Y);
                    if (Math.Abs(q.X - u) > errorU || Math.Abs(q.Y - v) > errorV)
                        return false;
                }
                return true;
            }
        }

        private static bool HasConstantWeights(BSplineSurface surface)
        {
            var weights = surface.Weights;
            foreach (var weight in weights)
                if (weight != weights[0])
                    return false;
            return true;
        }

        private static Vector3d FindHeightDirection(BSplineSurface a, BSplineSurface b, double roundoff)
        {
            Vector3d direction = default;
            foreach (var surface in new[] { a, b })
            {
                var origin = surface.EvaluateWithDerivatives(.5, .5);
                Compare(0, 0);
                Compare(1, 0);
                Compare(0, 1);
                Compare(1, 1);

                void Compare(double u, double v)
                {
                    var local = surface.EvaluateWithDerivatives(u, v);
                    var first = local.DerivativeU.Subtract(origin.DerivativeU);
                    var second = local.DerivativeV.Subtract(origin.DerivativeV);
                    if (first.MaximumMagnitude > direction.MaximumMagnitude)
                        direction = first;
                    if (second.MaximumMagnitude > direction.MaximumMagnitude)
                        direction = second;
                }
            }
            if (direction.Length > roundoff)
                return direction;
            var frame = a.EvaluateWithDerivatives(.5, .5);
            return frame.DerivativeU.Cross(frame.DerivativeV);
        }
    }
}
