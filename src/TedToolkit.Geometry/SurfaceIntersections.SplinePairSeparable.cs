using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TryIntersectSeparableProjection(BSplineSurface a, BSplineSurface b, SplineChartMap mapA,
            Bounds2d domainB, Vector2d warpB, double roundoff, double scale)
        {
            if (HasDiscontinuity(a.KnotsU, a.DegreeU) || HasDiscontinuity(a.KnotsV, a.DegreeV) ||
                HasDiscontinuity(b.KnotsU, b.DegreeU) || HasDiscontinuity(b.KnotsV, b.DegreeV))
                return false;

            var origin = a.Evaluate(0, 0);
            var east = a.Evaluate(1, 0).OffsetFrom(origin);
            var north = a.Evaluate(0, 1).OffsetFrom(origin);
            foreach (var direction in ProjectionDirections(a, b, roundoff))
            {
                if (!direction.TryNormalizeDirection(out var normal))
                    continue;
                var determinant = east.Dot(north.Cross(normal));
                if (Math.Abs(determinant) <= AngularRoundoff * east.Length * north.Length)
                    continue;
                var frame = new ProjectionFrame(origin, north.Cross(normal).Divide(determinant),
                    normal.Cross(east).Divide(determinant), normal.Divide(scale));
                if (!TryProjectAxes(a, frame, roundoff, scale, out var axesA))
                    continue;

                BSplineSurface? graphA = null;
                foreach (var (candidate, mapB) in OrientSplineCharts(b, domainB, warpB))
                {
                    if (!TryProjectAxes(candidate, frame, roundoff, scale, out var axesB))
                        continue;
                    var clipA = axesA.Project(mapA.ToUnit(firstDomain));
                    var clipB = axesB.Project(mapB.ToUnit(secondDomain));
                    if (!clipA.TryIntersect(clipB, out var clipped))
                    {
                        if (Separated(clipA.U, clipB.U, roundoff * frame.X.Length) ||
                            Separated(clipA.V, clipB.V, roundoff * frame.Y.Length))
                            return true;
                        continue;
                    }

                    if (!axesA.Range.TryIntersect(axesB.Range, out var natural) || natural.Width == 0 || natural.Height == 0)
                        continue;
                    graphA ??= RecoverHeightGraph(a, axesA, frame, roundoff / scale);
                    if (graphA is null)
                        break;
                    var graphB = RecoverHeightGraph(candidate, axesB, frame, roundoff / scale);
                    if (graphB is null)
                        continue;

                    var alignedA = graphA.Extract(axesA.Normalize(natural)).Reparameterize(UnitSquare);
                    var alignedB = graphB.Extract(axesB.Normalize(natural)).Reparameterize(UnitSquare);
                    if (!TryBuildResidual(alignedA, alignedB, roundoff / scale, 1, out var residual))
                        continue;
                    var common = new Bounds2d(Normalize(clipped.Min, natural), Normalize(clipped.Max, natural));
                    var cuts = axesA.KnotPlanes(natural).Concat(axesB.KnotPlanes(natural)).Distinct().ToArray();
                    TraceResidual(residual, common,
                        p => mapA.ToInput(axesA.Invert(Physical(p))),
                        p => mapB.ToInput(axesB.Invert(Physical(p))), scale, cuts);
                    return true;

                    Point2d Physical(Point2d p) => new(natural.U.Evaluate(p.X), natural.V.Evaluate(p.Y));
                }
            }
            return false;

            static bool Separated(ParameterInterval a, ParameterInterval b, double roundoff) =>
                Math.Max(a.Min - b.Max, b.Min - a.Max) > 2 * roundoff;
        }

        private static IEnumerable<Vector3d> ProjectionDirections(BSplineSurface a, BSplineSurface b, double roundoff)
        {
            foreach (var surface in new[] { a, b })
            {
                var mix = StrongestMixedOffset(surface);
                if (mix.Length > roundoff)
                    yield return mix;
                var start = surface.EvaluateWithDerivatives(0, 0);
                var east = surface.EvaluateWithDerivatives(1, 0).DerivativeU.Cross(start.DerivativeU);
                var north = surface.EvaluateWithDerivatives(0, 1).DerivativeV.Cross(start.DerivativeV);
                yield return east.Cross(north);
            }
            yield return FindHeightDirection(a, b, roundoff);
        }

        private static Vector3d StrongestMixedOffset(BSplineSurface surface)
        {
            Vector3d direction = default;
            var controls = surface.ControlPoints;
            var stride = surface.ControlPointCountV;
            for (var i = 0; i < surface.ControlPointCountU - 1; i++)
            for (var j = 0; j < stride - 1; j++)
            {
                var index = i * stride + j;
                var mix = controls[index + 1 + stride].OffsetFrom(controls[index + stride])
                    .Subtract(controls[index + 1].OffsetFrom(controls[index]));
                if (mix.MaximumMagnitude > direction.MaximumMagnitude)
                    direction = mix;
            }
            return direction;
        }

        private static bool TryProjectAxes(BSplineSurface surface, ProjectionFrame frame, double roundoff, double scale,
            out ProjectedAxes axes)
        {
            axes = default;
            var controls = surface.ControlPoints;
            var stride = surface.ControlPointCountV;
            var xs = new Point3d[surface.ControlPointCountU];
            var ys = new Point3d[stride];
            var errorX = roundoff * frame.X.Length;
            var errorY = roundoff * frame.Y.Length;
            for (var i = 0; i < xs.Length; i++)
                xs[i] = new(controls[i * stride].OffsetFrom(frame.Origin).Dot(frame.X), 0, 0);
            for (var j = 0; j < ys.Length; j++)
                ys[j] = new(controls[j].OffsetFrom(frame.Origin).Dot(frame.Y), 0, 0);
            if (!Increasing(xs, 4 * errorX) || !Increasing(ys, 4 * errorY))
                return false;

            for (var i = 0; i < xs.Length; i++)
            for (var j = 0; j < ys.Length; j++)
            {
                var point = controls[i * stride + j];
                if ((frame.Project(point, frame.X) - xs[i].X).Magnitude > errorX / 2 ||
                    (frame.Project(point, frame.Y) - ys[j].X).Magnitude > errorY / 2)
                    return false;
            }

            if (!TryFactorWeights(surface, Math.Min(AngularRoundoff, roundoff / (16 * scale)), out var weightsU, out var weightsV))
                return false;
            // For a positive weighted B-spline, strictly increasing Cartesian
            // controls give a strictly increasing coordinate.
            axes = new(new(surface.DegreeU, xs, surface.KnotsU, weightsU), new(surface.DegreeV, ys, surface.KnotsV, weightsV),
                new(xs[0].X, ys[0].X, xs[^1].X, ys[^1].X));
            return true;

            static bool Increasing(Point3d[] points, double minimumStep)
            {
                for (var i = 1; i < points.Length; i++)
                    if (!(points[i].X - points[i - 1].X > minimumStep))
                        return false;
                return true;
            }
        }

        private static bool TryFactorWeights(BSplineSurface surface, double error, out double[] u, out double[] v)
        {
            u = [];
            v = [];
            if (HasConstantWeights(surface))
                return true;

            var weights = surface.Weights;
            var pivot = 0;
            for (var i = 1; i < weights.Length; i++)
                if (weights[i] > weights[pivot])
                    pivot = i;

            var stride = surface.ControlPointCountV;
            var reference = weights[pivot];
            u = new double[surface.ControlPointCountU];
            v = new double[stride];
            for (var i = 0; i < u.Length; i++)
                u[i] = weights[i * stride + pivot % stride] / reference;
            for (var j = 0; j < stride; j++)
                v[j] = weights[(pivot / stride) * stride + j] / reference;
            for (var i = 0; i < u.Length; i++)
            for (var j = 0; j < stride; j++)
            {
                var product = (Interval)u[i] * v[j];
                var actual = (Interval)weights[i * stride + j] / reference;
                if (!(product.Low > 0 && ((actual - product) / product).Magnitude <= error))
                    return false;
            }
            return true;
        }

        private static BSplineSurface? RecoverHeightGraph(BSplineSurface source, ProjectedAxes axes, ProjectionFrame frame,
            double roundoff)
        {
            // Small collocation systems propose a height polynomial in physical coordinates.
            // The composed Bernstein net below verifies it on every original knot cell.
            var samplesU = HeightSamples(axes.U, axes.Range.U, Math.Min(4, source.DegreeU));
            var samplesV = HeightSamples(axes.V, axes.Range.V, Math.Min(4, source.DegreeV));
            var patches = HeightPatches(source, axes, frame);
            for (var order = 0; order < samplesU.Length + samplesV.Length - 1; order++)
            for (var i = Math.Max(0, order - samplesV.Length + 1); i <= Math.Min(order, samplesU.Length - 1); i++)
            {
                var u = samplesU[i];
                var v = samplesV[order - i];
                var height = new DenseMatrix(u.Sites.Length, v.Sites.Length);
                for (var k = 0; k < u.Sites.Length; k++)
                for (var l = 0; l < v.Sites.Length; l++)
                    height[k, l] = source.Evaluate(u.Sites[k], v.Sites[l]).OffsetFrom(frame.Origin).Dot(frame.Height);
                var coefficients = u.Inverse.Multiply(height).Multiply(v.Inverse.Transpose());
                if (patches.All(patch => patch.Certifies(coefficients, roundoff)))
                    return HeightGraph(coefficients);
            }
            return null;
        }

        private static (double[] Sites, DenseMatrix Inverse)[] HeightSamples(BSplineCurve axis, ParameterInterval range, int maxDegree)
        {
            var samples = new (double[] Sites, DenseMatrix Inverse)[maxDegree];
            for (var degree = 1; degree <= maxDegree; degree++)
            {
                var sites = new double[degree + 1];
                var matrix = new DenseMatrix(sites.Length, sites.Length);
                for (var i = 0; i <= degree; i++)
                {
                    var t = i == 0 ? 0 : i == degree ? 1 : (1 - Math.Cos(Math.PI * i / degree)) / 2;
                    sites[i] = InvertAxis(axis, range.Evaluate(t));
                    matrix[i, 0] = 1;
                    for (var j = 1; j <= degree; j++)
                    for (var k = j; k >= 0; k--)
                        matrix[i, k] = (k == 0 ? 0 : matrix[i, k - 1] * t) + matrix[i, k] * (1 - t);
                }
                if (!matrix.TryInvert(out var inverse))
                    throw new ArithmeticException("The projected Bernstein collocation matrix is singular.");
                samples[degree - 1] = (sites, inverse);
            }
            return samples;
        }

        private static BSplineSurface HeightGraph(DenseMatrix coefficients)
        {
            var du = coefficients.RowCount - 1;
            var dv = coefficients.ColumnCount - 1;
            var controls = new Point3d[(du + 1) * (dv + 1)];
            for (var i = 0; i <= du; i++)
            for (var j = 0; j <= dv; j++)
                controls[i * (dv + 1) + j] = new(i / (double)du, j / (double)dv, coefficients[i, j]);
            return new(du, dv, controls, ClampedKnots([0, 1], du), ClampedKnots([0, 1], dv));
        }

        private static ProjectedHeightPatch[] HeightPatches(BSplineSurface source, ProjectedAxes axes, ProjectionFrame frame)
        {
            var patches = new List<ProjectedHeightPatch>();
            foreach (var u in SplitAtKnots(source.KnotsU, UnitSquare.U))
            foreach (var v in SplitAtKnots(source.KnotsV, UnitSquare.V))
            {
                var x = ReadAxis(axes.U.Extract(u), axes.Range.U);
                var y = ReadAxis(axes.V.Extract(v), axes.Range.V);
                var patch = source.Extract(new(u, v));
                var weights = patch.Weights;
                var scale = weights.IsEmpty ? 1 : weights.ToArray().Max();
                var heights = new Interval[x.Weight.Length][];
                var heightBound = 0d;
                var weightError = 0d;
                for (var i = 0; i < x.Weight.Length; i++)
                {
                    heights[i] = new Interval[y.Weight.Length];
                    for (var j = 0; j < y.Weight.Length; j++)
                    {
                        var index = i * y.Weight.Length + j;
                        var value = frame.Project(patch.ControlPoints[index], frame.Height);
                        var actual = weights.IsEmpty ? (Interval)1 : (Interval)weights[index] / scale;
                        var product = x.Weight[i] * y.Weight[j];
                        heights[i][j] = value * actual;
                        heightBound = Math.Max(heightBound, value.Magnitude);
                        weightError = Math.Max(weightError, ((actual - product) / product).Magnitude);
                    }
                }
                patches.Add(new(x, y, heights, ((Interval)heightBound * weightError).Magnitude));
            }
            return patches.ToArray();

            static AxisBernstein ReadAxis(BSplineCurve axis, ParameterInterval range)
            {
                var numerator = new Interval[axis.ControlPoints.Length];
                var weights = new Interval[numerator.Length];
                var scale = axis.Weights.IsEmpty ? 1 : axis.Weights.ToArray().Max();
                var width = (Interval)range.Max - range.Min;
                for (var i = 0; i < numerator.Length; i++)
                {
                    weights[i] = axis.Weights.IsEmpty ? (Interval)1 : (Interval)axis.Weights[i] / scale;
                    numerator[i] = ((Interval)axis.ControlPoints[i].X - range.Min) / width * weights[i];
                }
                return new(numerator, weights);
            }
        }

        private readonly record struct AxisBernstein(Interval[] Numerator, Interval[] Weight)
        {
            internal Interval[][] Compose(int degree)
            {
                var complement = new Interval[Weight.Length];
                for (var i = 0; i < complement.Length; i++)
                    complement[i] = Weight[i] - Numerator[i];
                return RoundedBernstein.ComposeBasis(Numerator, complement, degree);
            }

            internal Interval[] WeightPower(int degree)
            {
                Interval[] power = [1];
                for (var i = 0; i < degree; i++)
                    power = RoundedBernstein.Product(power, Weight);
                return power;
            }
        }

        private sealed record ProjectedHeightPatch(AxisBernstein X, AxisBernstein Y, Interval[][] Height, double WeightError)
        {
            internal bool Certifies(DenseMatrix candidate, double roundoff)
            {
                // Clear the two projected denominators. The weight mismatch
                // bound also accounts for the original net's weight rounding.
                var weightX = X.WeightPower(candidate.RowCount - 2);
                var weightY = Y.WeightPower(candidate.ColumnCount - 2);
                var floor = (Interval)weightX.Min(w => w.Low) * weightY.Min(w => w.Low) *
                    X.Weight.Min(w => w.Low) * Y.Weight.Min(w => w.Low);
                var allowed = ((Interval)roundoff - WeightError) * floor;
                if (!(floor.Low > 0 && allowed.Low > 0))
                    return false;

                var px = X.Compose(candidate.RowCount - 1);
                var py = Y.Compose(candidate.ColumnCount - 1);
                var columns = py[0].Length;
                var rows = px[0].Length;
                var elevated = Array.ConvertAll(Height, row => RoundedBernstein.Product(row, weightY));
                var column = new Interval[X.Weight.Length];
                var partial = new Interval[candidate.RowCount, columns];
                for (var i = 0; i < candidate.RowCount; i++)
                for (var j = 0; j < candidate.ColumnCount; j++)
                for (var k = 0; k < columns; k++)
                    partial[i, k] += candidate[i, j] * py[j][k];
                for (var j = 0; j < columns; j++)
                {
                    for (var i = 0; i < column.Length; i++)
                        column[i] = elevated[i][j];
                    var target = RoundedBernstein.Product(column, weightX);
                    for (var i = 0; i < rows; i++)
                    {
                        Interval value = 0;
                        for (var k = 0; k < candidate.RowCount; k++)
                            value += px[k][i] * partial[k, j];
                        if (!((value - target[i]).Magnitude <= allowed.Low))
                            return false;
                    }
                }
                return true;
            }
        }

        private readonly record struct ProjectionFrame(Point3d Origin, Vector3d X, Vector3d Y, Vector3d Height)
        {
            internal Interval Project(Point3d p, Vector3d direction) =>
                ((Interval)p.X - Origin.X) * direction.X + ((Interval)p.Y - Origin.Y) * direction.Y +
                ((Interval)p.Z - Origin.Z) * direction.Z;
        }

        private readonly record struct ProjectedAxes(BSplineCurve U, BSplineCurve V, Bounds2d Range)
        {
            internal Bounds2d Project(Bounds2d uv) => new(Project(uv.Min), Project(uv.Max));
            private Point2d Project(Point2d uv) => new(U.Evaluate(uv.X).X, V.Evaluate(uv.Y).X);
            internal Point2d Invert(Point2d p) => new(InvertAxis(U, p.X), InvertAxis(V, p.Y));
            internal Bounds2d Normalize(Bounds2d p) => new(SplinePairSection.Normalize(p.Min, Range), SplinePairSection.Normalize(p.Max, Range));

            internal IEnumerable<Plane3d> KnotPlanes(Bounds2d natural)
            {
                foreach (var knot in U.Knots.ToArray().Distinct())
                {
                    var x = U.Evaluate(knot).X;
                    if (x > natural.Min.X && x < natural.Max.X)
                        yield return new(new((x - natural.Min.X) / natural.Width, 0, 0), new(1, 0, 0));
                }
                foreach (var knot in V.Knots.ToArray().Distinct())
                {
                    var y = V.Evaluate(knot).X;
                    if (y > natural.Min.Y && y < natural.Max.Y)
                        yield return new(new(0, (y - natural.Min.Y) / natural.Height, 0), new(0, 1, 0));
                }
            }
        }

        private static Point2d Normalize(Point2d p, Bounds2d range) =>
            UnitSquare.Clamp(new((p.X - range.Min.X) / range.Width, (p.Y - range.Min.Y) / range.Height));

        private static double InvertAxis(BSplineCurve axis, double value)
        {
            if (value <= axis.ControlPoints[0].X)
                return 0;
            if (value >= axis.ControlPoints[^1].X)
                return 1;
            var low = 0d;
            var high = 1d;
            while (high - low > 4 * (double.BitIncrement(1) - 1))
            {
                var mid = low + (high - low) / 2;
                var projected = axis.Evaluate(mid).X;
                if (projected == value)
                    return mid;
                if (projected < value)
                    low = mid;
                else
                    high = mid;
            }
            return low + (high - low) / 2;
        }
    }
}
