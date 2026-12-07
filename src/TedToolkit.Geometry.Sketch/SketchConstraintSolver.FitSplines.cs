namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static bool[]? ValidateFitSplines(SketchSolveRequest2d request, CancellationToken cancellationToken)
    {
        var pointCount = request.Points.Length;
        bool[]? fixedPoints = null;
        foreach (var spline in request.FitSplines)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (spline.Points.IsDefaultOrEmpty || spline.Points.Length > MaximumControlPoints ||
                spline.Points.Length < (spline.IsPeriodic ? 4 : 2))
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.FitSplines),
                    "A fit spline needs a supported number of interpolation points.");
            foreach (var point in spline.Points)
                CheckPoint(point, spline.IsFixed);

            if (!spline.TangentHandles.IsDefaultOrEmpty)
            {
                if (spline.TangentHandles.Length != spline.Points.Length - (spline.IsPeriodic ? 1 : 0))
                    throw new ArgumentException("Supply one tangent handle per distinct fit site.", nameof(SketchSolveRequest2d.FitSplines));
                var seen = spline.Points.ToHashSet();
                foreach (var handle in spline.TangentHandles)
                {
                    if (!seen.Add(handle))
                        throw new ArgumentException("Tangent handles must have distinct point indices outside the fit sites.",
                            nameof(SketchSolveRequest2d.FitSplines));
                    CheckPoint(handle, spline.IsFixed);
                }
            }

            try
            {
                _ = SketchFitSplineGeometry.Build(spline, request.Points);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException)
            {
                throw new ArgumentException("The fit sites and tangent handles cannot form the requested spline.",
                    nameof(SketchSolveRequest2d.FitSplines), error);
            }
        }

        return fixedPoints;

        void CheckPoint(int point, bool fixedSpline)
        {
            if ((uint)point >= (uint)pointCount)
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.FitSplines),
                    "A fit spline refers to an unknown point.");
            if (fixedSpline)
                (fixedPoints ??= new bool[pointCount])[point] = true;
        }
    }

    private static void JoinFitSplineClosures(ReadOnlySpan<SketchFitSpline2d> splines, CoordinateGroups x, CoordinateGroups y)
    {
        foreach (var spline in splines)
            if (spline.IsPeriodic)
            {
                x.Join(spline.Points[0], spline.Points[^1]);
                y.Join(spline.Points[0], spline.Points[^1]);
            }
    }

    private static bool FitSplinesRemainValid(ReadOnlySpan<SketchFitSpline2d> splines, ReadOnlySpan<SketchPoint2d> points,
        CancellationToken cancellationToken)
    {
        foreach (var spline in splines)
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                _ = SketchFitSplineGeometry.Build(spline, points);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException)
            {
                return false;
            }
        }

        return true;
    }

    private static SketchFitSplineGeometry.FitCurve BuildBoundFitSpline(BoundPoint[] sites, BoundPoint[] handles,
        bool periodic, double[] values, Point2d origin)
    {
        Span<Point2d> fitPoints = stackalloc Point2d[sites.Length];
        Span<Point2d> handlePoints = stackalloc Point2d[handles.Length];
        for (var index = 0; index < sites.Length; index++)
            fitPoints[index] = sites[index].At(values);
        for (var index = 0; index < handles.Length; index++)
            handlePoints[index] = handles[index].At(values);
        return SketchFitSplineGeometry.Build(fitPoints, handlePoints, periodic, origin);
    }

    private sealed class FitSplinePointEquation(BoundPoint point, BoundPoint[] sites, BoundPoint[] handles, bool periodic,
        bool along, double fraction, CancellationToken cancellationToken) : IFreeformPointEquation
    {
        private readonly SolveCoordinate[] _movable = sites.Concat(handles).SelectMany(p => new[] { p.X, p.Y })
            .Where(coordinate => coordinate.Column >= 0).DistinctBy(coordinate => coordinate.Column).ToArray();
        private SketchFitSplineGeometry.FitCurve? _fixedCurve;
        private Point3d? _fixedFraction;

        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row, bool secondRow)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var origin = sites[0].At(values);
            var location = point.At(values).OffsetFrom(origin);
            if (!double.IsFinite(location.Length))
                return double.PositiveInfinity;

            var fit = _fixedCurve ?? TryBuild(values, origin);
            if (fit is null)
                return double.PositiveInfinity;
            if (_movable.Length == 0)
                _fixedCurve = fit;

            try
            {
                Vector2d direction;
                (int Index, double Share) anchor = default;
                Point3d witness;
                double residual;
                if (along)
                {
                    direction = secondRow ? new(0, 1) : new(1, 0);
                    witness = _fixedFraction ?? fit.AtFraction(fraction, cancellationToken);
                    if (_movable.Length == 0)
                        _fixedFraction = witness;
                    residual = location.Dot(direction) - new Vector2d(witness.X, witness.Y).Dot(direction);
                }
                else
                {
                    if (!TryMeasureSplineGap(fit.Curve, location, out residual, out var parameter, out var side, out direction))
                        return residual;
                    anchor = fit.Locate(parameter, side);
                    witness = fit.Curve.Evaluate(parameter, side);
                }

                if (jacobian is not null)
                {
                    point.AddDerivative(jacobian, row, direction);
                    if (_movable.Length != 0)
                        AddShapeDerivative(values, origin, fit, anchor, witness, direction, jacobian, row);
                }

                return residual;
            }
            catch (ArithmeticException)
            {
                return double.PositiveInfinity;
            }
        }

        private SketchFitSplineGeometry.FitCurve? TryBuild(double[] values, Point2d origin)
        {
            try
            {
                return BuildBoundFitSpline(sites, handles, periodic, values, origin);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException)
            {
                return null;
            }
        }

        private void AddShapeDerivative(double[] values, Point2d origin, SketchFitSplineGeometry.FitCurve fit,
            (int Index, double Share) anchor, Point3d witness, Vector2d direction, ComponentJacobian jacobian, int row)
        {
            var scale = 1e-3;
            foreach (var control in fit.Curve.ControlPoints)
                scale = Math.Max(scale, Math.Max(Math.Abs(control.X), Math.Abs(control.Y)));

            foreach (var coordinate in _movable)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var center = coordinate.At(values);
                var step = Math.Max(6e-6 * scale, 8 * (Math.BitIncrement(center) - center));
                var plus = Sample(step, out var high);
                var minus = Sample(-step, out var low);
                if (plus is null && minus is null)
                    continue;

                // Differentiate the fitted shape at the contact within its span. Along-length
                // relations also move the parameter, so they remeasure the whole fitted curve.
                var first = minus ?? witness;
                var second = plus ?? witness;
                var difference = new Vector2d(second.X - first.X, second.Y - first.Y);
                var width = (plus.HasValue ? high : center) - (minus.HasValue ? low : center);
                if (width > 0)
                    coordinate.AddDerivative(jacobian, row, -difference.Dot(direction) / width);

                Point3d? Sample(double increment, out double value)
                {
                    var saved = values[coordinate.Column];
                    try
                    {
                        coordinate.Offset(values, increment);
                        value = coordinate.At(values);
                        var trial = TryBuild(values, origin);
                        return trial is null ? null : along ? trial.AtFraction(fraction, cancellationToken) :
                            trial.AtSpan(anchor.Index, anchor.Share);
                    }
                    finally
                    {
                        values[coordinate.Column] = saved;
                    }
                }
            }
        }
    }
}
