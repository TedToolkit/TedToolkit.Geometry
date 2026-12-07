using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private const int MaximumRedundancyCoordinates = 400;
    private const double DependenceTolerance = 1e-6;

    /// <summary>Finds other driving constraints that determine the selected constraint's rows at the supplied pose.</summary>
    /// <param name="request">The authored geometry, driving constraints, and their optional order.</param>
    /// <param name="constraint">The address of the constraint to explain.</param>
    /// <param name="cancellationToken">The token to observe while inspecting.</param>
    /// <returns>The contributing constraint addresses in authored order, or an empty array when no contributors are found.</returns>
    /// <remarks>
    /// This query considers the selected constraint after all other rows in its component. Its result describes local
    /// dependence. Use <see cref="GetConstraintResidual"/> to check whether the selected constraint holds at this pose.
    /// Components exceeding 400 free variables are skipped.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The request contains invalid geometry, constraints, or order.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static ImmutableArray<SketchConstraintRef2d> FindDeterminingConstraints(SketchSolveRequest2d request,
        SketchConstraintRef2d constraint, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!ContainsConstraint(request, constraint))
            return [];

        var inspection = new ConstraintInspection(constraint, MeasureResidual: false);
        SolveCore(request, nameof(SketchSolveRequest2d.PointConstraints), cancellationToken, inspection);
        return inspection.Determining;
    }

    /// <summary>Measures the selected constraint's largest absolute solver residual at the supplied pose.</summary>
    /// <param name="request">The authored geometry and driving constraints.</param>
    /// <param name="constraint">The address of the constraint to measure.</param>
    /// <param name="cancellationToken">The token to observe while inspecting.</param>
    /// <returns>The residual in the constraint's solver scale, or <see langword="null"/> for an unknown address.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The request contains invalid geometry, constraints, or order.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static double? GetConstraintResidual(SketchSolveRequest2d request, SketchConstraintRef2d constraint,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!ContainsConstraint(request, constraint))
            return null;

        var inspection = new ConstraintInspection(constraint, MeasureResidual: true);
        SolveCore(request, nameof(SketchSolveRequest2d.PointConstraints), cancellationToken, inspection);
        return inspection.Residual;
    }

    private enum ExactAxis
    {
        X,
        Y,
        Position,
        Radius,
    }

    private readonly record struct ExactRelation(ExactAxis Axis, int First, int Second, SketchConstraintRef2d Owner,
        double Value = 0, double Scale = 1);

    private readonly record struct LinearEquation(SolveCoordinate First, SolveCoordinate Second, double Value, double Scale)
    {
        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row)
        {
            if (jacobian is not null)
            {
                First.AddDerivative(jacobian, row, Scale);
                Second.AddDerivative(jacobian, row, -1);
            }

            return Scale * First.At(values) - Second.At(values) - Value;
        }
    }

    private sealed record ConstraintInspection(SketchConstraintRef2d Target, bool MeasureResidual)
    {
        public ImmutableArray<SketchConstraintRef2d> Determining { get; set; } = [];
        public double? Residual { get; set; }
    }

    private sealed record RedundancyPass(List<ExactRelation> ExactRelations, Dictionary<SketchConstraintRef2d, int>? Order,
        ConstraintInspection? Inspection)
    {
        public List<SketchConstraintRef2d> Constraints { get; } = [];

        public int Compare(SketchConstraintRef2d first, SketchConstraintRef2d second)
        {
            if (Order is not null)
                return Order[first].CompareTo(Order[second]);

            var family = first.Family.CompareTo(second.Family);
            return family == 0 ? first.Index.CompareTo(second.Index) : family;
        }

        public int CompareBlocks(ResidualBlock first, ResidualBlock second)
        {
            if (first.Owner is { } a)
                return second.Owner is { } b ? Compare(a, b) : 1;

            return second.Owner.HasValue ? -1 : first.FirstRow.CompareTo(second.FirstRow);
        }
    }

    private static long DrivingConstraintCount(SketchSolveRequest2d request) =>
        (long)request.PointConstraints.Length + request.SegmentConstraints.Length + request.SegmentRelations.Length +
        request.CircleConstraints.Length + request.ArcConstraints.Length + request.PointCurveConstraints.Length +
        request.CurvePairConstraints.Length + request.PatternPoints.Length + request.EllipseRadii.Length;

    private static bool ContainsConstraint(SketchSolveRequest2d request, SketchConstraintRef2d reference)
    {
        var count = reference.Family switch
        {
            SketchConstraintFamily2d.Point => request.PointConstraints.Length,
            SketchConstraintFamily2d.Segment => request.SegmentConstraints.Length,
            SketchConstraintFamily2d.SegmentRelation => request.SegmentRelations.Length,
            SketchConstraintFamily2d.Circle => request.CircleConstraints.Length,
            SketchConstraintFamily2d.Arc => request.ArcConstraints.Length,
            SketchConstraintFamily2d.PointCurve => request.PointCurveConstraints.Length,
            SketchConstraintFamily2d.CurvePair => request.CurvePairConstraints.Length,
            SketchConstraintFamily2d.PatternPoint => request.PatternPoints.Length,
            SketchConstraintFamily2d.EllipseRadius => request.EllipseRadii.Length,
            _ => 0,
        };
        return (uint)reference.Index < (uint)count;
    }

    internal static Dictionary<SketchConstraintRef2d, int>? ValidateConstraintOrder(SketchSolveRequest2d request,
        CancellationToken cancellationToken)
    {
        const string Parameter = nameof(SketchSolveRequest2d.ConstraintOrder);
        if (request.ConstraintOrder.IsEmpty)
            return null;

        if (request.ConstraintOrder.Length != DrivingConstraintCount(request))
            throw new ArgumentOutOfRangeException(Parameter, "The order must include each constraint exactly once.");

        var order = new Dictionary<SketchConstraintRef2d, int>(request.ConstraintOrder.Length);
        for (var index = 0; index < request.ConstraintOrder.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var reference = request.ConstraintOrder[index];
            if (!ContainsConstraint(request, reference) || !order.TryAdd(reference, index))
                throw new ArgumentOutOfRangeException(Parameter, "The order contains an unknown or repeated constraint address.");
        }

        return order;
    }

    private static ImmutableArray<SketchConstraintRef2d> AnalyzeConstraints(SketchSolveRequest2d request,
        ImmutableArray<SketchPoint2d> points, ImmutableArray<SketchCircle2d> circles, ImmutableArray<SketchArc2d> arcs,
        ImmutableArray<SketchEllipse2d> ellipses,
        List<DistanceRelation>? distances, List<(SegmentConstraint2d Constraint, int Index)>? segmentAngles,
        bool[]? fixedCenters, bool[]? fixedArcPoints, bool[]? fixedEllipsePoints, bool[]? fixedSplinePoints, bool[]? fixedFitPoints,
        List<ExactRelation> exactRelations,
        Dictionary<SketchConstraintRef2d, int>? constraintOrder, CancellationToken cancellationToken,
        ConstraintInspection? inspection = null, OffsetHolds? offsetHolds = null)
    {
        if (DrivingConstraintCount(request) == 0)
            return [];

        // Keep the authored variables separate for ordered analysis. The main solve has already
        // eliminated exact equalities and typed radii, which would hide their place in the basis.
        var x = new CoordinateGroups(points.Length);
        var y = new CoordinateGroups(points.Length);
        JoinFitSplineClosures(request.FitSplines, x, y);
        for (var index = 0; index < points.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = points[index];
            var isFixed = point.IsFixed || fixedCenters?[index] == true || fixedArcPoints?[index] == true ||
                fixedEllipsePoints?[index] == true || fixedSplinePoints?[index] == true || fixedFitPoints?[index] == true ||
                offsetHolds?.Points[index] == true;
            x.Include(index, point.Position.X, isFixed);
            y.Include(index, point.Position.Y, isFixed);
        }

        var radii = new CoordinateGroups(circles.Length);
        for (var index = 0; index < circles.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            radii.Include(index, circles[index].Radius, circles[index].IsFixed || offsetHolds?.Radii[index] == true);
        }

        var ellipseRadii = new CoordinateGroups(ellipses.Length);
        for (var index = 0; index < ellipses.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            ellipseRadii.Include(index, ellipses[index].MinorRadius, ellipses[index].IsFixed);
        }

        var pass = new RedundancyPass(exactRelations, constraintOrder, inspection);
        SolveNonlinear(request, distances, arcs, segmentAngles, x, y, circles, radii, ellipses, ellipseRadii, new SolveDiagnostics(),
            cancellationToken, out _, out _, out _, out _, pass, derivedArcs: offsetHolds?.Arcs);
        pass.Constraints.Sort(pass.Compare);
        return pass.Constraints.ToImmutableArray();
    }

    // Ordered, reorthogonalized Gram-Schmidt as in SolidCraft's sketch/redundancy.rs.
    private sealed class OrderedRowBasis(int width, bool trackOwners = false)
    {
        private readonly List<double[]> _directions = [];
        private readonly double[] _work = new double[width];
        private readonly List<BasisTerm>? _terms = trackOwners ? [] : null;

        public bool Add(double[,] row, SketchConstraintRef2d? owner = null)
        {
            if (_directions.Count == width)
                return false;

            var norm = ReadRow(row);
            if (!(norm > 0) || !double.IsFinite(norm))
                return false;

            var columnInBasis = _terms is null ? null : ProjectRow(_directions.Count + 1);
            var remaining = RemoveDirections();
            if (!(remaining > DependenceTolerance * norm) || !double.IsFinite(remaining))
                return false;

            var unit = new double[width];
            for (var column = 0; column < width; column++)
                unit[column] = _work[column] / remaining;

            _directions.Add(unit);
            if (columnInBasis is not null)
            {
                columnInBasis[^1] = remaining;
                _terms!.Add(new(owner, columnInBasis));
            }

            return true;
        }

        public bool TryExplain(double[,] row, HashSet<SketchConstraintRef2d> contributors)
        {
            var norm = ReadRow(row);
            if (!double.IsFinite(norm))
                return false;
            if (norm == 0)
                return true;

            var coefficients = ProjectRow(_directions.Count);
            if (!(RemoveDirections() <= DependenceTolerance * norm))
                return false;

            // Back-substitute R a = Qᵀ row. R contains the original admitted rows expressed
            // in the orthonormal basis, avoiding a second solve on squared condition numbers.
            var largest = 0d;
            var terms = _terms!;
            for (var index = coefficients.Length - 1; index >= 0; index--)
            {
                var column = terms[index].Column;
                var coefficient = coefficients[index] / column[index];
                if (!double.IsFinite(coefficient))
                    return false;

                coefficients[index] = coefficient;
                largest = Math.Max(largest, Math.Abs(coefficient));
                for (var rowIndex = 0; rowIndex < index; rowIndex++)
                    coefficients[rowIndex] -= column[rowIndex] * coefficient;
            }

            for (var index = 0; index < coefficients.Length; index++)
                if (Math.Abs(coefficients[index]) > DependenceTolerance * largest && terms[index].Owner is { } owner)
                    contributors.Add(owner);

            return true;
        }

        private double ReadRow(double[,] row)
        {
            for (var column = 0; column < width; column++)
                _work[column] = row[0, column];

            return Math.Sqrt(Dot(_work, _work));
        }

        private double[] ProjectRow(int length)
        {
            var projection = new double[length];
            for (var index = 0; index < _directions.Count; index++)
                projection[index] = Dot(_directions[index], _work);

            return projection;
        }

        private double RemoveDirections()
        {
            for (var repeat = 0; repeat < 2; repeat++)
            {
                foreach (var direction in _directions)
                {
                    var scale = Dot(direction, _work);
                    for (var column = 0; column < width; column++)
                        _work[column] -= scale * direction[column];
                }
            }

            return Math.Sqrt(Dot(_work, _work));
        }

        private static double Dot(double[] first, double[] second)
        {
            var product = 0d;
            for (var index = 0; index < first.Length; index++)
                product += first[index] * second[index];

            return product;
        }

        private readonly record struct BasisTerm(SketchConstraintRef2d? Owner, double[] Column);
    }
}
