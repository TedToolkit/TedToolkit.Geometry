namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private readonly record struct CurvePairDistanceSolution(CurvePairWitness Start, CurvePairWitness End, double SignedDistance,
        bool HasIndependentParameters)
    {
        public double Distance => Math.Abs(SignedDistance);
        public bool IsRange => Start.FirstParameter != End.FirstParameter || Start.SecondParameter != End.SecondParameter;
    }

    private static (BSplineCurve First, BSplineCurve Second, double Scale) ProjectCurvePair(
        BSplineCurve first, BSplineCurve second, Point3d origin, PointQueryMetric metric, ProjectionCoordinates? axes = null)
        => NormalizeCurvePair(first, second, origin, metric, axes ?? ProjectionCoordinates.Create(metric.Normal));

    private static (BSplineCurve First, BSplineCurve Second, double Scale) NormalizeCurvePair(
        BSplineCurve first, BSplineCurve second, Point3d origin, PointQueryMetric metric, ProjectionCoordinates? frame)
    {
        var scale = 0d;
        var a = CenterControls(first);
        var b = CenterControls(second);
        scale = scale > 0 ? scale : 1;
        return (Normalize(first, a), Normalize(second, b), scale);

        Point3d[] CenterControls(BSplineCurve source)
        {
            var result = new Point3d[source.ControlPoints.Length];
            for (var i = 0; i < result.Length; i++)
            {
                var displacement = metric.Between(source.ControlPoints[i], origin);
                var coordinates = frame?.ToPlane(displacement) ?? displacement;
                if (!coordinates.IsFinite)
                    throw new ArithmeticException("The curve-pair control coordinates exceed the finite range.");
                result[i] = coordinates.AsPoint();
                scale = Math.Max(scale, coordinates.MaximumMagnitude);
            }
            return result;
        }

        BSplineCurve Normalize(BSplineCurve source, Point3d[] controls)
        {
            for (var i = 0; i < controls.Length; i++)
                controls[i] = controls[i].OffsetFrom(default).Divide(scale).AsPoint();
            return FromControlNet(source.Degree, controls, source.Knots, source.Weights);
        }
    }

    private readonly record struct ProjectionCoordinates(Vector3d X, Vector3d Y)
    {
        public static ProjectionCoordinates Create(Vector3d normal)
        {
            var basis = Math.Abs(normal.X) < .8 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
            var x = basis.Cross(normal);
            x = x.Divide(x.Length);
            return new(x, normal.Cross(x));
        }

        public Vector3d ToPlane(Vector3d displacement) => new(displacement.Dot(X), displacement.Dot(Y), 0);
    }

    private static CurvePairWitness ReadCurvePairWitness(BSplineCurve first, BSplineCurve second, IntersectionSpan a,
        IntersectionSpan b, double u, double v)
    {
        var t = a.Domain.Evaluate(u);
        var s = b.Domain.Evaluate(v);
        var sideA = a.Side(u);
        var sideB = b.Side(v);
        return new(t, s, sideA, sideB, first.Evaluate(t, sideA), second.Evaluate(s, sideB));
    }

    private static IntersectionSpan[] GetProjectedPairSpans(BSplineCurve curve, ParameterInterval domain, bool partitionLinearTurns = false)
    {
        if (domain.Length != 0)
            return curve.CreateIntersectionTree(domain, partitionLinearTurns: partitionLinearTurns)
                .EnumerateLeaves().Select(leaf => leaf.Data!).ToArray();
        var parameter = domain.Min;
        if (parameter == curve.DomainStart)
            return [CreatePoint(SplineKnotSide.Right)];
        if (parameter == curve.DomainEnd)
            return [CreatePoint(SplineKnotSide.Left)];
        return [CreatePoint(SplineKnotSide.Left), CreatePoint(SplineKnotSide.Right)];

        IntersectionSpan CreatePoint(SplineKnotSide side)
        {
            var point = curve.Evaluate(parameter, side);
            var piece = new BSplineCurve(1, [point, point], [0, 0, 1, 1]);
            return new(curve, piece, domain, domain, side);
        }
    }

    private static SpatialTree<IntersectionSpan> CreateBoundedPairTree(BSplineCurve curve, ParameterInterval domain)
    {
        if (domain.Length > 0)
            return curve.CreateIntersectionTree(domain, partitionLinearTurns: true);
        var nodes = GetProjectedPairSpans(curve, domain)
            .Select(span => new SpatialTreeNode<IntersectionSpan>(span.Hull.Bounds, span)).ToArray();
        return SpatialTree<IntersectionSpan>.FromHierarchy(nodes.Length == 1 ? nodes[0] : SpatialTreeNode<IntersectionSpan>.Join(nodes[0], nodes[1]));
    }

    private static bool TryReadProjectedLinearOverlap(IntersectionSpan a, IntersectionSpan b, double limit, double roundoff,
        out SplineCurveOverlap overlap)
    {
        overlap = default;
        var x = a.Hull;
        var y = b.Hull;
        if (!x.IsLinear || !y.IsLinear || x.Unit.Cross(y.Unit).Length > roundoff)
            return false;
        var start = y.Start.OffsetFrom(x.Start);
        var end = y.End.OffsetFrom(x.Start);
        if (Math.Abs(x.Project(start) - x.Project(end)) <= roundoff)
            return false;
        var gap = Math.Max(start.Cross(x.Unit).Length, end.Cross(x.Unit).Length);
        if (gap > limit)
            return false;
        return TryReadLinearOverlap(a, b, gap, roundoff, out overlap);
    }

    internal static SortedSet<double> CoordinateStationaryParameters(BSplineCurve curve, Vector3d axis)
    {
        var points = curve.ControlPoints;
        var weights = ScaleDirectedWeights(curve.Weights, points.Length);
        var coefficients = new double[points.Length];
        for (var i = 0; i < points.Length; i++)
            coefficients[i] = points[i].OffsetFrom(points[0]).Dot(axis) * weights[i];
        return DirectedStationaryParameters(0, 1, coefficients, weights, curve.Weights.IsEmpty);
    }

    private static bool TryReadCircularSpan(IntersectionHull hull, double roundoff, out Point3d center, out double radius) =>
        TryReadCircularSpan(hull, roundoff, out center, out radius, out _);

    private static bool TryReadCoaxialSpans(IntersectionHull first, IntersectionHull second, double roundoff,
        out Point3d centerA, out double radiusA, out Point3d centerB, out double radiusB)
    {
        var circularA = TryReadCircularSpan(first, roundoff, out centerA, out radiusA, out var axisA);
        var circularB = TryReadCircularSpan(second, roundoff, out centerB, out radiusB, out var axisB);
        return circularA && circularB && axisA.Cross(axisB).Length <= roundoff &&
            centerA.OffsetFrom(centerB).Cross(axisA).Length <= roundoff * Math.Max(radiusA, radiusB);
    }

    private static bool TryReadCircularSpan(IntersectionHull hull, double roundoff, out Point3d center, out double radius,
        out Vector3d normal)
    {
        center = default;
        radius = 0;
        normal = default;
        if (hull.Curve.Weights.IsEmpty ||
            !Circle3d.TryGetCircumcenter(hull.Start, hull.Curve.Evaluate(.5), hull.End, out center, out normal))
            return false;
        radius = hull.Start.OffsetFrom(center).Length;
        if (!(radius > roundoff && double.IsFinite(radius)))
            return false;
        foreach (var point in hull.Curve.ControlPoints)
        {
            var radial = point.OffsetFrom(center);
            if (Math.Abs(radial.Dot(normal)) > roundoff * radial.Length)
                return false;
        }
        return BuildPointQueryPolynomial(hull.Curve.ControlPoints, hull.Curve.Weights, new(center)).IsFlat;
    }
}
