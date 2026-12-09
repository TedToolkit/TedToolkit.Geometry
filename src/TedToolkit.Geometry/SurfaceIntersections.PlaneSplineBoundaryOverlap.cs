// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the boundary witnesses in Plane::surface_overlap in solidcore/src/surface/plane/p1.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private const double PlaneSplineBoundaryResolution = 1e-12;

    /// <summary>Proves overlap between a plane rectangle and an exactly coplanar bilinear spline by their boundaries or an exact midpoint drop.</summary>
    /// <param name="first">The reference plane.</param>
    /// <param name="firstDomain">A bounded UV rectangle of positive area on the reference plane.</param>
    /// <param name="second">The convex positive-weight bilinear spline, tested over its full active domain.</param>
    /// <param name="distanceTolerance">The finite nonnegative model-space tolerance.</param>
    /// <param name="coincidence">The positive result with a distance diagnostic of −1 for boundary proof or the largest of the certified midpoint drop distances.</param>
    /// <returns>True when a transverse interior crossing, a compatible shared range, or strict containment with an exact midpoint drop is proved.</returns>
    /// <remarks>
    /// The proof needs exact plane-chart coordinates for the spline controls and a witness with finite margins.
    /// For reverse midpoint proof, an unweighted rectangular spline admits an exact inverse of the reference midpoint.
    /// The preceding plane drop also needs a certified distance, which can exceed the overlap tolerance.
    /// A false return leaves the overlap undecided.
    /// </remarks>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The reference rectangle or tolerance is invalid.</exception>
    public static bool TryProvePlaneSplinePatchOverlap(PlanarSurface3d first, Bounds2d firstDomain,
        BSplineSurface second, double distanceTolerance, out PlanePatchCoincidence coincidence)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        if (!firstDomain.IsBounded)
            throw new ArgumentOutOfRangeException(nameof(firstDomain));
        ValidatePlaneRectangle(firstDomain, nameof(firstDomain));
        coincidence = new(false, -1);
        var diagonal = double.Hypot(first.AxisU.Length * firstDomain.Width, first.AxisV.Length * firstDomain.Height);
        if (!(diagonal > 0 && double.IsFinite(diagonal)) || !(distanceTolerance / diagonal > 0) ||
            !HasExactPlanarBilinearPeer(second))
            return false;

        var secondDomain = second.ActiveSurfaceBounds;
        if (!secondDomain.IsBounded || !double.IsFinite(secondDomain.Width) || !double.IsFinite(secondDomain.Height))
            return false;
        var controls = second.ControlPoints;
        Span<Point2d> chart = stackalloc Point2d[4];
        try
        {
            for (var i = 0; i < chart.Length; i++)
            {
                chart[i] = first.GetParameters(controls[i]);
                if (!HasExactPlaneLift(first, chart[i], controls[i]))
                    return false;
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }

        if (ProvePlaneSplineBoundary(first, firstDomain, controls, second.Weights, secondDomain, chart, distanceTolerance))
        {
            coincidence = new(true, -1);
            return true;
        }
        if (!ProvePlaneSplineMidpoint(first, firstDomain, second, secondDomain, chart, distanceTolerance,
                distanceTolerance / diagonal * (180 / Math.PI), out var maxDistance))
            return false;
        coincidence = new(true, maxDistance);
        return true;
    }

    private static bool ProvePlaneSplineMidpoint(PlanarSurface3d first, Bounds2d firstDomain, BSplineSurface second,
        Bounds2d secondDomain, ReadOnlySpan<Point2d> chart, double distanceTolerance, double angularToleranceDegrees,
        out double maxDistance)
    {
        maxDistance = 0;
        if (!(angularToleranceDegrees > 0 && double.IsFinite(angularToleranceDegrees)) ||
            !HasStrictPlaneSplineContainment(firstDomain, chart))
            return false;
        var midpoint = secondDomain.Midpoint;
        if (!ExactVectorAlignment.HaveSameAffineParameter(midpoint.X, secondDomain.U.Min, secondDomain.U.Max, .5, 0, 1) ||
            !ExactVectorAlignment.HaveSameAffineParameter(midpoint.Y, secondDomain.V.Min, secondDomain.V.Max, .5, 0, 1))
            return false;

        try
        {
            var jet = second.EvaluateJet(midpoint.X, midpoint.Y);
            var point = jet.Position;
            if (!point.IsFinite)
                return false;
            var uv = first.GetParameters(point);
            if (!HasExactPlaneLift(first, uv, point) || !HasExactPlaneSplineMidpoint(second.ControlPoints, second.Weights, point))
                return false;

            if (IsStrictlyInsidePlaneSplineRectangle(firstDomain, uv))
                return HasPlaneSplineMidpointDerivatives(jet, first.Normal, angularToleranceDegrees);
            return ProveReversePlaneSplineMidpoint(first, firstDomain, second, secondDomain, chart, uv, distanceTolerance,
                angularToleranceDegrees, out maxDistance);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool ProveReversePlaneSplineMidpoint(PlanarSurface3d first, Bounds2d firstDomain, BSplineSurface second,
        Bounds2d secondDomain, ReadOnlySpan<Point2d> chart, Point2d projected, double distanceTolerance,
        double angularToleranceDegrees, out double maxDistance)
    {
        maxDistance = 0;
        if (!second.Weights.IsEmpty || chart[0].X != chart[1].X || chart[2].X != chart[3].X ||
            chart[0].Y != chart[2].Y || chart[1].Y != chart[3].Y ||
            !IsSignedCoordinateAxis(first.AxisU) || !IsSignedCoordinateAxis(first.AxisV) ||
            !HasNativeMidpoint(secondDomain, secondDomain.Midpoint))
            return false;

        var clamped = new Point2d(Math.Clamp(projected.X, firstDomain.U.Min, firstDomain.U.Max),
            Math.Clamp(projected.Y, firstDomain.V.Min, firstDomain.V.Max));
        var clippedU = projected.X != clamped.X;
        var clippedV = projected.Y != clamped.Y;
        if (clippedU == clippedV ||
            clippedU && !(projected.Y > firstDomain.V.Min && projected.Y < firstDomain.V.Max) ||
            clippedV && !(projected.X > firstDomain.U.Min && projected.X < firstDomain.U.Max))
            return false;

        // The native bare Plane fast Normalize drop admits a projection within its fixed drop padding,
        // then clamps it. The clamped result is retained even when its distance fails the overlap tolerance.
        const double barePlaneDropTolerance = 2e-5;
        var from = clippedU ? clamped.X : clamped.Y;
        var to = clippedU ? projected.X : projected.Y;
        var delta = to - from;
        var gap = Math.Abs(delta);
        if (!(gap > distanceTolerance && gap < barePlaneDropTolerance) ||
            !ExactVectorAlignment.HasExactOffset(from, to, delta) || Math.Sqrt(gap * gap) != gap ||
            !HasExactPlaneLift(first, clamped, first.Evaluate(clamped.X, clamped.Y)))
            return false;

        var midpoint = firstDomain.Midpoint;
        if (!HasNativeMidpoint(firstDomain, midpoint) ||
            !ExactVectorAlignment.HaveSameAffineParameter(midpoint.X, firstDomain.U.Min, firstDomain.U.Max, .5, 0, 1) ||
            !ExactVectorAlignment.HaveSameAffineParameter(midpoint.Y, firstDomain.V.Min, firstDomain.V.Max, .5, 0, 1) ||
            !TryReadExactPlaneSplineParameter(midpoint.X, chart[0].X, chart[2].X,
                secondDomain.U.Min, secondDomain.U.Max, out var u) ||
            !TryReadExactPlaneSplineParameter(midpoint.Y, chart[0].Y, chart[1].Y,
                secondDomain.V.Min, secondDomain.V.Max, out var v))
            return false;

        var point = first.Evaluate(midpoint.X, midpoint.Y);
        var jet = second.EvaluateJet(u, v);
        if (!HasExactPlaneLift(first, midpoint, point) || jet.Position != point ||
            !HasPlaneSplineMidpointDerivatives(jet, first.Normal, angularToleranceDegrees))
            return false;

        maxDistance = gap;
        return true;
    }

    private static bool IsSignedCoordinateAxis(Vector3d axis) =>
        Math.Abs(axis.X) == 1 && axis.Y == 0 && axis.Z == 0 ||
        axis.X == 0 && Math.Abs(axis.Y) == 1 && axis.Z == 0 ||
        axis.X == 0 && axis.Y == 0 && Math.Abs(axis.Z) == 1;

    private static bool HasNativeMidpoint(Bounds2d bounds, Point2d midpoint) =>
        (bounds.Min.X + bounds.Max.X) * .5 == midpoint.X && (bounds.Min.Y + bounds.Max.Y) * .5 == midpoint.Y;

    private static bool TryReadExactPlaneSplineParameter(double coordinate, double from, double to,
        double start, double end, out double parameter)
    {
        var fraction = (coordinate - from) / (to - from);
        parameter = Math.FusedMultiplyAdd(fraction, end - start, start);
        return parameter > start && parameter < end &&
            ExactVectorAlignment.HaveSameAffineParameter(parameter, start, end, coordinate, from, to);
    }

    private static bool HasPlaneSplineMidpointDerivatives(SurfaceDerivatives3d jet, Vector3d normal, double angularToleranceDegrees)
    {
        return InPlane(jet.DerivativeU) && InPlane(jet.DerivativeV) && InPlane(jet.DerivativeUU) &&
            InPlane(jet.DerivativeUV) && InPlane(jet.DerivativeVV);

        bool InPlane(Vector3d tangent) => Math.Abs(normal.Dot(tangent)) < angularToleranceDegrees;
    }

    private static bool HasStrictPlaneSplineContainment(Bounds2d bounds, ReadOnlySpan<Point2d> chart)
    {
        if (IsStrictlyInsidePlaneSplineRectangle(bounds, chart[0]) && IsStrictlyInsidePlaneSplineRectangle(bounds, chart[1]) &&
            IsStrictlyInsidePlaneSplineRectangle(bounds, chart[2]) && IsStrictlyInsidePlaneSplineRectangle(bounds, chart[3]))
            return true;

        // With a strictly convex boundary, the positive rational bilinear chart covers its quadrilateral.
        ReadOnlySpan<int> perimeter = [0, 2, 3, 1];
        var turn = Cross(chart[0], chart[2], chart[1]);
        if (!turn.IsFinite || turn.Low <= 0 && turn.High >= 0)
            return false;
        var sign = turn.Low > 0 ? 1 : -1;
        Span<Point2d> corners = [bounds.Min, new(bounds.Max.X, bounds.Min.Y), bounds.Max, new(bounds.Min.X, bounds.Max.Y)];
        for (var i = 0; i < perimeter.Length; i++)
            foreach (var corner in corners)
            {
                var side = Cross(chart[perimeter[i]], chart[perimeter[(i + 1) % 4]], corner) * sign;
                if (!(side.Low > 0 && side.IsFinite))
                    return false;
            }
        return true;

        static RoundedInterval Cross(Point2d a, Point2d b, Point2d point) =>
            ((RoundedInterval)b.X - a.X) * ((RoundedInterval)point.Y - a.Y) -
            ((RoundedInterval)b.Y - a.Y) * ((RoundedInterval)point.X - a.X);
    }

    private static bool IsStrictlyInsidePlaneSplineRectangle(Bounds2d bounds, Point2d point) =>
        ((RoundedInterval)point.X - bounds.Min.X).Low > PlaneSplineBoundaryResolution &&
        ((RoundedInterval)bounds.Max.X - point.X).Low > PlaneSplineBoundaryResolution &&
        ((RoundedInterval)point.Y - bounds.Min.Y).Low > PlaneSplineBoundaryResolution &&
        ((RoundedInterval)bounds.Max.Y - point.Y).Low > PlaneSplineBoundaryResolution;

    private static bool HasExactPlaneSplineMidpoint(ReadOnlySpan<Point3d> control, ReadOnlySpan<double> weights, Point3d point)
    {
        // At the active midpoint of a 2-by-2 bilinear chart, the four Bernstein factors cancel.
        return EqualCoordinate([control[0].X, control[1].X, control[2].X, control[3].X], weights, point.X) &&
            EqualCoordinate([control[0].Y, control[1].Y, control[2].Y, control[3].Y], weights, point.Y) &&
            EqualCoordinate([control[0].Z, control[1].Z, control[2].Z, control[3].Z], weights, point.Z);

        static bool EqualCoordinate(ReadOnlySpan<double> control, ReadOnlySpan<double> weights, double expected)
        {
            double[] sum = [0];
            for (var i = 0; i < control.Length; i++)
            {
                var weight = weights.IsEmpty ? 1 : weights[i];
                if (!FloatingPointExpansion.TryProduct(weight, control[i], out var product) ||
                    !FloatingPointExpansion.TryProduct(weight, expected, out var expectedProduct))
                    return false;
                sum = FloatingPointExpansion.Add(sum, FloatingPointExpansion.Subtract(product, expectedProduct));
            }
            return FloatingPointExpansion.IsZero(sum);
        }
    }

    private static bool ProvePlaneSplineBoundary(PlanarSurface3d first, Bounds2d firstDomain,
        ReadOnlySpan<Point3d> controls, ReadOnlySpan<double> weights, Bounds2d secondDomain, ReadOnlySpan<Point2d> chart,
        double tolerance)
    {
        // The order follows the native bottom, right, top, left boundary sequence.
        ReadOnlySpan<int> order = [0, 2, 3, 1];
        var minimumLength = Math.Max(tolerance, PlaneSplineBoundaryResolution);
        var uLength = new RoundedVector3d(first.AxisU).ScaledLength();
        var vLength = new RoundedVector3d(first.AxisV).ScaledLength();
        for (var faceSide = 0; faceSide < 4; faceSide++)
        {
            var alongU = (faceSide & 1) == 0;
            var lower = faceSide is 0 or 3;
            var normalRange = alongU ? firstDomain.V : firstDomain.U;
            var alongRange = alongU ? firstDomain.U : firstDomain.V;
            var axisLength = alongU ? uLength : vLength;
            if (!HasLength(alongRange.Min, alongRange.Max, axisLength, minimumLength))
                continue;
            var boundary = lower ? normalRange.Min : normalRange.Max;
            var inward = (alongU ? first.AxisV : first.AxisU).Scale(lower ? 1 : -1);
            for (var splineSide = 0; splineSide < 4; splineSide++)
            {
                var a = order[splineSide];
                var b = order[(splineSide + 1) % 4];
                var spatialLength = (new RoundedVector3d(controls[b]) - new RoundedVector3d(controls[a])).ScaledLength();
                if (!(spatialLength.Low > minimumLength && double.IsFinite(spatialLength.High)))
                    continue;
                var from = alongU ? chart[a].Y : chart[a].X;
                var to = alongU ? chart[b].Y : chart[b].X;
                var alongFrom = alongU ? chart[a].X : chart[a].Y;
                var alongTo = alongU ? chart[b].X : chart[b].Y;
                var oppositeA = order[(splineSide + 2) % 4];
                var oppositeB = order[(splineSide + 3) % 4];
                if (from == boundary && to == boundary &&
                    HasLength(Math.Max(alongRange.Min, Math.Min(alongFrom, alongTo)),
                        Math.Min(alongRange.Max, Math.Max(alongFrom, alongTo)), axisLength, minimumLength) &&
                    IsReferenceInterior(chart[oppositeA]) && IsReferenceInterior(chart[oppositeB]) &&
                    ProveCommonInwardDirection(inward, controls[a], controls[b], controls[oppositeA], controls[oppositeB]))
                    return true;

                if (!(from < boundary && to > boundary || from > boundary && to < boundary))
                    continue;
                var fraction = ((RoundedInterval)boundary - from) / ((RoundedInterval)to - from);
                var firstStation = (RoundedInterval)alongFrom + fraction * ((RoundedInterval)alongTo - alongFrom);
                if (!StrictInterior(firstStation, alongRange))
                    continue;

                // Undo the rational degree-one parameterization of the straight edge before testing its endpoints.
                var remainder = (RoundedInterval)1 - fraction;
                var startWeight = weights.IsEmpty ? 1 : weights[a];
                var endWeight = weights.IsEmpty ? 1 : weights[b];
                var numerator = fraction * startWeight;
                var denominator = numerator + remainder * endWeight;
                if (!(denominator.Low > 0 && double.IsFinite(denominator.High)))
                    continue;
                var parameterFraction = numerator / denominator;
                var secondRange = (splineSide & 1) == 0 ? secondDomain.U : secondDomain.V;
                // The top and left sides traverse their natural parameter in reverse.
                if (splineSide >= 2)
                    parameterFraction = (RoundedInterval)1 - parameterFraction;
                var secondStation = (RoundedInterval)secondRange.Min +
                    parameterFraction * ((RoundedInterval)secondRange.Max - secondRange.Min);
                if (StrictInterior(secondStation, secondRange))
                    return true;
            }

            bool IsReferenceInterior(Point2d point)
            {
                // A skew chart's other axis can point along the edge as well as into the face.
                var coordinate = alongU ? point.Y : point.X;
                return lower ? coordinate > boundary : coordinate < boundary;
            }
        }

        return false;

        static bool HasLength(double start, double end, RoundedInterval unitLength, double minimum) =>
            start < end && double.IsFinite(unitLength.High) &&
            (((RoundedInterval)end - start) * unitLength).Low > minimum;

        static bool StrictInterior(RoundedInterval station, ParameterInterval range) =>
            (station - range.Min).Low > PlaneSplineBoundaryResolution &&
            ((RoundedInterval)range.Max - station).Low > PlaneSplineBoundaryResolution;
    }

    private static bool ProveCommonInwardDirection(Vector3d firstInward, Point3d a, Point3d b, Point3d c, Point3d d)
    {
        var direction = new RoundedVector3d(firstInward);
        var fromA = new RoundedVector3d(a);
        var fromB = new RoundedVector3d(b);
        var toC = new RoundedVector3d(c);
        var toD = new RoundedVector3d(d);

        // The inward spline derivative is a positive multiple of the displacement to the opposite edge.
        // These four endpoint differences bound every such displacement for positive weights.
        return IsPositive(direction.Dot(toC - fromA)) && IsPositive(direction.Dot(toD - fromA)) &&
            IsPositive(direction.Dot(toC - fromB)) && IsPositive(direction.Dot(toD - fromB));

        static bool IsPositive(RoundedInterval value) => value.Low > 0 && double.IsFinite(value.High);
    }

    private static bool HasExactPlaneLift(PlanarSurface3d first, Point2d uv, Point3d point) =>
        HasExactPlaneCoordinate(first.Origin.X, first.AxisU.X, first.AxisV.X, uv, point.X) &&
        HasExactPlaneCoordinate(first.Origin.Y, first.AxisU.Y, first.AxisV.Y, uv, point.Y) &&
        HasExactPlaneCoordinate(first.Origin.Z, first.AxisU.Z, first.AxisV.Z, uv, point.Z);

    private static bool HasExactPlaneCoordinate(double origin, double axisU, double axisV, Point2d uv, double coordinate) =>
        FloatingPointExpansion.TryProduct(axisU, uv.X, out var u) &&
        FloatingPointExpansion.TryProduct(axisV, uv.Y, out var v) &&
        FloatingPointExpansion.IsZero(FloatingPointExpansion.Add(FloatingPointExpansion.Add(u, v),
            FloatingPointExpansion.Subtract([origin], [coordinate])));
}
