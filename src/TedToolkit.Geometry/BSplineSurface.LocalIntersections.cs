// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts local curve and line intersection in surface/surface/{p4,p6,p7,p8}.rs.

namespace TedToolkit.Geometry;

/// <summary>A contact found by a local line and spline surface solve.</summary>
/// <param name="LineParameter">The parameter in the supplied line's original parameterization.</param>
/// <param name="SurfaceParameters">The U and V parameters of the surface contact.</param>
/// <param name="Point">The evaluated surface position.</param>
/// <param name="Normal">The oriented surface normal. The tangent plane solve ordinarily returns the raw cross product.</param>
/// <param name="Deviation">The distance between the line and the surface at the reported parameters.</param>
public readonly record struct LocalLineSurfaceContact(double LineParameter, Point2d SurfaceParameters,
    Point3d Point, Vector3d Normal, double Deviation);

public sealed partial class BSplineSurface
{
    /// <summary>Finds a line contact near a surface UV guess by iterating tangent plane intersections.</summary>
    /// <param name="line">The line with a finite origin and a finite direction of length at least 1e-12.</param>
    /// <param name="lineInterval">The finite parameter span for the projected seed and the fallback solve.</param>
    /// <param name="surfaceGuess">The finite UV seed, clamped to the active search rectangle.</param>
    /// <param name="distanceTolerance">The finite nonnegative model-space acceptance tolerance for the fallback.</param>
    /// <param name="accuracyTolerance">The finite nonnegative model-space convergence tolerance for tangent plane steps.</param>
    /// <param name="surfaceDomain">The positive-area UV rectangle, or null to use the full active domain.</param>
    /// <returns>The locally found contact, or null when the initial guess does not lead to a solution.</returns>
    /// <remarks>A converged tangent plane solve can report a line parameter beyond the seed span.
    /// A bounded ray or segment caller can test the reported parameter against its own limits.</remarks>
    /// <exception cref="ArgumentException">The line or UV seed is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance or search range is invalid.</exception>
    /// <exception cref="ArithmeticException">The required geometry exceeds the available precision or has no defined normal.</exception>
    public LocalLineSurfaceContact? FindLineContactNear(Line3d line, ParameterInterval lineInterval, Point2d surfaceGuess,
        double distanceTolerance = 1e-6, double accuracyTolerance = 1e-9, Bounds2d? surfaceDomain = null)
    {
        if (!line.Origin.IsFinite || !line.Direction.TryGetLengthAndDirection(out var speed, out var direction) ||
            !(speed >= Line3d.EffectiveZero && double.IsFinite(speed)))
            throw new ArgumentException("A finite line origin and representable nonzero direction are required.", nameof(line));
        if (!(accuracyTolerance >= 0 && double.IsFinite(accuracyTolerance)))
            throw new ArgumentOutOfRangeException(nameof(accuracyTolerance));
        var bounds = ValidateLocalContactDomain(surfaceGuess, surfaceDomain);
        ValidateLocalDistanceTolerance(distanceTolerance);
        var interval = ResolveIntersectionCurveDomain(line, distanceTolerance, lineInterval);

        var initialUv = ClampUv(surfaceGuess, bounds);
        var uv = initialUv;
        var (point, du, dv) = EvaluateWithDerivatives(uv.X, uv.Y);
        var unitLine = new Line3d(line.Origin, direction);
        var parameter = interval.Clamp(direction.Dot(point.OffsetFrom(line.Origin)) / speed);
        var initialParameter = parameter;
        var lastDistance = double.PositiveInfinity;
        var boundaryHits = 0;
        var uvTolerance = SurfaceEffectiveZero * (1 + 2 * bounds.MaximumMagnitude);
        for (var iteration = 0; iteration < 50; iteration++)
        {
            var distance = point.OffsetFrom(line.Evaluate(parameter)).Length;
            if (distance < accuracyTolerance)
            {
                var normal = du.Cross(dv);
                if (!normal.IsFinite)
                    throw new ArithmeticException("The line contact normal exceeds double precision.");
                if (normal.Length < SurfaceEffectiveZero)
                    normal = ReadContactNormal(uv);
                return new(parameter, uv, point, normal, distance);
            }
            if (iteration > 4 && distance >= lastDistance ||
                !unitLine.TryIntersectPlane(point, du, dv, out var station, out var shift))
                break;
            lastDistance = distance;
            parameter = station / speed;
            var next = new Point2d(uv.X + shift.X, uv.Y + shift.Y);
            if (bounds.Contains(next, uvTolerance))
                boundaryHits = 0;
            else if (++boundaryHits == 3)
                return null;
            uv = ClampUv(next, bounds);
            (point, du, dv) = EvaluateWithDerivatives(uv.X, uv.Y);
        }

        var contact = FindLocalCurveContact(line, interval, bounds, uv, interval.Clamp(parameter), distanceTolerance) ??
            FindLocalCurveContact(line, interval, bounds, initialUv, initialParameter, distanceTolerance);
        return contact is { } hit
            ? new(hit.CurveParameter, hit.SurfaceParameters, hit.SurfacePoint, ReadContactNormal(hit.SurfaceParameters), hit.Distance)
            : null;
    }

    /// <summary>Finds a curve and surface contact in the neighborhood of the supplied parameters.</summary>
    /// <param name="curve">The curve to intersect.</param>
    /// <param name="curveGuess">The finite seed on the curve, clamped to the search interval.</param>
    /// <param name="surfaceGuess">The finite UV seed, clamped to the search rectangle.</param>
    /// <param name="distanceTolerance">The finite nonnegative model-space acceptance tolerance.</param>
    /// <param name="curveDomain">The finite curve interval, or null to use the curve's finite natural interval.</param>
    /// <param name="surfaceDomain">The positive-area UV rectangle, or null to use the full active domain.</param>
    /// <returns>A nearby contact strictly within the distance tolerance, or null.</returns>
    /// <remarks>The Newton solve starts from one seed without searching the entire domain. Near tangency
    /// it also seeks a common normal that improves the gap. The search stays within the parameter intervals.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">A seed is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A range or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The required geometry exceeds the available precision.</exception>
    public CurveSurfacePointIntersection? FindCurveContactNear(ICurve3d curve, double curveGuess, Point2d surfaceGuess,
        double distanceTolerance = 1e-6, ParameterInterval? curveDomain = null, Bounds2d? surfaceDomain = null)
    {
        if (!double.IsFinite(curveGuess))
            throw new ArgumentException("A finite curve seed is required.", nameof(curveGuess));
        ValidateLocalDistanceTolerance(distanceTolerance);
        var interval = ResolveIntersectionCurveDomain(curve, distanceTolerance, curveDomain);
        var bounds = ValidateLocalContactDomain(surfaceGuess, surfaceDomain);
        return FindLocalCurveContact(curve, interval, bounds, ClampUv(surfaceGuess, bounds), interval.Clamp(curveGuess),
            distanceTolerance);
    }

    private CurveSurfacePointIntersection? FindLocalCurveContact(ICurve3d curve, ParameterInterval interval, Bounds2d bounds,
        Point2d surfaceGuess, double curveGuess, double tolerance)
    {
        if (tolerance == 0)
            return null;
        var domain = new ParameterDomain([interval, bounds.U, bounds.V]);
        var equations = new LocalCurveContactEquations(this, curve, interval, bounds);
        Span<double> seed = [curveGuess, surfaceGuess.X, surfaceGuess.Y];
        Span<double> answer = stackalloc double[3];
        var solved = new LocalSolverNd(equations.EvaluateIntersection, domain, LocalCurveContactEquations.IntersectionOptions)
            .Solve(seed, tolerance * 4, answer);
        var best = equations.ReadContact(solved.HasSolution ? answer : seed);
        if (best.Tangent.TryNormalizeDirection(out var direction) &&
            TryEvaluateNormal(best.Contact.SurfaceParameters.X, best.Contact.SurfaceParameters.Y, out var normal,
                SplineKnotSide.Left, SplineKnotSide.Left) && Math.Abs(direction.Dot(normal)) < Math.Sin(Math.PI / 36))
        {
            seed[0] = best.Contact.CurveParameter;
            seed[1] = best.Contact.SurfaceParameters.X;
            seed[2] = best.Contact.SurfaceParameters.Y;
            solved = new LocalSolverNd(equations.EvaluateCommonNormal, domain, LocalCurveContactEquations.CommonNormalOptions)
                .Solve(seed, 1e-6, answer);
            if (solved.HasSolution)
            {
                var candidate = equations.ReadContact(answer);
                var scaledZero = SurfaceEffectiveZero * (1 + best.Contact.SurfacePoint.MaximumMagnitude);
                if (candidate.Contact.Distance < best.Contact.Distance || candidate.Contact.Distance < scaledZero)
                    best = candidate;
            }
        }
        if (!(best.Contact.Distance < tolerance))
            return null;

        var uv = best.Contact.SurfaceParameters;
        var singularity = ClassifySingularity(uv.X, uv.Y, tolerance);
        if (singularity == SurfaceSingularDirections.None)
            return best.Contact;
        var u = (singularity & SurfaceSingularDirections.U) == 0 ? uv.X : SingularEnd(bounds.U, ActiveSurfaceBounds.U, uv.X);
        var v = (singularity & SurfaceSingularDirections.V) == 0 ? uv.Y : SingularEnd(bounds.V, ActiveSurfaceBounds.V, uv.Y);
        var adjusted = equations.ReadContact([best.Contact.CurveParameter, u, v]).Contact;
        return adjusted.Distance < tolerance ? adjusted : best.Contact;
    }

    private Bounds2d ValidateLocalContactDomain(Point2d guess, Bounds2d? domain)
    {
        if (!double.IsFinite(guess.X) || !double.IsFinite(guess.Y))
            throw new ArgumentException("A finite UV seed is required.", nameof(guess));
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        if (!(bounds.Width > 0 && bounds.Height > 0 && double.IsFinite(bounds.Width) && double.IsFinite(bounds.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        return bounds;
    }

    private static void ValidateLocalDistanceTolerance(double distanceTolerance)
    {
        if (!(distanceTolerance >= 0 && double.IsFinite(4 * distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
    }

    private Vector3d ReadContactNormal(Point2d uv) =>
        TryEvaluateNormal(uv.X, uv.Y, out var normal, SplineKnotSide.Left, SplineKnotSide.Left)
            ? normal : throw new ArithmeticException("The line contact has no defined surface normal.");

    private static double SingularEnd(ParameterInterval interval, ParameterInterval natural, double value)
    {
        var sharesStart = new ParameterInterval(interval.Min).HasSameBounds(natural.Min, natural.Min);
        var sharesEnd = new ParameterInterval(interval.Max).HasSameBounds(natural.Max, natural.Max);
        var useStart = sharesStart == sharesEnd ? value < interval.Midpoint : sharesStart;
        return useStart ? interval.Min : interval.Max;
    }

    private sealed class LocalCurveContactEquations(BSplineSurface surface, ICurve3d curve, ParameterInterval interval, Bounds2d bounds)
    {
        private const SplineKnotSide Left = SplineKnotSide.Left;
        private int _evaluations;
        private double _lastGap;
        private bool _refineTangency;

        internal static readonly LocalSystemOptions IntersectionOptions = new()
        {
            MaximumIterations = 20,
            BoundaryPolicy = LocalSystemBoundaryPolicy.TotalHits,
            MaximumTotalBoundaryHits = 6,
            StepCuttingEnabled = true,
        };

        internal static readonly LocalSystemOptions CommonNormalOptions = new()
        {
            BoundaryPolicy = LocalSystemBoundaryPolicy.TotalHits,
            MaximumTotalBoundaryHits = 5,
        };

        internal (CurveSurfacePointIntersection Contact, Vector3d Tangent) ReadContact(ReadOnlySpan<double> values)
        {
            var t = interval.Clamp(values[0]);
            var uv = ClampUv(new(values[1], values[2]), bounds);
            var side = CurveSide(t);
            var jet = curve.EvaluateJet(t, side);
            var point = surface.EvaluateCore(uv.X, uv.Y, includeDerivatives: false, Left, Left).Point;
            return (new(t, side, uv, jet.Position, point, Left, Left), jet.FirstDerivative);
        }

        internal bool EvaluateIntersection(ReadOnlySpan<double> values, Span<double> residual, DenseMatrix? jacobian,
            ParameterDomain? _, out LocalSystemEvaluation evaluation)
        {
            evaluation = default;
            var t = values[0];
            var uv = new Point2d(values[1], values[2]);
            var crv = curve.EvaluateJet(t, CurveSide(t));
            var (point, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y, Left, Left);
            var dt = crv.FirstDerivative;
            if (!HasContactTangent(dt) || !HasContactTangent(du) || !HasContactTangent(dv))
                return false;
            var gap = point.OffsetFrom(crv.Position);
            var lengthSquared = gap.LengthSquared;
            _evaluations++;
            if ((_refineTangency || _evaluations > 10 && lengthSquared > _lastGap) &&
                surface.TryEvaluateNormal(uv.X, uv.Y, out var normal, Left, Left) &&
                dt.TryNormalizeDirection(out var direction) && Math.Abs(direction.Dot(normal)) < Math.Sin(Math.PI / 360))
            {
                _refineTangency = true;
                return NormalEquations(values, residual, jacobian, unitTangents: false);
            }
            if (_evaluations > 9)
                _lastGap = lengthSquared;
            residual[0] = gap.X;
            residual[1] = gap.Y;
            residual[2] = gap.Z;
            if (jacobian is not null)
            {
                WriteRow(jacobian, 0, -dt.X, du.X, dv.X);
                WriteRow(jacobian, 1, -dt.Y, du.Y, dv.Y);
                WriteRow(jacobian, 2, -dt.Z, du.Z, dv.Z);
            }
            return gap.IsFinite;
        }

        internal bool EvaluateCommonNormal(ReadOnlySpan<double> values, Span<double> residual, DenseMatrix? jacobian,
            ParameterDomain? _, out LocalSystemEvaluation evaluation)
        {
            evaluation = default;
            return NormalEquations(values, residual, jacobian, unitTangents: true);
        }

        private bool NormalEquations(ReadOnlySpan<double> values, Span<double> residual, DenseMatrix? jacobian, bool unitTangents)
        {
            var t = values[0];
            var u = values[1];
            var v = values[2];
            var crv = curve.EvaluateJet(t, CurveSide(t));
            Span<Vector3d> partials = stackalloc Vector3d[5];
            var point = surface.EvaluateDerivatives(u, v, 2, partials, Left, Left);
            var gap = point.OffsetFrom(crv.Position);
            if (gap.LengthSquared < 1000 * SurfaceEffectiveZero * (1 + point.MaximumMagnitude))
            {
                if (!surface.TryEvaluateNormal(u, v, out var normal, Left, Left))
                    return false;
                gap = normal.Dot(gap) >= 0 ? gap.Add(normal) : gap.Subtract(normal);
            }
            if (!unitTangents)
                _lastGap = gap.LengthSquared;

            Span<Vector3d> tangents = [crv.FirstDerivative, partials[2], partials[0]];
            Span<Vector3d> derivatives = [crv.SecondDerivative, default, default,
                default, partials[4], partials[3], default, partials[3], partials[1]];
            for (var row = 0; row < 3; row++)
            {
                var tangent = tangents[row];
                if (!tangent.TryGetLengthAndDirection(out var length, out var unit) || !(length >= SurfaceEffectiveZero))
                    return false;
                var axis = unitTangents ? unit : tangent;
                residual[row] = axis.Dot(gap);
                if (jacobian is null)
                    continue;
                for (var column = 0; column < 3; column++)
                {
                    var derivative = derivatives[3 * row + column];
                    if (unitTangents)
                        derivative = derivative.Subtract(unit.Scale(derivative.Dot(unit))).Divide(length);
                    var gapDerivative = column == 0 ? tangents[0].Scale(-1) : tangents[column];
                    jacobian[row, column] = derivative.Dot(gap) + axis.Dot(gapDerivative);
                }
            }
            return gap.IsFinite;
        }

        private SplineKnotSide CurveSide(double t) => t == curve.DomainEnd ? Left : SplineKnotSide.Right;
        private static bool HasContactTangent(Vector3d tangent) => tangent.Length >= SurfaceEffectiveZero;

        private static void WriteRow(DenseMatrix matrix, int row, double first, double second, double third)
        {
            matrix[row, 0] = first;
            matrix[row, 1] = second;
            matrix[row, 2] = third;
        }
    }
}
