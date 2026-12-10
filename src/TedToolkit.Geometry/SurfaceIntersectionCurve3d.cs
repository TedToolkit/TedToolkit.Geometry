// Adapts the leader-plane Newton iteration and geometric jet in SolidCore's eval/curve.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents a point on an intersection curve and its parameters on both support surfaces.</summary>
public readonly record struct SurfaceIntersectionSample(Point3d Point, Point2d FirstParameters, Point2d SecondParameters);

/// <summary>Represents the differential geometry of an intersection curve at a regular point.</summary>
public readonly record struct SurfaceIntersectionGeometry(Point3d Point, Vector3d UnitTangent, Vector3d CurvatureVector);

/// <summary>Represents a surface intersection sampled in the normal planes of a guiding curve.</summary>
/// <remarks>Each evaluation starts from the leader at the supplied parameter. Multiple intersection branches may exist.</remarks>
public sealed class SurfaceIntersectionCurve3d : ICurve3d
{
    private const int MaximumIterations = 64;
    private const double RecordNormalLimit = 1e-9;
    private readonly SurfaceProjector _firstProjector;
    private readonly SurfaceProjector _secondProjector;

    /// <summary>Creates a guided surface intersection with two immutable support surfaces.</summary>
    /// <param name="firstSurface">The first support surface.</param>
    /// <param name="secondSurface">The second support surface.</param>
    /// <param name="leader">A line segment, polyline, or spline used to seed the normal-plane sections.</param>
    /// <param name="tolerance">The finite nonnegative distance allowed from either support surface. Zero accepts Newton convergence.</param>
    /// <exception cref="ArgumentNullException">A surface or leader is null.</exception>
    /// <exception cref="ArgumentException">The leader is invalid or a support would exceed the supported geometry nesting depth.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A surface has no supported projector.</exception>
    public SurfaceIntersectionCurve3d(ISurface3d firstSurface, ISurface3d secondSurface, ICurve3d leader, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(firstSurface);
        ArgumentNullException.ThrowIfNull(secondSurface);
        ArgumentNullException.ThrowIfNull(leader);
        GeometryDepth = Math.Max(GeometryNesting.Include(firstSurface, nameof(firstSurface)),
            GeometryNesting.Include(secondSurface, nameof(secondSurface)));
        if (leader is not (LineSegment3d or Polyline3d or BSplineCurve or HomogeneousBSplineCurve) ||
            leader is LineSegment3d segment && (!segment.Start.IsFinite || !segment.End.IsFinite))
            throw new ArgumentException("The intersection leader must be a finite segment, polyline, or spline.", nameof(leader));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        FirstSurface = firstSurface;
        SecondSurface = secondSurface;
        Leader = leader;
        Tolerance = tolerance;
        _firstProjector = new(firstSurface);
        _secondProjector = new(secondSurface);
    }

    /// <summary>Gets the first support surface.</summary>
    public ISurface3d FirstSurface { get; }

    internal int GeometryDepth { get; }

    /// <summary>Gets the second support surface.</summary>
    public ISurface3d SecondSurface { get; }

    /// <summary>Gets the guiding curve whose parameter and tangent define the intersection section.</summary>
    public ICurve3d Leader { get; }

    /// <summary>Gets the acceptance distance to both support surfaces, or zero for convergence-only evaluation.</summary>
    public double Tolerance { get; }

    /// <inheritdoc/>
    public double DomainStart => Leader.DomainStart;

    /// <inheritdoc/>
    public double DomainEnd => Leader.DomainEnd;

    /// <summary>Finds an intersection of the two surfaces in the leader's normal plane.</summary>
    /// <param name="parameter">A finite parameter in the leader's domain.</param>
    /// <param name="sample">The witness on success, or the default value on failure.</param>
    /// <param name="side">The side of an interior leader joint.</param>
    /// <returns>Whether the solver found a finite, transverse intersection within the tolerance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    public bool TryEvaluate(double parameter, out SurfaceIntersectionSample sample, SplineKnotSide side = SplineKnotSide.Right)
    {
        sample = default;
        if (!TrySolve(parameter, side, out var contact))
            return false;
        sample = new(contact.Point, contact.First.Parameters, contact.Second.Parameters);
        return true;
    }

    /// <summary>Evaluates the unit tangent along the leader and the intrinsic curvature vector.</summary>
    /// <param name="parameter">A finite parameter in the leader's domain.</param>
    /// <param name="geometry">The differential geometry on success, or the default value on failure.</param>
    /// <param name="side">The side of an interior leader joint.</param>
    /// <returns>Whether both surfaces and the leader define finite differential geometry.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    public bool TryEvaluateGeometry(double parameter, out SurfaceIntersectionGeometry geometry, SplineKnotSide side = SplineKnotSide.Right)
    {
        geometry = default;
        return TrySolve(parameter, side, out var contact) && TryGeometry(contact, out geometry);
    }

    /// <inheritdoc/>
    /// <exception cref="ArithmeticException">A transverse intersection could not be found within tolerance.</exception>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        TryEvaluate(parameter, out var sample, side) ? sample.Point :
            throw new ArithmeticException("The leader's section has no resolved surface intersection.");

    /// <inheritdoc/>
    /// <remarks>Derivatives follow the leader parameter. The third derivative is unavailable.</remarks>
    /// <exception cref="ArithmeticException">The intersection or its parametric derivatives could not be resolved.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        if (!TrySolve(parameter, side, out var contact, includeLeaderJet: true) || !TryGeometry(contact, out var geometry) ||
            contact.Leader.ThirdDerivative is not { } leaderThird)
            throw new ArithmeticException("The intersection differential could not be resolved.");

        // Differentiate (point - leader) · leader' = 0. Each surface restricts the
        // velocity to their common tangent and fixes the normal part of acceleration.
        var tangent = geometry.UnitTangent;
        var l1 = contact.Leader.FirstDerivative;
        var l2 = contact.Leader.SecondDerivative;
        var offset = contact.Point.OffsetFrom(contact.Leader.Position);
        var along = tangent.Dot(l1);
        var speed = (l1.LengthSquared - offset.Dot(l2)) / along;
        var first = tangent.Scale(speed);
        var bend = geometry.CurvatureVector.Scale(speed * speed);
        var alongAcceleration = (3 * l1.Dot(l2) - 2 * first.Dot(l2) - offset.Dot(leaderThird) - bend.Dot(l1)) / along;
        var second = bend.Add(tangent.Scale(alongAcceleration));
        if (!first.IsFinite || !second.IsFinite)
            throw new ArithmeticException("The intersection derivatives exceed the finite coordinate range.");
        return new(contact.Point, first, second);
    }

    internal bool TryEvaluateRecordDerivative(double parameter, out (Point3d Point, Vector3d Derivative) sample)
    {
        sample = default;
        var leader = CurveParameterEvaluation.ReadFirst(Leader, parameter);
        if (!TrySolve(leader, out var contact, recordEvaluation: true))
            return false;
        var second = default(Vector3d);
        if (Leader is BSplineCurve or HomogeneousBSplineCurve)
        {
            if (!CurveParameterEvaluation.TryReadSecond(Leader, parameter, out var jet))
                return false;
            second = jet.SecondDerivative;
        }
        var along = contact.First.Normal.Cross(contact.Second.Normal);
        var first = leader.FirstDerivative;
        var denominator = first.Dot(along);
        if (Math.Abs(denominator) <= 1e-12 * first.Length * along.Length)
            return false;
        var offset = contact.Point.OffsetFrom(leader.Position);
        var derivative = along.Scale((first.LengthSquared - second.Dot(offset)) / denominator);
        if (!derivative.IsFinite)
            return false;
        sample = (contact.Point, derivative);
        return true;
    }

    internal bool TryEvaluateRecordGeometry(double parameter, out SurfaceIntersectionGeometry geometry)
    {
        geometry = default;
        var leader = CurveParameterEvaluation.ReadFirst(Leader, parameter);
        return TrySolve(leader, out var contact, recordEvaluation: true) && TryGeometry(contact, out geometry);
    }

    private bool TrySolve(double parameter, SplineKnotSide side, out Contact contact, bool includeLeaderJet = false)
    {
        if (!(DomainStart <= parameter && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Right or SplineKnotSide.Left))
            throw new ArgumentOutOfRangeException(nameof(side));

        CurveDerivatives3d leader;
        try
        {
            leader = ReadLeader(parameter, side, includeLeaderJet);
        }
        catch (ArithmeticException)
        {
            contact = default;
            return false;
        }
        return TrySolve(leader, out contact, recordEvaluation: false);
    }

    private bool TrySolve(CurveDerivatives3d leader, out Contact contact, bool recordEvaluation)
    {
        contact = default;
        if (!leader.Position.IsFinite || !leader.FirstDerivative.TryNormalizeDirection(out var along))
            return false;
        try
        {
            var point = leader.Position;
            Point2d? firstHint = null, secondHint = null;
            for (var iteration = 0; iteration < MaximumIterations; iteration++)
            {
                if (!TryFoot(FirstSurface, _firstProjector, point, firstHint, double.PositiveInfinity, recordEvaluation, out var first) ||
                    !TryFoot(SecondSurface, _secondProjector, point, secondHint, double.PositiveInfinity, recordEvaluation, out var second))
                    return false;

                // Use coordinates relative to the current iterate for the plane solve.
                var firstPlane = new Plane3d(first.Point.OffsetFrom(point).AsPoint(), first.Normal);
                var secondPlane = new Plane3d(second.Point.OffsetFrom(point).AsPoint(), second.Normal);
                var section = new Plane3d(leader.Position.OffsetFrom(point).AsPoint(), along);
                if (!firstPlane.TryIntersect(secondPlane, section, out var shift))
                    return false;

                var movement = shift.OffsetFrom(default);
                point = point.Along(movement, 1);
                if (!point.IsFinite)
                    return false;
                firstHint = first.Parameters;
                secondHint = second.Parameters;
                if (movement.Length > 1e-12 * (1 + point.OffsetFrom(default).Length))
                    continue;

                var distance = !recordEvaluation && Tolerance > 0 ? Tolerance : double.PositiveInfinity;
                if (!(Math.Abs(point.OffsetFrom(leader.Position).Dot(along)) <= distance) ||
                    !TryFoot(FirstSurface, _firstProjector, point, firstHint, distance, recordEvaluation, out first) ||
                    !TryFoot(SecondSurface, _secondProjector, point, secondHint, distance, recordEvaluation, out second))
                    return false;
                contact = new(point, leader, first, second);
                return true;
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
        return false;
    }

    private CurveDerivatives3d ReadLeader(double parameter, SplineKnotSide side, bool includeJet)
    {
        if (includeJet || Leader is LineSegment3d or Polyline3d)
            return Leader.EvaluateJet(parameter, side);
        var (point, tangent) = Leader is BSplineCurve spline
            ? spline.EvaluateWithDerivative(parameter, side)
            : ((HomogeneousBSplineCurve)Leader).EvaluateWithDerivative(parameter, side);
        return new(point, tangent, default);
    }

    private bool TryGeometry(Contact contact, out SurfaceIntersectionGeometry geometry)
    {
        geometry = default;
        var firstNormal = contact.First.Normal;
        var secondNormal = contact.Second.Normal;
        var cosine = firstNormal.Dot(secondNormal);
        var determinant = 1 - cosine * cosine;
        if (!(determinant > 1e-12) || !firstNormal.Cross(secondNormal).TryNormalizeDirection(out var tangent))
            return false;
        if (tangent.Dot(contact.Leader.FirstDerivative) < 0)
            tangent = tangent.Scale(-1);

        try
        {
            var first = SurfaceDifferentials.EvaluateJet(FirstSurface, contact.First.Parameters);
            var second = SurfaceDifferentials.EvaluateJet(SecondSurface, contact.Second.Parameters);
            if (!first.TryGetNormalSection(tangent, out var firstSection) ||
                !second.TryGetNormalSection(tangent, out var secondSection))
                return false;
            var k0 = firstSection.Curvature;
            var k1 = secondSection.Curvature;
            var curvature = firstNormal.Scale((k0 - cosine * k1) / determinant)
                .Add(secondNormal.Scale((k1 - cosine * k0) / determinant));
            if (!curvature.IsFinite)
                return false;
            geometry = new(contact.Point, tangent, curvature);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryFoot(ISurface3d surface, SurfaceProjector projector, Point3d target, Point2d? hint,
        double maximumDistance, bool recordEvaluation, out Foot foot)
    {
        foot = default;
        if (!projector.TryProject(target, out var projection, maximumDistance, hint))
            return false;
        var uv = projection.Parameters;
        var (_, su, sv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
        Vector3d normal;
        if (recordEvaluation)
        {
            // SolidCore's Record evaluator applies the cutoff in the authored parameter units.
            var cross = su.Cross(sv);
            var length = Math.Sqrt(cross.LengthSquared);
            if (!(length > RecordNormalLimit && double.IsFinite(length)))
                return false;
            normal = cross.Divide(length);
        }
        else if (!su.TryNormalizeDirection(out var u) || !sv.TryNormalizeDirection(out var v) ||
                 !u.Cross(v).TryNormalizeDirection(out normal))
            return false;
        foot = new(projection.Point, uv, normal);
        return true;
    }

    private readonly record struct Foot(Point3d Point, Point2d Parameters, Vector3d Normal);

    private readonly record struct Contact(Point3d Point, CurveDerivatives3d Leader, Foot First, Foot Second);
}
