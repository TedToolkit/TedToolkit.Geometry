// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ProjectedCurve::evaluate and make_ortho_normal in curve/projected_curve.rs.

namespace TedToolkit.Geometry;

/// <summary>A planar projection of a spatial curve that retains the source parameters.</summary>
public sealed partial class ProjectedCurve3d : ICurve3d
{
    private readonly Vector3d _normal;
    private readonly Vector3d _direction;
    private readonly bool _usesStoredAxes;

    /// <summary>Creates a curve projected onto a plane.</summary>
    /// <param name="sourceCurve">The source curve. Its geometry and natural domain must remain stable.</param>
    /// <param name="projection">The parallel, oblique, perspective, or rotation-plane projection.</param>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentException">The projection is degenerate or the source would exceed the supported geometry nesting depth.</exception>
    public ProjectedCurve3d(ICurve3d sourceCurve, PlaneProjection3d projection)
    {
        ArgumentNullException.ThrowIfNull(sourceCurve);
        GeometryDepth = GeometryNesting.Include(sourceCurve, nameof(sourceCurve));
        SourceCurve = sourceCurve;
        Projection = projection;
        if (projection.Kind == PlaneProjection3d.ProjectionKind.StoredParallel &&
            projection.Origin.IsFinite && projection.Axis.IsFinite)
        {
            _normal = _direction = projection.Axis;
            _usesStoredAxes = true;
            return;
        }
        if (projection.TryGetParallelDirections(out _normal, out _direction, out _))
        {
            if (projection.Kind == PlaneProjection3d.ProjectionKind.Parallel)
                Projection = PlaneProjection3d.Parallel(projection.Origin, _normal);
            return;
        }
        if (projection.Kind == PlaneProjection3d.ProjectionKind.Perspective &&
            HomogeneousBSplineCurve.TryGetPerspectiveNormal(projection, out _normal))
        {
            Projection = PlaneProjection3d.Perspective(projection.Origin, _normal, projection.Auxiliary.AsPoint());
            return;
        }
        if (projection.Kind == PlaneProjection3d.ProjectionKind.Rotation && projection.Origin.IsFinite &&
            projection.Axis.TryNormalizeDirection(out _normal) && projection.Auxiliary.TryNormalizeDirection(out var auxiliary))
        {
            var inPlane = auxiliary.Subtract(_normal.Scale(auxiliary.Dot(_normal)));
            if (inPlane.Length > Line3d.EffectiveZero && inPlane.TryNormalizeDirection(out _direction))
            {
                Projection = PlaneProjection3d.Rotation(projection.Origin, _normal, _direction);
                return;
            }
        }
        throw new ArgumentException("The projection does not define a valid plane and rays.", nameof(projection));
    }

    // Stored coefficients are part of the legacy map even when they are not orthonormal.
    internal static ProjectedCurve3d FromStoredProjection(ICurve3d source, PlaneProjection3d projection)
    {
        if (projection.Kind == PlaneProjection3d.ProjectionKind.StoredParallel)
            return new(source, projection);
        Vector3d normal, direction;
        if (projection.Kind == PlaneProjection3d.ProjectionKind.Rotation &&
            projection.Origin.IsFinite && projection.Axis.IsFinite && projection.Axis != default &&
            projection.Auxiliary.IsFinite && projection.Auxiliary != default)
            (normal, direction) = (projection.Axis, projection.Auxiliary);
        else if (!projection.TryGetParallelDirections(out normal, out direction, out _) &&
                 !HomogeneousBSplineCurve.TryGetPerspectiveNormal(projection, out normal))
            throw new ArgumentException("The stored data does not define an evaluable projection.", nameof(projection));
        return new(source, projection, normal, direction, usesStoredAxes: true);
    }

    private ProjectedCurve3d(ICurve3d source, PlaneProjection3d projection, Vector3d normal, Vector3d direction, bool usesStoredAxes)
    {
        GeometryDepth = GeometryNesting.Include(source, nameof(source));
        SourceCurve = source;
        Projection = projection;
        _normal = normal;
        _direction = direction;
        _usesStoredAxes = usesStoredAxes;
    }

    internal int GeometryDepth { get; }

    /// <summary>Gets the source curve in its original parameterization.</summary>
    public ICurve3d SourceCurve { get; }

    /// <summary>Gets the geometric projection.</summary>
    public PlaneProjection3d Projection { get; }

    /// <inheritdoc/>
    public double DomainStart => SourceCurve.DomainStart;

    /// <inheritdoc/>
    public double DomainEnd => SourceCurve.DomainEnd;

    /// <summary>Evaluates the projected position at a source parameter.</summary>
    /// <inheritdoc cref="ICurve3d.Evaluate(double, SplineKnotSide)" path="/param"/>
    /// <exception cref="ArithmeticException">The projection is singular or its position is nonfinite.</exception>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        ProjectPosition(SourceCurve.Evaluate(parameter, side));

    /// <summary>Evaluates the projected position and parametric derivatives.</summary>
    /// <inheritdoc cref="ICurve3d.EvaluateJet(double, SplineKnotSide)" path="/param"/>
    /// <remarks>Perspective differentiation applies the quotient rule to the projected position.</remarks>
    /// <exception cref="ArithmeticException">The projection is singular or its evaluation is nonfinite.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var source = SourceCurve.EvaluateJet(parameter, side);
        if (Projection.Kind == PlaneProjection3d.ProjectionKind.Perspective)
            return EvaluatePerspective(source);
        return new(ProjectPosition(source.Position), ProjectVector(source.FirstDerivative), ProjectVector(source.SecondDerivative),
            source.ThirdDerivative is { } third ? ProjectVector(third) : null);
    }

    private Point3d ProjectPosition(Point3d point) =>
        Projection.TryProjectPoint(point, out var projected)
            ? projected
            : throw new ArithmeticException("The curve position has no finite projection.");

    private Vector3d ProjectVector(Vector3d vector)
    {
        var projected = Projection.Kind switch
        {
            PlaneProjection3d.ProjectionKind.Rotation or PlaneProjection3d.ProjectionKind.StoredParallel =>
                Projection.ProjectVectorCore(default, vector),
            _ => vector.Subtract(_direction.Scale(vector.Dot(_normal) / _normal.Dot(_direction))),
        };
        return projected.IsFinite ? projected : throw new ArithmeticException("The projected derivative is nonfinite.");
    }

    private CurveDerivatives3d EvaluatePerspective(CurveDerivatives3d source)
    {
        if (!source.Position.IsFinite || !source.FirstDerivative.IsFinite || !source.SecondDerivative.IsFinite ||
            source.ThirdDerivative is { IsFinite: false })
            throw new ArithmeticException("The source jet is nonfinite.");

        var origin = ScaledVector3d.From(Projection.Auxiliary);
        var normal = ScaledVector3d.From(_normal);
        var ray = ScaledVector3d.From(source.Position.OffsetFrom(default)).Subtract(origin);
        var depth = ray.Dot(normal);
        if (depth.IsZero)
            throw new ArithmeticException("The source lies in the plane through the eye parallel to the projection plane.");
        var planeDepth = ScaledVector3d.From(Projection.Origin.OffsetFrom(default)).Subtract(origin).Dot(normal);
        var inverseDepth = ScaledNumber.From(1).Divide(depth);
        var first = ScaledVector3d.From(source.FirstDerivative);
        var second = ScaledVector3d.From(source.SecondDerivative);
        var b1 = first.Dot(normal);
        var b2 = second.Dot(normal);
        // Differentiate ray = depth * quotient before restoring the plane depth.
        var q0 = ray.Scale(inverseDepth);
        var q1 = first.Subtract(q0.Scale(b1)).Scale(inverseDepth);
        var q2 = second.Subtract(q1.Scale(ScaledNumber.From(2).Multiply(b1))).Subtract(q0.Scale(b2)).Scale(inverseDepth);
        Vector3d? thirdDerivative = null;
        if (source.ThirdDerivative is { } third)
        {
            var d3 = ScaledVector3d.From(third);
            var three = ScaledNumber.From(3);
            var q3 = d3.Subtract(q2.Scale(three.Multiply(b1))).Subtract(q1.Scale(three.Multiply(b2)))
                .Subtract(q0.Scale(d3.Dot(normal))).Scale(inverseDepth);
            thirdDerivative = q3.Scale(planeDepth).ToVector();
        }
        var result = new CurveDerivatives3d(origin.Add(q0.Scale(planeDepth)).ToVector().AsPoint(),
            q1.Scale(planeDepth).ToVector(), q2.Scale(planeDepth).ToVector(), thirdDerivative);
        if (!result.Position.IsFinite || !result.FirstDerivative.IsFinite || !result.SecondDerivative.IsFinite ||
            result.ThirdDerivative is { IsFinite: false })
            throw new ArithmeticException("The projected jet is nonfinite.");
        return result;
    }

    internal RoundedSplineControl ProjectControl(RoundedSplineControl control)
    {
        var position = new RoundedVector3d(control.X, control.Y, control.Z);
        var normal = new RoundedVector3d(_normal);
        var direction = new RoundedVector3d(_direction);
        var plane = new RoundedVector3d(Projection.Origin);
        var weight = control.Weight;
        switch (Projection.Kind)
        {
            case PlaneProjection3d.ProjectionKind.Perspective:
                var eye = new RoundedVector3d(Projection.Auxiliary);
                var ray = position - eye * weight;
                weight = ray.Dot(normal).TightDivide((plane - eye).Dot(normal));
                position = eye * weight + ray;
                break;
            case PlaneProjection3d.ProjectionKind.Rotation:
                var offset = position - plane * weight;
                position = plane * weight + normal * offset.Dot(normal) + direction * offset.Dot(direction);
                break;
            default:
                var distance = (position - plane * weight).Dot(normal);
                if (Projection.Kind != PlaneProjection3d.ProjectionKind.StoredParallel)
                    distance = distance.TightDivide(normal.Dot(direction));
                position -= direction * distance;
                break;
        }
        return new(position.X, position.Y, position.Z, weight);
    }
}
