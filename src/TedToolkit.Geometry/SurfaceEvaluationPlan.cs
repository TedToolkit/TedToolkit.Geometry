// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's eval/surface_plan.rs and qualified_parameters in eval/plan/uv.rs.

namespace TedToolkit.Geometry;

/// <summary>An exact surface evaluator with the parameter map from an authored surface.</summary>
public sealed partial class SurfaceEvaluationPlan
{
    private readonly Mapping _mapping;
    private readonly Meridian _meridian;
    private readonly SurfaceProjector _projector;
    private readonly bool _reversesNormal;

    private SurfaceEvaluationPlan(ISurface3d evaluator, Mapping mapping = Mapping.Identity, Meridian meridian = default)
    {
        Evaluator = evaluator;
        _mapping = mapping;
        _meridian = meridian;
        _projector = new(evaluator);
        _reversesNormal = evaluator is PlacedRevolutionSurface3d revolution && ReversesNormal(revolution.Placement);
    }

    /// <summary>Gets the plane, tensor spline evaluator, or exact placed revolution in evaluation coordinates.</summary>
    public ISurface3d Evaluator { get; }

    /// <summary>Creates the shared evaluator for a plane, tensor spline, placed revolution, cylinder, cone, sphere, or toroidal surface.</summary>
    /// <param name="surface">The authored support with its original parameterization.</param>
    /// <param name="modeledDomain">The source rectangle. Its V interval supplies the generator heights for cylinders and cones.</param>
    /// <returns>The evaluator and parameter transformation.</returns>
    /// <remarks>Analytic surfaces of revolution place the reversed generator or meridian in U and the revolution angle in V.
    /// Periodic splines and closed profiles evaluate equivalent unwrapped parameters.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentException">A cylinder or cone has an invalid height interval.</exception>
    /// <exception cref="ArithmeticException">A generator or meridian control exceeds the finite range.</exception>
    /// <exception cref="NotSupportedException">The surface type has no shared evaluator.</exception>
    public static SurfaceEvaluationPlan Create(ISurface3d surface, Bounds2d modeledDomain)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return surface switch
        {
            CylinderSurface3d cylinder => Linear(cylinder.Frame, cylinder.Radius, 0, modeledDomain),
            ConeSurface3d cone => Linear(cone.Frame, cone.RadiusAtOrigin, cone.Slope, modeledDomain),
            SphereSurface3d sphere => Circular(sphere.Frame, 0, sphere.Radius, 0, new(-1, 2, false)),
            TorusSurface3d torus => Circular(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians, new(0, 4, true)),
            ToroidalSurface3d torus => Circular(torus.Frame, torus.MajorRadius, torus.MinorRadius, 0, new(0, 4, true)),
            BSplineSurface spline => new(new PeriodicSplineSurface3d(spline).WithBoundaryContinuation()),
            HomogeneousBSplineSurface spline => new(new PeriodicSplineSurface3d(spline).WithBoundaryContinuation()),
            PeriodicSplineSurface3d spline => new(spline),
            PlacedRevolutionSurface3d { Profile: LineSegment3d or BSplineCurve or HomogeneousBSplineCurve { Degree: > 0 } }
                revolution => new(revolution.WithProfileContinuation()),
            PlanarSurface3d plane => new(plane),
            _ => throw new NotSupportedException($"There is no exact evaluation plan for {surface.GetType().Name}."),
        };
    }

    /// <summary>Maps authored coordinates to those of <see cref="Evaluator"/>.</summary>
    /// <param name="parameters">A finite parameter pair in the authored surface's coordinate order and units.</param>
    /// <returns>The mapped coordinates, preserving unwrapped periodic branches.</returns>
    /// <exception cref="ArgumentException">A coordinate is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A mapped coordinate exceeds the finite range.</exception>
    public Point2d ToEvaluatorParameters(Point2d parameters)
    {
        RequireFinite(parameters);
        return RequireFiniteResult(_mapping switch
        {
            Mapping.Height => new(-parameters.Y, parameters.X),
            Mapping.Meridian => new(1 - _meridian.ToParameter(parameters.Y), parameters.X),
            _ => parameters,
        });
    }

    /// <summary>Maps coordinates of <see cref="Evaluator"/> back to the authored chart.</summary>
    /// <param name="parameters">A finite parameter pair in the evaluator's coordinate order and units.</param>
    /// <returns>The original coordinates, including their turn counts on periodic axes.</returns>
    /// <exception cref="ArgumentException">A coordinate is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A mapped coordinate exceeds the finite range.</exception>
    public Point2d ToSourceParameters(Point2d parameters)
    {
        RequireFinite(parameters);
        return RequireFiniteResult(_mapping switch
        {
            Mapping.Height => new(parameters.Y, -parameters.X),
            Mapping.Meridian => new(parameters.Y, _meridian.ToAngle(1 - parameters.X)),
            _ => parameters,
        });
    }

    /// <summary>Resolves a point onto <see cref="Evaluator"/> and checks the resulting spatial residual.</summary>
    /// <param name="point">The finite target point.</param>
    /// <param name="tolerance">A finite nonnegative model-space acceptance distance.</param>
    /// <param name="parameters">The accepted evaluator coordinates, or the default value on failure.</param>
    /// <param name="near">An optional evaluator coordinate pair selecting a periodic branch and the first refinement seed.</param>
    /// <returns>True when the chosen coordinates evaluate within tolerance of the target.</returns>
    /// <exception cref="ArgumentException">The point or hint is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public bool TryGetEvaluatorParameters(Point3d point, double tolerance, out Point2d parameters, Point2d? near = null)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        parameters = default;
        if (!_projector.TryProject(point, out var projection, tolerance, near))
            return false;
        try
        {
            var uv = near is { } hint ? _projector.LiftParametersNear(projection.Parameters, hint) : projection.Parameters;
            if (!(Evaluator.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length <= tolerance))
                return false;
            parameters = uv;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
        {
            return false;
        }
    }

    private static SurfaceEvaluationPlan Linear(Frame3d frame, double radius, double slope, Bounds2d domain)
    {
        var lower = domain.Min.Y;
        var upper = domain.Max.Y;
        if (!(double.IsFinite(upper - lower) && upper > lower))
            throw new ArgumentException("A revolution generator requires a finite positive height interval.", nameof(domain));
        var axis = frame.XAxis.Cross(frame.YAxis);
        var top = At(upper);
        var bottom = At(lower);
        if (!top.IsFinite || !bottom.IsFinite)
            throw new ArithmeticException("The generator controls exceed the finite coordinate range.");
        var profile = new HomogeneousBSplineCurve(1, [new(top, 1), new(bottom, 1)], [-upper, -upper, -lower, -lower]);
        return new(new PlacedRevolutionSurface3d(profile, frame.Origin, axis, Transform3d.Identity,
            profileParameterFirst: true).WithProfileContinuation(), Mapping.Height);

        Vector3d At(double height) =>
            frame.Origin.Along(frame.XAxis, radius + slope * height).Along(axis, height).OffsetFrom(default);
    }

    private static SurfaceEvaluationPlan Circular(Frame3d frame, double majorRadius, double minorRadius, double phase, Meridian meridian)
    {
        var x = frame.XAxis;
        var z = frame.XAxis.Cross(frame.YAxis);
        var (sine, cosine) = Math.SinCos(phase);
        var first = x.Scale(cosine).Add(z.Scale(sine)).Scale(minorRadius);
        var second = z.Scale(cosine).Subtract(x.Scale(sine)).Scale(minorRadius);
        var placement = new Transform3d(frame.Origin.Along(x, majorRadius), first, second, default(Vector3d));
        var profile = ConicSplineForm.CreateUnitQuarterArcs(meridian.FirstQuarter, meridian.SpanCount)
            .Reparameterize(new(0, 1)).Reverse().TransformAffine(placement);
        return new(new PlacedRevolutionSurface3d(profile, frame.Origin, z, Transform3d.Identity,
            profileParameterFirst: true).WithProfileContinuation(), Mapping.Meridian, meridian);
    }

    private static void RequireFinite(Point2d parameters)
    {
        if (!parameters.IsFinite)
            throw new ArgumentException("Parameters must be finite.", nameof(parameters));
    }

    private static Point2d RequireFiniteResult(Point2d parameters) => parameters.IsFinite ? parameters :
        throw new ArithmeticException("The parameter transformation exceeds the finite range.");

    private enum Mapping { Identity, Height, Meridian }

    private readonly record struct Meridian(int FirstQuarter, int SpanCount, bool IsPeriodic)
    {
        private const double Quarter = ConicSplineForm.QuarterTurn;
        private static readonly double MiddleTangent = Math.Tan(Quarter / 4);

        internal double ToParameter(double angle)
        {
            var first = FirstQuarter * Quarter;
            var sweep = SpanCount * Quarter;
            var turns = IsPeriodic ? Math.Floor((angle - first) / sweep) : 0;
            var local = angle - turns * sweep - first;
            var span = Math.Clamp(Math.Floor(local / Quarter), 0, SpanCount - 1);
            var fraction = .5 * (1 + Math.Tan(.5 * (local - (span + .5) * Quarter)) / MiddleTangent);
            return turns + (span + fraction) / SpanCount;
        }

        internal double ToAngle(double parameter)
        {
            if (IsPeriodic)
                return ConicSplineForm.AngleAtParameter(FirstQuarter + SpanCount * parameter);
            var scalar = SpanCount * parameter;
            var span = Math.Clamp(Math.Floor(scalar), 0, SpanCount - 1);
            var local = 2 * Math.Atan((2 * (scalar - span) - 1) * MiddleTangent);
            return (FirstQuarter + span + .5) * Quarter + local;
        }
    }
}
