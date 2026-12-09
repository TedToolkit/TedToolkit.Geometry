// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surf_of_extrusion/p2.rs and topology/geometry_write.rs.

namespace TedToolkit.Geometry.Convert;

/// <summary>The stored orientation of an extrusion generator relative to its translation.</summary>
public enum ExtrusionGeneratorOrientation
{
    /// <summary>The generator is nonplanar.</summary>
    Nonplanar,
    /// <summary>The generator plane is normal to the extrusion direction.</summary>
    Perpendicular,
    /// <summary>The direction is oblique to the generator plane.</summary>
    Oblique,
    /// <summary>The extrusion direction lies in the generator plane.</summary>
    Coplanar,
    /// <summary>The generator is a straight line.</summary>
    Linear,
    /// <summary>The orientation is unspecified.</summary>
    Undefined,
}

/// <summary>An archived extrusion that retains its generator and the spline used for native geometric evaluation.</summary>
public sealed class LegacyExtrusionSurface : ISurface3d
{
    internal LegacyExtrusionSurface(Point3d origin, Vector3d translation, Bounds2d analyticDomain, ICurve3d generator,
        bool swapUv, ExtrusionGeneratorOrientation orientation, Point3d generatorPoint, Vector3d generatorDirection,
        ISurface3d storedSpline, Bounds2d domain, long splineForm, long splineKnotType,
        (long KnotType, long Form)? generatorSplineMetadata = null)
    {
        Origin = origin;
        TranslationPerUnit = translation;
        AnalyticDomain = analyticDomain;
        Generator = generator;
        SwapsSplineAxes = swapUv;
        GeneratorOrientation = orientation;
        GeneratorPoint = generatorPoint;
        GeneratorDirection = generatorDirection;
        StoredSpline = storedSpline;
        Domain = domain;
        SplineForm = splineForm;
        SplineKnotType = splineKnotType;
        GeneratorSplineMetadata = generatorSplineMetadata;
    }

    /// <summary>Gets the authored origin of the extrusion.</summary>
    public Point3d Origin { get; }

    /// <summary>Gets the translation vector per unit of the analytic extrusion parameter.</summary>
    public Vector3d TranslationPerUnit { get; }

    /// <summary>Gets the stored analytic bounds in generator and translation order.</summary>
    public Bounds2d AnalyticDomain { get; }

    /// <summary>Gets the archived generator with its stored spline parameterization.</summary>
    public ICurve3d Generator { get; }

    /// <summary>Gets whether the stored spline's V axis follows the generator.</summary>
    public bool SwapsSplineAxes { get; }

    /// <summary>Gets the stored generator orientation.</summary>
    public ExtrusionGeneratorOrientation GeneratorOrientation { get; }

    /// <summary>Gets the stored point on the generator's plane or line, when defined.</summary>
    public Point3d GeneratorPoint { get; }

    /// <summary>Gets the stored plane normal or line direction, when defined.</summary>
    public Vector3d GeneratorDirection { get; }

    /// <summary>Gets the surface used to evaluate the archived spline parameterization.</summary>
    public ISurface3d StoredSpline { get; }

    /// <summary>Gets the natural domain of the stored spline in its original axis order.</summary>
    public Bounds2d Domain { get; }

    internal long SplineForm { get; }
    internal long SplineKnotType { get; }
    internal (long KnotType, long Form)? GeneratorSplineMetadata { get; }
    private ParameterInterval SplineTranslation => SwapsSplineAxes ? Domain.U : Domain.V;

    /// <inheritdoc/>
    public Point3d Evaluate(double u, double v) => StoredSpline.Evaluate(u, v);

    /// <inheritdoc/>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        StoredSpline.EvaluateWithDerivatives(u, v);

    /// <summary>Evaluates the position and first and second partials in the STEP chart.</summary>
    /// <param name="u">The generator parameter. Angular conics use degrees.</param>
    /// <param name="v">The linear translation parameter.</param>
    /// <returns>The point and its partials at the parameters clamped to the analytic domain.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The geometry exceeds the finite coordinate range.</exception>
    public SurfaceDerivatives3d EvaluateStep(double u, double v) => EvaluateStepJet(new(u, v));

    /// <summary>Converts a spline coordinate to a STEP generator and translation coordinate.</summary>
    /// <param name="spline">The input in the natural spline axis order.</param>
    /// <param name="step">The STEP coordinates on success.</param>
    /// <returns>Whether the archived parameter correspondence supplied finite coordinates.</returns>
    public bool TryToStepParameters(Point2d spline, out Point2d step)
    {
        step = default;
        if (!spline.IsFinite || !(SplineTranslation.Length > 0))
            return false;
        var (u, v) = SwapsSplineAxes ? (spline.Y, spline.X) : (spline.X, spline.Y);
        if (Generator is LegacyConicCurve { PolarConversion: not null } conic)
        {
            if (!(conic.DomainStart <= u && u <= conic.DomainEnd))
                return false;
            u = conic.ToStepParameter(u);
        }
        else if (Generator is LegacyGeneratorLine line)
            u = line.ToStepParameter(u);
        var mapped = new Point2d(u, MapTranslation(v, SplineTranslation, AnalyticDomain.V));
        if (!mapped.IsFinite)
            return false;
        step = mapped;
        return true;
    }

    /// <summary>Converts a STEP coordinate to the natural spline axis order.</summary>
    /// <param name="step">The generator and translation coordinates in STEP units.</param>
    /// <param name="spline">The stored spline coordinates on success.</param>
    /// <returns>Whether the archived parameter correspondence supplied finite coordinates.</returns>
    /// <remarks>Parabolas and hyperbolas keep the native identity conversion for the generator coordinate.</remarks>
    public bool TryToSplineParameters(Point2d step, out Point2d spline)
    {
        spline = default;
        if (!step.IsFinite || !(AnalyticDomain.V.Length > 0))
            return false;
        var u = step.X;
        if (Generator is LegacyConicCurve conic && !conic.TryToSplineParameter(u, out u))
            return false;
        if (Generator is LegacyGeneratorLine line)
            u = line.ToSplineParameter(u);
        var v = MapTranslation(step.Y, AnalyticDomain.V, SplineTranslation);
        var mapped = SwapsSplineAxes ? new Point2d(v, u) : new Point2d(u, v);
        if (!mapped.IsFinite)
            return false;
        spline = mapped;
        return true;
    }

    private static double MapTranslation(double v, ParameterInterval from, ParameterInterval to) =>
        to.Evaluate((v - from.Min) / from.Length);

    internal Point3d EvaluateStepPoint(Point2d uv)
    {
        var parameter = ClampStep(uv);
        var point = LegacySurfaceEvaluation.EvaluateGeneratorPoint(Generator, parameter.X);
        return Translate(point, parameter.Y);
    }

    internal SurfaceDerivatives3d EvaluateStepJet(Point2d uv)
    {
        var parameter = ClampStep(uv);
        var profile = LegacySurfaceEvaluation.EvaluateGeneratorJet(Generator, parameter.X);
        return new(Translate(profile.Position, parameter.Y), profile.FirstDerivative, TranslationPerUnit,
            profile.SecondDerivative, default, default);
    }

    private Point2d ClampStep(Point2d uv)
    {
        if (!uv.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(uv));
        return LegacySurfaceEvaluation.Clamp(AnalyticDomain, uv);
    }

    private Point3d Translate(Point3d point, double displacement)
    {
        var result = point.Along(TranslationPerUnit, displacement);
        return result.IsFinite ? result : throw new ArithmeticException("The extruded point exceeds the finite coordinate range.");
    }
}
