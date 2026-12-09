// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surf_of_revolution, surface/cone/p1.rs, surface/sphere.rs and surface/torus.rs.

namespace TedToolkit.Geometry.Convert;

/// <summary>The class of an archived rotational surface.</summary>
public enum LegacyRevolutionKind
{
    /// <summary>A general surface of revolution.</summary>
    Revolution,
    /// <summary>A cone or conical frustum.</summary>
    Cone,
    /// <summary>A circular cylinder.</summary>
    Cylinder,
    /// <summary>A sphere.</summary>
    Sphere,
    /// <summary>A torus.</summary>
    Torus,
}

/// <summary>An archived rotational surface with separate analytic and spline charts.</summary>
public sealed class LegacyRevolutionSurface : ISurface3d
{
    private const double RadiansPerDegree = Math.PI / 180;

    internal LegacyRevolutionSurface(LegacyRevolutionKind kind, Frame3d frame, Bounds2d stepDomain,
        double radius, double radialParameter, bool insideOut, bool makesGeneratorSpline, bool planarGenerator,
        bool swapsSplineAxes, ICurve3d generator, LegacyPolarConversion sweepConversion, LegacyConicCurve? sweepCurve,
        ISurface3d spline, Bounds2d splineDomain, long splineForm, long splineKnotType,
        (long KnotType, long Form)? generatorSplineMetadata = null)
    {
        Kind = kind;
        Frame = frame;
        StepDomain = stepDomain;
        Radius = radius;
        RadialParameter = radialParameter;
        IsInsideOut = insideOut;
        MakesGeneratorSpline = makesGeneratorSpline;
        HasPlanarGenerator = planarGenerator;
        SwapsSplineAxes = swapsSplineAxes;
        Generator = generator;
        GeneratorSplineMetadata = generatorSplineMetadata;
        SweepConversion = sweepConversion;
        SweepCurve = sweepCurve;
        StoredSpline = spline;
        Domain = splineDomain;
        SplineForm = splineForm;
        SplineKnotType = splineKnotType;
    }

    /// <summary>Gets the archived geometric class.</summary>
    public LegacyRevolutionKind Kind { get; }

    /// <summary>Gets the frame containing the rotation axis and the zero-angle direction.</summary>
    public Frame3d Frame { get; }

    /// <summary>Gets the natural domain of the stored spline, in its original axis order.</summary>
    public Bounds2d Domain { get; }

    /// <summary>Gets the STEP domain in sweep and generator order. The sweep and circular generator use degrees.</summary>
    public Bounds2d StepDomain { get; }

    /// <summary>Gets the zero-height cone or cylinder radius, sphere radius, or torus major radius when applicable.</summary>
    public double? ReferenceRadius => Kind == LegacyRevolutionKind.Revolution ? null : Radius;

    /// <summary>Gets the cone's signed semi-angle in degrees, or the cylinder's stored semi-angle.</summary>
    public double? SemiAngleDegrees => HasLinearRadius ? RadialParameter : null;

    /// <summary>Gets the minor radius of a torus.</summary>
    public double? MinorRadius => Kind == LegacyRevolutionKind.Torus ? RadialParameter : null;

    /// <summary>Gets the archived inside-out flag on a specialized rotational surface.</summary>
    public bool IsInsideOut { get; }

    /// <summary>Gets whether the archived definition requests a bounded generator spline.</summary>
    public bool MakesGeneratorSpline { get; }

    /// <summary>Gets the recorded planarity classification of the generator.</summary>
    public bool HasPlanarGenerator { get; }

    /// <summary>Gets whether the V axis of the spline follows the sweep.</summary>
    public bool SwapsSplineAxes { get; }

    /// <summary>Gets the retained generator curve.</summary>
    public ICurve3d Generator { get; }

    /// <summary>Gets the stored sweep's polar map.</summary>
    public LegacyPolarConversion SweepConversion { get; }

    /// <summary>Gets the angular curve owned by the sweep map, when stored.</summary>
    public LegacyConicCurve? SweepCurve { get; }

    /// <summary>Gets the spline stored separately from the analytic definition.</summary>
    public ISurface3d StoredSpline { get; }

    internal double Radius { get; }
    internal double RadialParameter { get; }
    internal long SplineForm { get; }
    internal long SplineKnotType { get; }
    internal (long KnotType, long Form)? GeneratorSplineMetadata { get; }
    private bool HasLinearRadius => Kind is LegacyRevolutionKind.Cone or LegacyRevolutionKind.Cylinder;

    /// <inheritdoc/>
    /// <exception cref="ArithmeticException">A cone or cylinder has no usable spline-to-STEP map.</exception>
    public Point3d Evaluate(double u, double v)
    {
        var parameter = new Point2d(u, v);
        if (!HasLinearRadius)
            return LegacySurfaceEvaluation.EvaluatePoint(StoredSpline, parameter, Domain);
        if (!TryToStepParameters(parameter, out var step))
            throw new ArithmeticException("The cone or cylinder could not convert its spline parameters to STEP.");
        return EvaluateStepPoint(step);
    }

    /// <inheritdoc/>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
    {
        var parameter = new Point2d(u, v);
        var sample = LegacySurfaceEvaluation.EvaluateWithLimitTangents(StoredSpline, parameter, Domain);
        if (!HasLinearRadius)
            return sample;
        var point = TryToStepParameters(parameter, out var step) ? EvaluateStepPoint(step) : sample.Point;
        return (point, sample.DerivativeU, sample.DerivativeV);
    }

    /// <summary>Evaluates the point and first and second partials in the archived STEP chart.</summary>
    /// <param name="u">The finite sweep angle in degrees.</param>
    /// <param name="v">The finite height or generator parameter. Sphere and torus V are in degrees.</param>
    /// <returns>The evaluated point and partials in the original STEP units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A Cartesian coordinate or derivative exceeds the finite range.</exception>
    public SurfaceDerivatives3d EvaluateStep(double u, double v) => EvaluateStepCore(new(u, v), jets: true);

    internal Point3d EvaluateStepPoint(Point2d uv) => EvaluateStepCore(uv, jets: false).Position;

    private SurfaceDerivatives3d EvaluateStepCore(Point2d uv, bool jets)
    {
        if (!uv.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(uv));
        uv = LegacySurfaceEvaluation.Clamp(StepDomain, uv);
        var angle = uv.X * RadiansPerDegree;
        var vScale = Kind is LegacyRevolutionKind.Sphere or LegacyRevolutionKind.Torus ? RadiansPerDegree : 1;
        var profileParameter = uv.Y * vScale;
        SurfaceDerivatives3d jet;
        if (HasLinearRadius)
        {
            var slope = Math.Tan(RadialParameter * RadiansPerDegree);
            var range = StepDomain.V;
            var rate = ((Radius + slope * range.Max) - (Radius + slope * range.Min)) / range.Length;
            jet = RadialSurfaceEvaluation.LinearJet(Frame, angle, profileParameter, Radius, slope, jets, rate);
        }
        else if (Kind is LegacyRevolutionKind.Sphere or LegacyRevolutionKind.Torus)
        {
            var (major, minor) = Kind == LegacyRevolutionKind.Sphere ? (0, Radius) : (Radius, RadialParameter);
            jet = RadialSurfaceEvaluation.CircularJet(Frame, angle, profileParameter, major, minor, phase: 0, jets);
        }
        else
        {
            var profile = jets ? LegacySurfaceEvaluation.EvaluateGeneratorJet(Generator, profileParameter) :
                new CurveDerivatives3d(LegacySurfaceEvaluation.EvaluateGeneratorPoint(Generator, profileParameter), default, default);
            jet = RotateGenerator(angle, profile);
        }
        return new(jet.Position, jet.DerivativeU.Scale(RadiansPerDegree), jet.DerivativeV.Scale(vScale),
            jet.DerivativeUU.Scale(RadiansPerDegree * RadiansPerDegree), jet.DerivativeUV.Scale(RadiansPerDegree * vScale),
            jet.DerivativeVV.Scale(vScale * vScale));
    }

    private SurfaceDerivatives3d RotateGenerator(double angle, CurveDerivatives3d profile)
    {
        var (sin, cos) = Math.SinCos(angle);
        var axis = Frame.ZAxis;
        var rotated = Rotate(profile.Position.OffsetFrom(Frame.Origin));
        var tangent = Rotate(profile.FirstDerivative);
        var du = axis.Cross(rotated);
        var point = Frame.Origin.Along(rotated, 1);
        var duu = axis.Cross(du);
        var duv = axis.Cross(tangent);
        var dvv = Rotate(profile.SecondDerivative);
        if (!point.IsFinite || !du.IsFinite || !tangent.IsFinite || !duu.IsFinite || !duv.IsFinite || !dvv.IsFinite)
            throw new ArithmeticException("The archived revolution exceeds the finite coordinate range.");
        return new(point, du, tangent, duu, duv, dvv);

        Vector3d Rotate(Vector3d value)
        {
            var x = value.Dot(Frame.XAxis);
            var y = value.Dot(Frame.YAxis);
            var z = value.Dot(axis);
            return Frame.XAxis.Scale(cos * x - sin * y).Add(Frame.YAxis.Scale(sin * x + cos * y)).Add(axis.Scale(z));
        }
    }

    /// <summary>Converts a point in the stored spline chart to the STEP chart.</summary>
    /// <param name="spline">The input in the natural spline domain.</param>
    /// <param name="step">The STEP parameters on success.</param>
    /// <returns>Whether a parameter correspondence was found.</returns>
    /// <remarks>A general revolution without a polar map uses a local solve seeded by the domain mapping.</remarks>
    public bool TryToStepParameters(Point2d spline, out Point2d step)
    {
        step = default;
        if (!spline.IsFinite)
            return false;
        if (Kind == LegacyRevolutionKind.Revolution && !SweepConversion.IsInitialized)
            return TryConvertWithoutSweep(spline, toStep: true, out step);
        if (SweepCurve is not { } sweep)
            return false;
        var uv = SwapsSplineAxes ? new Point2d(spline.Y, spline.X) : spline;
        if (!(sweep.DomainStart <= uv.X && uv.X <= sweep.DomainEnd))
            return false;
        if (Generator is LegacyConicCurve conic && !(conic.DomainStart <= uv.Y && uv.Y <= conic.DomainEnd))
            return false;
        var generator = HasLinearRadius ? HeightToStep(uv.Y) : Generator switch
        {
            LegacyConicCurve angular => angular.ToStepParameter(uv.Y),
            LegacyGeneratorLine line => line.ToStepParameter(uv.Y),
            _ => uv.Y,
        };
        if (!double.IsFinite(generator))
            return false;
        step = new(sweep.ToStepParameter(uv.X), generator);
        return true;
    }

    /// <summary>Converts a STEP parameter pair to the stored spline chart.</summary>
    /// <param name="step">The finite sweep and generator parameters.</param>
    /// <param name="spline">The spline parameters on success.</param>
    /// <returns>Whether a parameter correspondence was found.</returns>
    /// <remarks>A general revolution without a polar map uses a local solve seeded by the domain mapping.</remarks>
    public bool TryToSplineParameters(Point2d step, out Point2d spline)
    {
        spline = default;
        if (!step.IsFinite)
            return false;
        if (Kind == LegacyRevolutionKind.Revolution && !SweepConversion.IsInitialized)
            return TryConvertWithoutSweep(step, toStep: false, out spline);
        if (SweepCurve is not { } sweep ||
            !sweep.TryToSplineParameter(step.X, SweepConversion, out var u))
            return false;
        var v = step.Y;
        if (HasLinearRadius)
            v = HeightToSpline(v);
        else if (Generator is LegacyConicCurve conic)
        {
            if (!conic.TryToSplineParameter(v, out v))
                return false;
        }
        else if (Generator is LegacyGeneratorLine line)
            v = line.ToSplineParameter(v);
        if (!double.IsFinite(v))
            return false;
        spline = SwapsSplineAxes ? new(v, u) : new(u, v);
        return true;
    }

    private bool TryConvertWithoutSweep(Point2d parameter, bool toStep, out Point2d converted)
    {
        converted = default;
        var source = toStep ? Domain : StepDomain;
        var destination = toStep ? StepDomain : Domain;
        if (!source.TryMapTo(toStep ? source.Clamp(parameter) : parameter, destination, out var seed, SwapsSplineAxes))
            return false;

        try
        {
            var target = toStep ? LegacySurfaceEvaluation.EvaluatePoint(StoredSpline, parameter, Domain) : EvaluateStepPoint(parameter);
            ISurface3d surface = toStep ? new LegacyStepSurface(this, Domain) : StoredSpline;
            var projector = new SurfaceProjector(surface, destination, periodU: null, periodV: null);
            if (!projector.TryRefine(target, seed, out var projection))
                return false;
            converted = projection.Parameters;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private ParameterInterval SplineHeight => SwapsSplineAxes ? Domain.U : Domain.V;

    private bool MapsHeightLinearly =>
        Generator is not LegacyGeneratorLine { StepDomain.IsBounded: false } ||
        IsInsideOut && (BitConverter.DoubleToInt64Bits(SplineHeight.Min) != BitConverter.DoubleToInt64Bits(-StepDomain.V.Max) ||
                        BitConverter.DoubleToInt64Bits(SplineHeight.Max) != BitConverter.DoubleToInt64Bits(-StepDomain.V.Min));

    private double HeightToStep(double height)
    {
        if (!MapsHeightLinearly)
            return IsInsideOut ? -height : height;
        var range = SplineHeight;
        var fraction = IsInsideOut ? (range.Max - height) / range.Length : (height - range.Min) / range.Length;
        return StepDomain.V.Min + fraction * StepDomain.V.Length;
    }

    private double HeightToSpline(double height)
    {
        if (!MapsHeightLinearly)
            return IsInsideOut ? -height : height;
        var range = StepDomain.V;
        var fraction = (height - range.Min) / range.Length;
        return IsInsideOut ? SplineHeight.Max - fraction * SplineHeight.Length : SplineHeight.Min + fraction * SplineHeight.Length;
    }
}
