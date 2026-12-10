// Adapts the form and definition parameter map in SolidCore's surface/procedural_blend.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Maps a procedural blend's spline parameters to its leader and section parameters.</summary>
/// <param name="Offset">The leader and section coordinates at the form's parameter origin.</param>
/// <param name="Scale">The nonzero derivatives of the leader and section parameters along their form axes.</param>
/// <param name="SwapAxes">Whether the form's V axis drives the leader and its U axis drives the section.</param>
public readonly record struct ProceduralBlendParameterMap(Point2d Offset, Vector2d Scale, bool SwapAxes = false)
{
    /// <summary>Gets the map that preserves both parameters.</summary>
    public static ProceduralBlendParameterMap Identity => new(default, new(1, 1));

    /// <summary>Maps form parameters to the leader and section coordinates.</summary>
    public Point2d ToDefinition(double u, double v) => SwapAxes
        ? Offset.Along(new(Scale.X * v, Scale.Y * u), 1)
        : Offset.Along(new(Scale.X * u, Scale.Y * v), 1);
}

/// <summary>A procedural blend with its stored spline form and the map between their parameters.</summary>
/// <remarks>Evaluation uses the definition in the spline form's chart. Evaluate <see cref="NurbsForm"/>
/// directly to use the spline form. The supplied deviation bound is retained as construction data.</remarks>
public sealed partial class ProceduralBlendSurface3d : ISurface3d
{
    private readonly PlanarRoundChart? _planarSpan;

    /// <summary>Associates a procedural definition with its spline form and deviation bound.</summary>
    /// <param name="definition">The seeded chamfer or round definition.</param>
    /// <param name="nurbsForm">The form in the surface's U and V chart.</param>
    /// <param name="formDeviationBound">The supplied positive finite bound on the model-space separation of the two forms.</param>
    /// <param name="parameterMap">The map from the spline chart into the definition. Null uses the identity.</param>
    /// <remarks>The chart is checked against the definition's domain. This constructor retains the supplied bound.</remarks>
    /// <exception cref="ArgumentNullException">The definition or spline form is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The bound is nonpositive or nonfinite.</exception>
    /// <exception cref="ArgumentException">The map is singular or maps outside the definition domain.</exception>
    public ProceduralBlendSurface3d(ProceduralBlendDefinition3d definition, BSplineSurface nurbsForm,
        double formDeviationBound, ProceduralBlendParameterMap? parameterMap = null)
        : this(definition, nurbsForm, formDeviationBound, parameterMap, sectionContinuation: false)
    {
    }

    internal ProceduralBlendSurface3d(ProceduralBlendDefinition3d definition, BSplineSurface nurbsForm,
        double formDeviationBound, ProceduralBlendParameterMap? parameterMap, bool sectionContinuation)
    {
        ArgumentNullException.ThrowIfNull(definition);
        ArgumentNullException.ThrowIfNull(nurbsForm);
        if (!(formDeviationBound > 0 && double.IsFinite(formDeviationBound)))
            throw new ArgumentOutOfRangeException(nameof(formDeviationBound));

        var map = parameterMap ?? ProceduralBlendParameterMap.Identity;
        var u = nurbsForm.DomainU;
        var v = nurbsForm.DomainV;
        var first = map.ToDefinition(u.Start, v.Start);
        var last = map.ToDefinition(u.End, v.End);
        if (sectionContinuation && definition is not (ChamferSurface3d or CircularRoundSurface3d or HighOrderRoundSurface3d))
            throw new ArgumentException("The blend definition cannot use a continued section.", nameof(definition));
        if (!definition.Domain.U.Contains(first.X) || !definition.Domain.U.Contains(last.X) ||
            !double.IsFinite(first.Y) || !double.IsFinite(last.Y) ||
            !sectionContinuation && (!definition.Domain.V.Contains(first.Y) || !definition.Domain.V.Contains(last.Y)) ||
            first.X == last.X || first.Y == last.Y)
            throw new ArgumentException("The form requires a nonsingular map into the definition domain.", nameof(parameterMap));

        Definition = definition;
        NurbsForm = nurbsForm;
        FormDeviationBound = formDeviationBound;
        HasSectionContinuation = sectionContinuation;
        ParameterMap = map;
        Domain = new(u.Start, v.Start, u.End, v.End);
        if (definition is CircularRoundSurface3d circle && circle.PlanarRound is null)
            _planarSpan = circle.ReadPlanarRound(new(first.X, last.X));
    }

    internal static ProceduralBlendSurface3d CreateCertified(ProceduralBlendDefinition3d definition, BSplineSurface form,
        double bound, ProceduralBlendParameterMap? map, bool sectionContinuation) =>
        TryCreateCertified(definition, form, bound, map, sectionContinuation, out var blend) ? blend :
            throw new ArgumentException("The spline form could not be certified against the procedural definition.", nameof(definition));

    internal static bool TryCreateCertified(ProceduralBlendDefinition3d definition, BSplineSurface form, double bound,
        ProceduralBlendParameterMap? map, bool sectionContinuation, [NotNullWhen(true)] out ProceduralBlendSurface3d? blend)
    {
        blend = null;
        var candidate = new ProceduralBlendSurface3d(definition, form, bound, map, sectionContinuation)
        {
            HasVerifiedSplineForm = true,
        };
        if (!form.CertifyPlanarBlend(definition, candidate.ParameterMap, bound, sectionContinuation))
            return false;
        blend = candidate;
        return true;
    }

    internal bool HasVerifiedSplineForm { get; private init; }

    /// <summary>Gets the underlying blend in its leader and section parameters.</summary>
    public ProceduralBlendDefinition3d Definition { get; }

    /// <summary>Gets the stored spline form in this surface's chart.</summary>
    public BSplineSurface NurbsForm { get; }

    /// <summary>Gets the supplied model-space deviation bound of the spline form.</summary>
    public double FormDeviationBound { get; }

    /// <summary>Gets the map from this surface's chart to the definition's parameters.</summary>
    public ProceduralBlendParameterMap ParameterMap { get; }

    /// <summary>Gets the spline form's parameter domain.</summary>
    public Bounds2d Domain { get; }

    /// <summary>Gets whether the certified form can evaluate the section beyond its original feet.</summary>
    public bool HasSectionContinuation { get; }

    /// <inheritdoc/>
    public Point3d Evaluate(double u, double v) => Evaluate(u, v, SplineKnotSide.Right);

    /// <summary>Evaluates a point from the requested side along the form axis that drives the leader.</summary>
    /// <param name="u">The form's U parameter.</param>
    /// <param name="v">The form's V parameter.</param>
    /// <param name="side">The side along the leader-driving axis. A form endpoint uses its in-domain side.</param>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The contacts or section cannot be evaluated.</exception>
    public Point3d Evaluate(double u, double v, SplineKnotSide side)
    {
        var (parameters, definitionSide) = ReadDefinitionParameters(u, v, side);
        if (!HasSectionContinuation && _planarSpan is null)
            return Definition.Evaluate(parameters.X, parameters.Y, definitionSide);
        return EvaluateSection(parameters, definitionSide, includePartials: false).Point;
    }

    /// <inheritdoc/>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        EvaluateWithDerivatives(u, v, SplineKnotSide.Right);

    /// <summary>Evaluates a point and both first partials in the form's parameter units.</summary>
    /// <param name="u">The form's U parameter.</param>
    /// <param name="v">The form's V parameter.</param>
    /// <param name="side">The side along the leader-driving axis. A form endpoint uses its in-domain side.</param>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The contacts, section, or first partials cannot be evaluated.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(
        double u, double v, SplineKnotSide side)
    {
        var (parameters, definitionSide) = ReadDefinitionParameters(u, v, side);
        var (point, ds, dt) = EvaluateSection(parameters, definitionSide, includePartials: true);
        ds = ds.Scale(ParameterMap.Scale.X);
        dt = dt.Scale(ParameterMap.Scale.Y);
        if (!ds.IsFinite || !dt.IsFinite)
            throw new ArithmeticException("The first partials in the spline chart exceed the finite range.");
        return ParameterMap.SwapAxes ? (point, dt, ds) : (point, ds, dt);
    }

    /// <summary>Evaluates the exact definition's point and analytic first and second partials in the spline form's chart.</summary>
    /// <param name="u">The form's U parameter.</param>
    /// <param name="v">The form's V parameter.</param>
    /// <param name="jet">The point and mapped partials on success.</param>
    /// <param name="side">The side at an interior joint on the axis driving the leader.</param>
    /// <returns>Whether the definition supplies a finite analytic jet at the requested location.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or side is invalid.</exception>
    public bool TryEvaluateJet(double u, double v, out SurfaceDerivatives3d jet, SplineKnotSide side = SplineKnotSide.Right)
    {
        var (parameters, definitionSide) = ReadDefinitionParameters(u, v, side);
        jet = default;
        try
        {
            SurfaceDerivatives3d local;
            var complete = _planarSpan is { } planar
                ? planar.TryEvaluateJet(parameters.X, parameters.Y, out local)
                : ExactRoundBuilder.TryEvaluateBlendJet(Definition, parameters.X, parameters.Y, definitionSide,
                    HasSectionContinuation, out local);
            if (!complete)
                return false;
            var (s, t) = ParameterMap.Scale;
            var ds = local.DerivativeU.Scale(s);
            var dt = local.DerivativeV.Scale(t);
            var dss = local.DerivativeUU.Scale(s).Scale(s);
            var dst = local.DerivativeUV.Scale(s).Scale(t);
            var dtt = local.DerivativeVV.Scale(t).Scale(t);
            if (!ds.IsFinite || !dt.IsFinite || !dss.IsFinite || !dst.IsFinite || !dtt.IsFinite)
                return false;
            jet = ParameterMap.SwapAxes ? new(local.Position, dt, ds, dtt, dst, dss) :
                new(local.Position, ds, dt, dss, dst, dtt);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateSection(
        Point2d parameters, SplineKnotSide side, bool includePartials)
    {
        if (_planarSpan is { } planar)
            return planar.Evaluate(parameters.X, parameters.Y, includePartials);
        return HasSectionContinuation ? Definition switch
        {
            ChamferSurface3d chamfer => ExactRoundBuilder.EvaluateChamferDefinition(chamfer, parameters.X, parameters.Y,
                side, includePartials, continueSection: true),
            CircularRoundSurface3d circle => ExactRoundBuilder.EvaluateCircularDefinition(circle, parameters.X, parameters.Y,
                side, includePartials, continueSection: true),
            HighOrderRoundSurface3d high => ExactRoundBuilder.EvaluateHighOrderDefinition(high, parameters.X, parameters.Y,
                side, includePartials, continueSection: true),
            _ => throw new InvalidOperationException("The definition has no continued section."),
        } : Definition.EvaluateWithDerivatives(parameters.X, parameters.Y, side);
    }

    private (Point2d Parameters, SplineKnotSide Side) ReadDefinitionParameters(double u, double v, SplineKnotSide side)
    {
        side = ExactRoundBuilder.ReadRoundDefinitionSide(Domain, u, v, side, alongV: ParameterMap.SwapAxes);
        if (ParameterMap.Scale.X < 0)
            side = side == SplineKnotSide.Right ? SplineKnotSide.Left : SplineKnotSide.Right;
        return (ParameterMap.ToDefinition(u, v), side);
    }
}
