// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SweepRef and SweepMap in SolidCore's surface/procedural_sweep.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A retained sweep definition and certified spline approximation in a face's parameter chart.</summary>
public sealed partial class BrepSweepSurface3d : ISurface3d
{
    private readonly ISurface3d _definition;
    private readonly double _definitionSize;
    private readonly ChartAxis _u;
    private readonly ChartAxis _v;
    private readonly bool _swapped;
    private readonly Transform3d _placement;

    internal BrepSweepSurface3d(ProceduralPathSweepSurface3d definition)
        : this(definition, definition.NurbsForm, definition.FormDeviationBound) { }

    internal BrepSweepSurface3d(ScrewSweepNurbsForm3d definition)
        : this(definition, definition.NurbsForm, definition.FormDeviationBound) { }

    private BrepSweepSurface3d(ISurface3d definition, BSplineSurface form, double bound)
        : this(definition, form, bound, ControlSize(form) + bound, ChartAxis.Identity(form.DomainU),
            ChartAxis.Identity(form.DomainV), false, Transform3d.Identity) { }

    private BrepSweepSurface3d(ISurface3d definition, BSplineSurface form, double bound,
        double definitionSize, ChartAxis u, ChartAxis v, bool swapped, Transform3d placement, bool certifyAuthoredFormWithinBound = false)
    {
        _definition = definition;
        _definitionSize = definitionSize;
        _u = u;
        _v = v;
        _swapped = swapped;
        _placement = placement;
        NurbsForm = form;
        FormDeviationBound = bound;
        CertifyAuthoredFormWithinBound = certifyAuthoredFormWithinBound;
    }

    /// <summary>Gets the spline form in the current face chart.</summary>
    public BSplineSurface NurbsForm { get; }

    /// <summary>Gets the upper bound on model-space point error when using the form.</summary>
    public double FormDeviationBound { get; }

    /// <summary>Gets the parameter rectangle of the retained support.</summary>
    public Bounds2d Domain => NurbsForm.ActiveSurfaceBounds;

    /// <inheritdoc />
    public Point3d Evaluate(double u, double v) => Evaluate(u, v, 0);

    /// <summary>Evaluates the definition, or uses the form if its point error bound meets the tolerance.</summary>
    /// <param name="u">The U parameter in <see cref="Domain"/>.</param>
    /// <param name="v">The V parameter in <see cref="Domain"/>.</param>
    /// <param name="approximationTolerance">The nonnegative allowed form error. Zero selects the definition.</param>
    public Point3d Evaluate(double u, double v, double approximationTolerance)
    {
        ValidateParameters(u, v, approximationTolerance);
        if (approximationTolerance >= FormDeviationBound)
            return NurbsForm.Evaluate(u, v);
        var a = _u.Map(u);
        var b = _v.Map(v);
        var point = _swapped ? _definition.Evaluate(b, a) : _definition.Evaluate(a, b);
        return _placement == Transform3d.Identity ? point : _placement.Transform(point);
    }

    /// <inheritdoc />
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        EvaluateWithDerivatives(u, v, 0);

    /// <summary>Evaluates first partials of the representation selected by the point error tolerance.</summary>
    /// <remarks>The certificate bounds position. Sided evaluation takes the interior side at a domain boundary.</remarks>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(
        double u, double v, double approximationTolerance, SplineKnotSide sideU = SplineKnotSide.Right,
        SplineKnotSide sideV = SplineKnotSide.Right)
    {
        ValidateParameters(u, v, approximationTolerance);
        if (sideU is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideU));
        if (sideV is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideV));
        if (approximationTolerance >= FormDeviationBound)
            return NurbsForm.EvaluateWithDerivatives(u, v, sideU, sideV);

        var a = _u.Map(u);
        var b = _v.Map(v);
        var aSide = _u.MapSide(InteriorSide(NurbsForm.DomainU, u, sideU));
        var bSide = _v.MapSide(InteriorSide(NurbsForm.DomainV, v, sideV));
        var (point, du, dv) = _swapped ? EvaluateDefinition(b, a, bSide, aSide) : EvaluateDefinition(a, b, aSide, bSide);
        var uJet = (_swapped ? dv : du).Scale(_u.Scale);
        var vJet = (_swapped ? du : dv).Scale(_v.Scale);
        return _placement == Transform3d.Identity ? (point, uJet, vJet) :
            (_placement.Transform(point), _placement.Transform(uJet), _placement.Transform(vJet));
    }

    /// <summary>Restricts the support rectangle while keeping the original parameter coordinates.</summary>
    public BrepSweepSurface3d Extract(Bounds2d domain) =>
        new(_definition, NurbsForm.Extract(domain), FormDeviationBound, _definitionSize, _u, _v, _swapped, _placement,
            CertifyAuthoredFormWithinBound);

    /// <summary>Swaps both the approximation and definition parameter axes.</summary>
    public BrepSweepSurface3d SwapUV() => WithSwappedParameters(NurbsForm.SwapUV());

    /// <summary>Reverses the U parameter of both the approximation and the definition.</summary>
    /// <exception cref="ArithmeticException">The reversed chart cannot preserve the authored form certificate.</exception>
    public BrepSweepSurface3d ReverseU() => WithChart(NurbsForm.ReverseU(), reverseU: true, reverseV: false);

    /// <summary>Reverses the V parameter of both the approximation and the definition.</summary>
    /// <exception cref="ArithmeticException">The reversed chart cannot preserve the authored form certificate.</exception>
    public BrepSweepSurface3d ReverseV() => WithChart(NurbsForm.ReverseV(), reverseU: false, reverseV: true);

    /// <summary>Maps both representations affinely into the target parameter rectangle.</summary>
    /// <exception cref="ArithmeticException">The new chart cannot preserve the authored form certificate.</exception>
    public BrepSweepSurface3d Reparameterize(Bounds2d domain) =>
        WithChart(NurbsForm.Reparameterize(domain), reverseU: false, reverseV: false);

    internal BrepSweepSurface3d WithSwappedParameters(BSplineSurface form) =>
        new(_definition, form, FormDeviationBound, _definitionSize, _v, _u, !_swapped, _placement,
            CertifyAuthoredFormWithinBound);

    internal BrepSweepSurface3d? Follow(BSplineSurface form, Transform3d transform, bool reversesOrientation)
    {
        if (reversesOrientation || !transform.TryGetSimilarityScale(out _))
            return null;
        var affine = new Transform3d(transform.Origin, transform.XAxis, transform.YAxis, transform.ZAxis);
        var placement = _placement.Then(affine);
        var norm = Stretch(affine);
        var compositionSize = ((RoundedInterval)Stretch(_placement) * _definitionSize +
            _placement.Origin.OffsetFrom(default).Length) * norm + affine.Origin.OffsetFrom(default).Length;
        var rounding = (compositionSize + ControlSize(form) + (RoundedInterval)ControlSize(NurbsForm) * norm) *
            CertifiedGeometry.Gamma(96);
        var bound = ((RoundedInterval)norm * FormDeviationBound + rounding).High;
        return double.IsFinite(bound) && placement.Origin.IsFinite && placement.XAxis.IsFinite &&
            placement.YAxis.IsFinite && placement.ZAxis.IsFinite
            ? new(_definition, form, bound, _definitionSize, _u, _v, _swapped, placement, CertifyAuthoredFormWithinBound) : null;

        static double Stretch(Transform3d t) => Transform3d.ScaleTolerance(1,
            Transform3d.MaximumStretchBound(ScaledVector3d.From(t.XAxis), ScaledVector3d.From(t.YAxis), ScaledVector3d.From(t.ZAxis)));
    }

    private BrepSweepSurface3d WithChart(BSplineSurface form, bool reverseU, bool reverseV)
    {
        var u = _u.Remap(NurbsForm.DomainU, form.DomainU, reverseU);
        var v = _v.Remap(NurbsForm.DomainV, form.DomainV, reverseV);
        if (!(double.IsFinite(u.Scale) && u.Scale != 0 && double.IsFinite(v.Scale) && v.Scale != 0))
            throw new ArithmeticException("The sweep chart derivative exceeds double precision.");
        if (CertifyAuthoredFormWithinBound && (!u.IsIdentity || !v.IsIdentity))
            throw new ArithmeticException("The new sweep chart cannot preserve the authored form certificate.");
        return new(_definition, form, FormDeviationBound, _definitionSize, u, v, _swapped, _placement, CertifyAuthoredFormWithinBound);
    }

    private (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateDefinition(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV) => _definition switch
    {
        ProceduralPathSweepSurface3d path => path.EvaluateWithDerivatives(u, v, sideU, sideV),
        ScrewSweepNurbsForm3d screw => screw.EvaluateWithDerivatives(u, v, sideU, sideV),
        _ => throw new InvalidOperationException("The face has no supported sweep definition."),
    };

    private void ValidateParameters(double u, double v, double approximationTolerance)
    {
        if (!(approximationTolerance >= 0))
            throw new ArgumentOutOfRangeException(nameof(approximationTolerance));
        if (!(NurbsForm.DomainU.Start <= u && u <= NurbsForm.DomainU.End))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!(NurbsForm.DomainV.Start <= v && v <= NurbsForm.DomainV.End))
            throw new ArgumentOutOfRangeException(nameof(v));
    }

    private static double ControlSize(BSplineSurface form)
    {
        var size = 0d;
        foreach (var point in form.ControlPoints)
            size = Math.Max(size, new RoundedVector3d(point).Length().High);
        return size;
    }

    private static SplineKnotSide InteriorSide((double Start, double End) domain, double value, SplineKnotSide side) =>
        value == domain.Start ? SplineKnotSide.Right : value == domain.End ? SplineKnotSide.Left : side;

    internal readonly record struct ChartAxis(double From, double To, double SourceFrom, double SourceTo)
    {
        internal double Scale => (SourceTo - SourceFrom) / (To - From);

        internal bool IsIdentity => From == SourceFrom && To == SourceTo;

        internal static ChartAxis Identity((double Start, double End) domain) =>
            new(domain.Start, domain.End, domain.Start, domain.End);

        internal double Map(double value)
        {
            if (IsIdentity)
                return value;
            if (value == From || value == To)
                return value == From ? SourceFrom : SourceTo;
            return double.Lerp(SourceFrom, SourceTo, (value - From) / (To - From));
        }

        internal double Invert(double value) => new ChartAxis(SourceFrom, SourceTo, From, To).Map(value);

        internal SplineKnotSide MapSide(SplineKnotSide side) => SourceFrom < SourceTo ? side :
            side == SplineKnotSide.Left ? SplineKnotSide.Right : SplineKnotSide.Left;

        internal ChartAxis Remap((double Start, double End) from, (double Start, double End) to, bool reverse) =>
            new(to.Start, to.End, Map(reverse ? from.End : from.Start), Map(reverse ? from.Start : from.End));
    }
}
