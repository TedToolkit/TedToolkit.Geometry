// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's curve/iso_curve.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A section of a surface at constant U or V, evaluated in the other coordinate's original units.</summary>
public sealed class SurfaceIsoCurve3d : ICurve3d
{
    private bool FixedU => FixedAxis == SurfaceParameterAxis.U;

    /// <summary>Creates an implicit section of a tensor-product spline.</summary>
    /// <param name="surface">The source surface.</param>
    /// <param name="fixedAxis">The coordinate kept constant.</param>
    /// <param name="fixedParameter">The finite constant coordinate.</param>
    /// <param name="fixedSide">The side to use on a fixed-axis knot.</param>
    /// <param name="clampFixedParameter">Whether to move an out-of-domain constant to the nearest endpoint.</param>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The axis, side, or constant coordinate is invalid.</exception>
    public SurfaceIsoCurve3d(BSplineSurface surface, SurfaceParameterAxis fixedAxis, double fixedParameter,
        SplineKnotSide fixedSide = SplineKnotSide.Right, bool clampFixedParameter = false)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (fixedAxis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(fixedAxis));
        if (fixedSide is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(fixedSide));
        var fixedDomain = fixedAxis == SurfaceParameterAxis.U ? surface.DomainU : surface.DomainV;
        if (!double.IsFinite(fixedParameter) ||
            !clampFixedParameter && !(fixedDomain.Start <= fixedParameter && fixedParameter <= fixedDomain.End))
            throw new ArgumentOutOfRangeException(nameof(fixedParameter));

        Surface = surface;
        FixedAxis = fixedAxis;
        FixedParameter = Math.Clamp(fixedParameter, fixedDomain.Start, fixedDomain.End);
        FixedSide = fixedSide;
    }

    /// <summary>Creates an implicit section of a retained sweep's spline and keeps its exact evaluator available.</summary>
    /// <param name="sweep">The retained sweep and its spline form.</param>
    /// <param name="fixedAxis">The coordinate kept constant.</param>
    /// <param name="fixedParameter">The finite constant coordinate.</param>
    /// <param name="fixedSide">The side to use on a fixed-axis knot.</param>
    /// <param name="clampFixedParameter">Whether to move an out-of-domain constant to the nearest endpoint.</param>
    public SurfaceIsoCurve3d(BrepSweepSurface3d sweep, SurfaceParameterAxis fixedAxis, double fixedParameter,
        SplineKnotSide fixedSide = SplineKnotSide.Right, bool clampFixedParameter = false)
        : this((sweep ?? throw new ArgumentNullException(nameof(sweep))).NurbsForm,
            fixedAxis, fixedParameter, fixedSide, clampFixedParameter) => Sweep = sweep;

    /// <summary>Gets the surface used for the curve's spline evaluation.</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the exact sweep and its certificate when the section was taken from a retained sweep.</summary>
    public BrepSweepSurface3d? Sweep { get; }

    /// <summary>Gets the constant coordinate.</summary>
    public SurfaceParameterAxis FixedAxis { get; }

    /// <summary>Gets the constant parameter value.</summary>
    public double FixedParameter { get; }

    /// <summary>Gets the side used at a knot of the constant coordinate.</summary>
    public SplineKnotSide FixedSide { get; }

    /// <inheritdoc />
    public double DomainStart => (FixedU ? Surface.DomainV : Surface.DomainU).Start;

    /// <inheritdoc />
    public double DomainEnd => (FixedU ? Surface.DomainV : Surface.DomainU).End;

    /// <summary>Evaluates the curve's UV coordinates without normalizing its parameter.</summary>
    public Point2d EvaluateUv(double parameter)
    {
        ValidateParameters(parameter, SplineKnotSide.Right);
        return FixedU ? new(FixedParameter, parameter) : new(parameter, FixedParameter);
    }

    /// <summary>Creates the line in UV with the same domain and parameterization as this section.</summary>
    public BSplineCurve2d CreateUvLine() =>
        new(1, [EvaluateUv(DomainStart), EvaluateUv(DomainEnd)], [DomainStart, DomainStart, DomainEnd, DomainEnd]);

    /// <summary>Reads the distinct active knots and their multiplicities along the varying coordinate.</summary>
    /// <param name="interval">An optional closed subinterval of the natural curve domain.</param>
    public (double Parameter, int Multiplicity)[] GetKnots(ParameterInterval? interval = null)
    {
        var domain = interval ?? new ParameterInterval(DomainStart, DomainEnd);
        if (!(DomainStart <= domain.Min && domain.Min <= domain.Max && domain.Max <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var knots = FixedU ? Surface.KnotsV : Surface.KnotsU;
        var result = new List<(double Parameter, int Multiplicity)>();
        for (var start = 0; start < knots.Length;)
        {
            var knot = knots[start];
            var end = start + 1;
            while (end < knots.Length && knots[end] == knot)
                end++;
            if (domain.Min <= knot && knot <= domain.Max)
                result.Add((knot, end - start));
            start = end;
        }
        return result.ToArray();
    }

    /// <summary>Reads the surface's continuity classification along the varying coordinate.</summary>
    public (SurfaceContinuityLevel MinimumInterior, SurfaceKnotContinuity[] Knots) GetKnotContinuities() =>
        Surface.GetKnotContinuities(FixedU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U);

    /// <inheritdoc />
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        EvaluateDerivatives(parameter, [], side);

    /// <inheritdoc />
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[3];
        var point = EvaluateDerivatives(parameter, derivatives, side);
        return new(point, derivatives[0], derivatives[1], derivatives[2]);
    }

    /// <summary>Writes consecutive derivatives of the spline section into the supplied span.</summary>
    /// <returns>The section's point at the given parameter.</returns>
    public Point3d EvaluateDerivatives(double parameter, Span<Vector3d> derivatives,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        ValidateParameters(parameter, side);
        return FixedU
            ? Surface.EvaluateDerivatives(FixedParameter, parameter, 0, derivatives.Length, derivatives, FixedSide, side)
            : Surface.EvaluateDerivatives(parameter, FixedParameter, derivatives.Length, 0, derivatives, side, FixedSide);
    }

    /// <summary>Evaluates the section and its first derivative, optionally using its retained sweep definition.</summary>
    /// <param name="parameter">A finite parameter in the natural curve domain.</param>
    /// <param name="side">The side used at a knot of the varying coordinate.</param>
    /// <param name="approximationTolerance">The nonnegative allowed positional error for using the sweep form.
    /// The default selects the spline. Zero requests the definition when it is available.</param>
    public (Point3d Point, Vector3d Derivative) EvaluateWithDerivative(double parameter,
        SplineKnotSide side = SplineKnotSide.Right, double approximationTolerance = double.PositiveInfinity)
    {
        ValidateParameters(parameter, side);
        if (!(approximationTolerance >= 0))
            throw new ArgumentOutOfRangeException(nameof(approximationTolerance));
        if (Sweep is { } sweep && approximationTolerance < sweep.FormDeviationBound)
        {
            var (point, du, dv) = FixedU
                ? sweep.EvaluateWithDerivatives(FixedParameter, parameter, approximationTolerance, FixedSide, side)
                : sweep.EvaluateWithDerivatives(parameter, FixedParameter, approximationTolerance, side, FixedSide);
            return (point, FixedU ? dv : du);
        }
        Span<Vector3d> derivative = stackalloc Vector3d[1];
        return (EvaluateDerivatives(parameter, derivative, side), derivative[0]);
    }

    /// <summary>Extracts the section as a B-spline in its original parameters, using the spline surface form.</summary>
    /// <param name="interval">An optional positive subinterval of the natural curve domain.</param>
    public BSplineCurve ToBSplineCurve(ParameterInterval? interval = null) =>
        Surface.ExtractIsocurve(FixedParameter, nameof(FixedParameter), interval, FixedU, FixedSide);

    internal SurfaceIsoCurve3d Transform(Transform3d transform)
    {
        var form = Surface.Transform(transform);
        if (Sweep is { } sweep)
        {
            var determinant = ScaledVector3d.From(transform.XAxis).Dot(
                ScaledVector3d.From(transform.YAxis).Cross(ScaledVector3d.From(transform.ZAxis)));
            if (sweep.Follow(form, transform, determinant.Significand < 0) is { } moved)
                return new(moved, FixedAxis, FixedParameter, FixedSide);
        }
        return new(form, FixedAxis, FixedParameter, FixedSide);
    }

    private void ValidateParameters(double parameter, SplineKnotSide side)
    {
        if (!(DomainStart <= parameter && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
    }
}
