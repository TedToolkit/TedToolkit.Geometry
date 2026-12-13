// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic lifting in SolidCore's curve/crv_in_volume.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The authored continuity classification at a stored break of a curve in a volume.</summary>
public enum CurveInVolumeContinuity
{
    /// <summary>The continuity is unknown.</summary>
    Undefined = 0,
    /// <summary>The positions are discontinuous.</summary>
    Discontinuous = 1,
    /// <summary>The positions are continuous.</summary>
    C0 = 2,
    /// <summary>The tangent directions are continuous.</summary>
    G1 = 3,
    /// <summary>The source records the ruled G1 classification.</summary>
    G1Ruled = 4,
    /// <summary>G1 with continuous curvature.</summary>
    G1G2 = 5,
    /// <summary>Geometric continuity through third order.</summary>
    G1G2G3 = 6,
    /// <summary>The first derivatives are continuous.</summary>
    C1 = 7,
    /// <summary>C1 with continuous curvature.</summary>
    C1G2 = 8,
    /// <summary>C1 with geometric continuity through third order.</summary>
    C1G2G3 = 9,
    /// <summary>The first and second derivatives are continuous.</summary>
    C1C2 = 10,
    /// <summary>C2 with geometric continuity through third order.</summary>
    C1C2G3 = 11,
    /// <summary>Parametric continuity through third order.</summary>
    C1C2C3 = 12,
    /// <summary>The source records unlimited continuity.</summary>
    CInfinity = 13,
}

/// <summary>An authored parameter and continuity classification from a curve-in-volume break table.</summary>
/// <param name="Parameter">The break in the source curve's parameterization.</param>
/// <param name="Continuity">The stored continuity classification at the break.</param>
public readonly record struct CurveInVolumeBreak(double Parameter, CurveInVolumeContinuity Continuity);

/// <summary>A spatial curve evaluated through a volume map while retaining its source parameter.</summary>
public sealed class CurveInVolume3d : ICurve3d
{
    /// <summary>Embeds a source curve in the volume's parameter or model space.</summary>
    /// <param name="source">The curve supplying positions and derivatives to the volume.</param>
    /// <param name="volume">The volume map to apply.</param>
    /// <param name="inputSpace">The coordinate space of the source positions.</param>
    /// <exception cref="ArgumentNullException">The source or the volume is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The input space is invalid.</exception>
    /// <exception cref="ArgumentException">A retained curve or volume map would exceed the supported geometry nesting depth.</exception>
    public CurveInVolume3d(ICurve3d source, VolumeMap3d volume, VolumeInputSpace inputSpace = VolumeInputSpace.Parameters)
        : this(source, volume, inputSpace, storedBreaks: default)
    {
    }

    internal CurveInVolume3d(ICurve3d source, VolumeMap3d volume, VolumeInputSpace inputSpace,
        ImmutableArray<CurveInVolumeBreak> storedBreaks)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(volume);
        if (inputSpace is not (VolumeInputSpace.Parameters or VolumeInputSpace.Model))
            throw new ArgumentOutOfRangeException(nameof(inputSpace));
        GeometryDepth = Math.Max(GeometryNesting.Include(source, nameof(source)), GeometryNesting.Include(volume, nameof(volume)));
        Source = source;
        Volume = volume;
        InputSpace = inputSpace;
        StoredBreaks = storedBreaks;
    }

    /// <summary>Gets the curve whose parameter is retained.</summary>
    public ICurve3d Source { get; }

    /// <summary>Gets the applied volume map.</summary>
    public VolumeMap3d Volume { get; }

    /// <summary>Gets the coordinate space of the source positions.</summary>
    public VolumeInputSpace InputSpace { get; }

    /// <summary>Gets the retained break table in its original record order.</summary>
    /// <value>A default array when the source supplies no table, or an empty array when the source stores zero breaks.</value>
    public ImmutableArray<CurveInVolumeBreak> StoredBreaks { get; }

    internal int GeometryDepth { get; }

    /// <inheritdoc />
    public double DomainStart => Source.DomainStart;

    /// <inheritdoc />
    public double DomainEnd => Source.DomainEnd;

    /// <inheritdoc />
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var point = Source.Evaluate(parameter, side);
        return InputSpace == VolumeInputSpace.Model ? Volume.Map(point) : Volume.Evaluate(point);
    }

    /// <inheritdoc />
    /// <exception cref="ArithmeticException">A mapped derivative is nonfinite or undefined.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
    {
        var source = Source.EvaluateJet(parameter, side);
        var order = source.ThirdDerivative.HasValue ? 3 : 2;
        ReadOnlySpan<Vector3d> input = [source.FirstDerivative, source.SecondDerivative, source.ThirdDerivative.GetValueOrDefault()];
        Span<Vector3d> derivatives = stackalloc Vector3d[3];
        var point = LiftDerivatives(source.Position, input, derivatives[..order]);
        return new(point, derivatives[0], derivatives[1], order == 3 ? derivatives[2] : null);
    }

    internal Point3d EvaluateBoundedDerivatives(double parameter, Span<Vector3d> derivatives, SplineKnotSide side)
    {
        Span<Vector3d> input = stackalloc Vector3d[3];
        var requested = input[..derivatives.Length];
        var position = Source switch
        {
            HermiteCurve3d source => source.EvaluateDerivatives(parameter, requested, side),
            BSplineCurve { IsClamped: true } source => EvaluateBoundedSpline(source, parameter, requested, side),
            _ => throw new NotSupportedException("Bounded curve-in-volume evaluation requires a Hermite or clamped Cartesian spline source."),
        };
        return LiftDerivatives(position, requested, derivatives);
    }

    private static Point3d EvaluateBoundedSpline(BSplineCurve source, double parameter, Span<Vector3d> derivatives, SplineKnotSide side)
    {
        var start = source.DomainStart;
        var end = source.DomainEnd;
        if (parameter < start || parameter > end)
            throw new ArgumentOutOfRangeException(nameof(parameter));
        var atStart = parameter == start;
        var atEnd = parameter == end;
        if (derivatives.IsEmpty && (atStart || atEnd))
            return atStart ? source.ControlPoints[0] : source.ControlPoints[^1];
        if (source.Degree >= 32)
            throw new NotSupportedException("The spline degree exceeds the native curve evaluation workspace.");
        if (derivatives.IsEmpty)
            return source.Evaluate(parameter, SplineKnotSide.Right);

        // The native derivative evaluator skips narrow terminal spans. The managed spline evaluator retains them.
        const double terminalTolerance = 1e-12;
        var knots = source.Knots;
        var degree = source.Degree;
        if (source.ControlPoints.Length > degree + 1 &&
            (atStart && knots[degree + 1] < start + terminalTolerance ||
             atEnd && end < knots[^(degree + 2)] + terminalTolerance))
            throw new NotSupportedException("The native curve knot search skips the terminal span at this parameter.");
        return source.EvaluateDerivatives(parameter, derivatives, side);
    }

    private Point3d LiftDerivatives(Point3d position, ReadOnlySpan<Vector3d> input, Span<Vector3d> derivatives)
    {
        var order = derivatives.Length;
        Frame3d? frame = InputSpace == VolumeInputSpace.Model ? Volume.Frame : null;
        var uvw = frame.HasValue ? Volume.ReadProjectionPoint(position) : position;
        Span<Vector3d> partials = stackalloc Vector3d[VolumeMap3d.MaximumPartials];
        var point = Volume.EvaluateDerivatives(uvw, order, partials);
        if (order == 0)
            return point;

        var map = new VolumeDerivativeJet(order, partials, frame);
        var first = input[0];
        derivatives[0] = map.First(first);
        if (order >= 2)
        {
            var second = input[1];
            derivatives[1] = map.Second(first, first, second);
            if (order == 3)
                derivatives[2] = map.Third(first, first, first, second, second, second, input[2]);
        }
        foreach (var derivative in derivatives)
            if (!derivative.IsFinite)
                throw new ArithmeticException("A mapped curve derivative exceeds the finite range.");
        return point;
    }

    /// <summary>Gets an exact Cartesian or homogeneous spline image when every stage acts affinely on the curve.</summary>
    /// <param name="spline">The spline on the original curve parameter interval, or null on failure.</param>
    /// <returns>True when every stage preserves a spline image in the original parameterization.</returns>
    public bool TryGetExactSpline([NotNullWhen(true)] out ICurve3d? spline)
    {
        spline = null;
        try
        {
            var current = ReadSplineSource(Source);
            if (current is null)
                return false;
            var input = InputSpace;
            foreach (var map in Volume.Stages)
            {
                Transform3d transform;
                var read = current is BSplineCurve cartesian
                    ? map.TryGetSplineAffine(cartesian.ControlPoints, input, out transform)
                    : VolumeSplineImages.TryReadHomogeneousMap(map, ((HomogeneousBSplineCurve)current).ControlPoints, input, out transform);
                if (!read)
                    return false;
                current = Brep.MapCurve(current, transform);
                input = VolumeInputSpace.Model;
            }
            spline = current;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Gets an exact curve image, allowing a new analytic parameterization.</summary>
    /// <param name="image">The spline, arc, or segment on success, or null on failure.</param>
    /// <returns>True if each volume stage can provide an exact representation of the curve's image.</returns>
    /// <remarks>The returned domain can differ from the source domain. A nonlinear image retains the traversal from its source.</remarks>
    public bool TryGetExactImage([NotNullWhen(true)] out ICurve3d? image)
    {
        image = null;
        try
        {
            var current = Source;
            var input = InputSpace;
            foreach (var map in Volume.Stages)
            {
                if (map is BendVolume bend && bend.TryGetArcImage(current, input, out var arc))
                    current = arc;
                else if (map is UnbendVolume unbend && current is CircularArc3d section &&
                    unbend.TryGetLineImage(section, input, out var line))
                    current = line;
                else if (map is AffineVolume affine && current is CircularArc3d &&
                    affine.TryGetSplineAffine([], input, out var transform) &&
                    Brep.MapCurve(current, transform) is CircularArc3d mapped)
                    current = mapped;
                else if (new CurveInVolume3d(current, map, input).TryGetExactSpline(out var spline))
                    current = spline;
                else
                    return false;
                input = VolumeInputSpace.Model;
            }
            image = current;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Gets exact image pieces ordered by increasing source parameter.</summary>
    /// <param name="pieces">The pieces and their source intervals, or an empty array when extraction fails.</param>
    /// <returns>True for a single exact representation or a coaxial arc split by a single unbend map.</returns>
    /// <remarks>At an interior cut, each adjoining piece includes its own one-sided endpoint.</remarks>
    public bool TryGetExactImagePieces(out VolumeCurveImagePiece[] pieces)
    {
        if (TryGetExactImage(out var image))
        {
            pieces = [new(new(DomainStart, DomainEnd), image)];
            return true;
        }

        try
        {
            if (Volume is UnbendVolume unbend && Source is CircularArc3d arc)
                return unbend.TryGetLineImagePieces(arc, InputSpace, out pieces);
        }
        catch (ArithmeticException)
        {
            pieces = [];
            return false;
        }
        pieces = [];
        return false;
    }

    internal static ICurve3d? ReadSplineSource(ICurve3d source) => source switch
    {
        BSplineCurve or HomogeneousBSplineCurve => source,
        LineSegment3d line => line.ToBSplineCurve(),
        Polyline3d polyline => polyline.ToBSplineCurve(),
        HermiteCurve3d hermite => hermite.ToBSplineCurve(),
        CurveInVolume3d embedded when embedded.TryGetExactSpline(out var spline) => spline,
        _ => null,
    };
}
