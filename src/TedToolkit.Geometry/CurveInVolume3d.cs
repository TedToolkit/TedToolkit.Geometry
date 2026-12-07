// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic lifting in SolidCore's curve/crv_in_volume.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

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
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(volume);
        if (inputSpace is not (VolumeInputSpace.Parameters or VolumeInputSpace.Model))
            throw new ArgumentOutOfRangeException(nameof(inputSpace));
        GeometryDepth = Math.Max(GeometryNesting.Include(source, nameof(source)), GeometryNesting.Include(volume, nameof(volume)));
        Source = source;
        Volume = volume;
        InputSpace = inputSpace;
    }

    /// <summary>Gets the curve whose parameter is retained.</summary>
    public ICurve3d Source { get; }

    /// <summary>Gets the applied volume map.</summary>
    public VolumeMap3d Volume { get; }

    /// <summary>Gets the coordinate space of the source positions.</summary>
    public VolumeInputSpace InputSpace { get; }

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
        Frame3d? frame = InputSpace == VolumeInputSpace.Model ? Volume.Frame : null;
        var uvw = frame.HasValue ? Volume.ReadProjectionPoint(source.Position) : source.Position;
        Span<Vector3d> partials = stackalloc Vector3d[VolumeMap3d.MaximumPartials];
        var point = Volume.EvaluateDerivatives(uvw, order, partials);
        var map = new VolumeDerivativeJet(order, partials, frame);
        var first = source.FirstDerivative;
        var second = source.SecondDerivative;
        Span<Vector3d> derivatives = stackalloc Vector3d[3];
        derivatives[0] = map.First(first);
        derivatives[1] = map.Second(first, first, second);
        if (source.ThirdDerivative is { } third)
            derivatives[2] = map.Third(first, first, first, second, second, second, third);
        for (var i = 0; i < order; i++)
            if (!derivatives[i].IsFinite)
                throw new ArithmeticException("A mapped curve derivative exceeds the finite range.");
        return new(point, derivatives[0], derivatives[1], order == 3 ? derivatives[2] : null);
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
