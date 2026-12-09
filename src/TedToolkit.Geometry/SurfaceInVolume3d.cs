// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/srf_in_volume.rs position, normal and derivative lifts.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A surface evaluated through a volume map in its source UV coordinates.</summary>
public sealed partial class SurfaceInVolume3d : ISurface3d
{
    private readonly bool _clampStoredPlaneDomain;

    /// <summary>Embeds the source surface in the volume's parameter or model space.</summary>
    /// <param name="source">The surface supplying points and partials to the volume map.</param>
    /// <param name="domain">The source UV rectangle. Evaluations outside this rectangle clamp to its nearest coordinates.</param>
    /// <param name="volume">The volume map to apply.</param>
    /// <param name="inputSpace">The coordinate space of the source positions.</param>
    /// <exception cref="ArgumentNullException">The surface or the volume is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle or the input space is invalid.</exception>
    /// <exception cref="ArgumentException">A retained surface or volume map would exceed the supported geometry nesting depth.</exception>
    public SurfaceInVolume3d(ISurface3d source, Bounds2d domain, VolumeMap3d volume,
        VolumeInputSpace inputSpace = VolumeInputSpace.Parameters)
        : this(source, domain, volume, inputSpace, clampStoredPlaneDomain: false)
    {
    }

    private SurfaceInVolume3d(ISurface3d source, Bounds2d domain, VolumeMap3d volume,
        VolumeInputSpace inputSpace, bool clampStoredPlaneDomain)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(volume);
        if (inputSpace is not (VolumeInputSpace.Parameters or VolumeInputSpace.Model))
            throw new ArgumentOutOfRangeException(nameof(inputSpace));
        GeometryDepth = Math.Max(GeometryNesting.Include(source, nameof(source)), GeometryNesting.Include(volume, nameof(volume)));
        var min = domain.Min;
        var max = domain.Max;
        if (domain.IsInitial || domain.HasNegativeArea || !double.IsFinite(min.X) || !double.IsFinite(min.Y) ||
            !double.IsFinite(max.X) || !double.IsFinite(max.Y) ||
            source is BSplineSurface spline && !domain.IsContainedBy(spline.ActiveSurfaceBounds) ||
            source is HomogeneousBSplineSurface homogeneous &&
            !domain.IsContainedBy(new(homogeneous.DomainU.Start, homogeneous.DomainV.Start,
                homogeneous.DomainU.End, homogeneous.DomainV.End)) ||
            source is SurfaceInVolume3d embeddedSource && !domain.IsContainedBy(embeddedSource.Domain))
            throw new ArgumentOutOfRangeException(nameof(domain));
        Source = source;
        Volume = volume;
        InputSpace = inputSpace;
        Domain = domain;
        _clampStoredPlaneDomain = clampStoredPlaneDomain;
    }

    internal static SurfaceInVolume3d CreateStoredPlane(PlanarSurface3d plane, Bounds2d domain, AffineVolume volume,
        VolumeInputSpace inputSpace) => new(plane, domain, volume, inputSpace, clampStoredPlaneDomain: true);

    /// <summary>Gets the surface supplying the original UV chart.</summary>
    public ISurface3d Source { get; }

    /// <summary>Gets the applied volume map.</summary>
    public VolumeMap3d Volume { get; }

    /// <summary>Gets the coordinate space of the source positions.</summary>
    public VolumeInputSpace InputSpace { get; }

    /// <summary>Gets the UV rectangle of the embedded surface.</summary>
    public Bounds2d Domain { get; }

    internal int GeometryDepth { get; }

    /// <inheritdoc />
    public Point3d Evaluate(double u, double v) => EvaluateDerivatives(u, v, 0, []);

    /// <inheritdoc />
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
    {
        Span<Vector3d> partials = stackalloc Vector3d[2];
        var point = EvaluateDerivatives(u, v, 1, partials);
        return (point, partials[1], partials[0]);
    }

    /// <summary>Evaluates Cartesian partials in the original UV units through a total order.</summary>
    /// <param name="u">The finite U parameter, clamped to the domain.</param>
    /// <param name="v">The finite V parameter, clamped to the domain.</param>
    /// <param name="maxTotalOrder">The maximum sum of differentiation orders, from zero through three.</param>
    /// <param name="derivatives">The packed U-major destination with V varying fastest and the position omitted.
    /// For order two the sequence is V, VV, U, UV, UU.</param>
    /// <param name="sideU">The side of an interior U knot of a spline source.</param>
    /// <param name="sideV">The side of an interior V knot of a spline source.</param>
    /// <returns>The mapped position. Extra destination entries remain unchanged.</returns>
    /// <remarks>At the boundary of the embedded rectangle the spline partials are taken from the interior.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, derivative order, or side is invalid.</exception>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    /// <exception cref="NotSupportedException">The source lacks higher-order partials.</exception>
    /// <exception cref="ArithmeticException">A mapped partial is nonfinite or undefined.</exception>
    public Point3d EvaluateDerivatives(double u, double v, int maxTotalOrder, Span<Vector3d> derivatives,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        if (!double.IsFinite(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!double.IsFinite(v))
            throw new ArgumentOutOfRangeException(nameof(v));
        if ((uint)maxTotalOrder > VolumeMap3d.MaximumOrder)
            throw new ArgumentOutOfRangeException(nameof(maxTotalOrder));
        if (sideU is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideU));
        if (sideV is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideV));
        var count = (maxTotalOrder + 1) * (maxTotalOrder + 2) / 2 - 1;
        if (derivatives.Length < count)
            throw new ArgumentException("The destination does not hold all requested partials.", nameof(derivatives));

        Span<Vector3d> source = stackalloc Vector3d[9];
        if (_clampStoredPlaneDomain)
        {
            // A legacy SrfInVolume clamps to the stored numeric rectangle, including native sentinel values.
            u = Math.Clamp(u, Domain.Min.X, Domain.Max.X);
            v = Math.Clamp(v, Domain.Min.Y, Domain.Max.Y);
        }
        else
        {
            u = Clamp(u, Domain.U, ref sideU);
            v = Clamp(v, Domain.V, ref sideV);
        }
        var p = ReadSource(u, v, maxTotalOrder, source, sideU, sideV);
        Frame3d? frame = InputSpace == VolumeInputSpace.Model ? Volume.Frame : null;
        var uvw = frame.HasValue ? Volume.ReadProjectionPoint(p) : p;
        Span<Vector3d> partials = stackalloc Vector3d[VolumeMap3d.MaximumPartials];
        var point = Volume.EvaluateDerivatives(uvw, maxTotalOrder, partials);
        if (count == 0)
            return point;

        Span<Vector3d> result = stackalloc Vector3d[9];
        var map = new VolumeDerivativeJet(maxTotalOrder, partials, frame);
        LiftSurfacePartials(map, maxTotalOrder, source, result);
        VolumeMap3d.CopyFinitePartials(result[..count], derivatives);
        return point;
    }

    /// <summary>Tries to evaluate the oriented unit normal from the two mapped surface tangents.</summary>
    /// <param name="u">The finite U parameter, clamped to the domain.</param>
    /// <param name="v">The finite V parameter, clamped to the domain.</param>
    /// <param name="normal">The unit normal on success.</param>
    /// <returns>True if the two mapped tangents span a plane.</returns>
    /// <exception cref="ArithmeticException">The mapped partials are undefined or outside the finite range.</exception>
    public bool TryEvaluateNormal(double u, double v, out Vector3d normal)
    {
        normal = default;
        var (_, du, dv) = EvaluateWithDerivatives(u, v);
        return du.TryNormalizeDirection(out var alongU) && dv.TryNormalizeDirection(out var alongV) &&
            alongU.Cross(alongV).TryNormalizeDirection(out normal);
    }

    /// <summary>Gets an exact Cartesian or homogeneous spline image when every stage acts affinely on the surface.</summary>
    /// <param name="spline">The spline on the embedded UV rectangle, or null on failure.</param>
    /// <returns>True when a spline image can be represented in the original UV coordinates.</returns>
    public bool TryGetExactSpline([NotNullWhen(true)] out ISurface3d? spline)
    {
        spline = null;
        if (!(Domain.Width > 0 && Domain.Height > 0 && double.IsFinite(Domain.Width) && double.IsFinite(Domain.Height)))
            return false;
        try
        {
            var current = Source;
            if (current is SurfaceInVolume3d embedded)
            {
                if (!embedded.TryGetExactSpline(out var sourceSpline))
                    return false;
                current = sourceSpline;
            }
            if (current is PlanarSurface3d plane && Domain.IsBounded)
            {
                var (u0, v0) = Domain.Min;
                var (u1, v1) = Domain.Max;
                current = new BSplineSurface(1, 1, [plane.Evaluate(u0, v0), plane.Evaluate(u0, v1),
                    plane.Evaluate(u1, v0), plane.Evaluate(u1, v1)], [u0, u0, u1, u1], [v0, v0, v1, v1]);
            }
            if (current is HomogeneousBSplineSurface homo && Domain != new Bounds2d(
                    homo.DomainU.Start, homo.DomainV.Start, homo.DomainU.End, homo.DomainV.End))
            {
                if (homo.DegreeU == 0 || homo.DegreeV == 0 ||
                    !VolumeSplineImages.TryReadPositiveControls(homo.ControlPoints, out var points, out var weights))
                    return false;
                try
                {
                    current = BSplineSurface.CreateUnclamped(homo.DegreeU, homo.DegreeV, points, homo.KnotsU, homo.KnotsV, weights);
                }
                catch (ArgumentException)
                {
                    return false;
                }
            }
            if (current is BSplineSurface trimmed && Domain != trimmed.ActiveSurfaceBounds)
                current = trimmed.Extract(Domain);

            var input = InputSpace;
            foreach (var map in Volume.Stages)
            {
                if (current is BSplineSurface cartesian && map.TryGetSplineAffine(cartesian.ControlPoints, input, out var transform))
                    current = cartesian.Transform(transform);
                else if (current is HomogeneousBSplineSurface homogeneous &&
                    VolumeSplineImages.TryReadHomogeneousMap(map, homogeneous.ControlPoints, input, out transform))
                    current = homogeneous.TransformAffine(transform);
                else
                    return false;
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

    /// <summary>Gets an exact rectangular image, allowing a new analytic parameterization.</summary>
    /// <param name="image">The surface, new parameter rectangle, and inherited orientation on success.</param>
    /// <returns>True when each volume stage preserves a surface image that has a rectangular chart.</returns>
    public bool TryGetExactImage([NotNullWhen(true)] out VolumeSurfaceImage? image)
    {
        image = null;
        if (!(Domain.Width > 0 && Domain.Height > 0 && Domain.IsBounded))
            return false;
        try
        {
            var current = new VolumeSurfaceImage(Source, Domain, false);
            var input = InputSpace;
            foreach (var map in Volume.Stages)
            {
                if (map is BendVolume bend && bend.TryGetCylinderImage(current.Surface, current.Domain, input, out var cylinder))
                    current = cylinder with { IsReversed = current.IsReversed ^ cylinder.IsReversed };
                else if (map is UnbendVolume unbend && current.Surface is CylinderSurface3d support &&
                    unbend.TryGetPlaneImage(support, current.Domain, input, out var plane))
                    current = plane with { IsReversed = current.IsReversed };
                else if (new SurfaceInVolume3d(current.Surface, current.Domain, map, input).TryGetExactSpline(out var spline))
                    current = current with { Surface = spline };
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

    /// <summary>Gets exact rectangular image pieces ordered by increasing source U.</summary>
    /// <param name="pieces">The pieces and their source rectangles, or an empty array when extraction fails.</param>
    /// <returns>True for a connected exact image or a coaxial cylinder split by a single unbend map.</returns>
    /// <remarks>At an interior cut, each adjoining rectangle includes its own one-sided boundary.</remarks>
    public bool TryGetExactImagePieces(out VolumeSurfaceImagePiece[] pieces)
    {
        if (TryGetExactImage(out var image))
        {
            pieces = [new(Domain, image)];
            return true;
        }

        try
        {
            if (Domain.Width > 0 && Domain.Height > 0 && Domain.IsBounded &&
                Volume is UnbendVolume unbend && Source is CylinderSurface3d cylinder)
                return unbend.TryGetPlaneImagePieces(cylinder, Domain, InputSpace, out pieces);
        }
        catch (ArithmeticException)
        {
            pieces = [];
            return false;
        }
        pieces = [];
        return false;
    }

    private Point3d ReadSource(double u, double v, int order, Span<Vector3d> derivatives,
        SplineKnotSide sideU, SplineKnotSide sideV)
    {
        if (Source is BSplineSurface spline)
            return spline.EvaluateDerivatives(u, v, order, derivatives, sideU, sideV);
        if (Source is HomogeneousBSplineSurface homogeneous)
            return homogeneous.EvaluateDerivatives(u, v, order, derivatives, sideU, sideV);
        if (Source is SurfaceInVolume3d embedded)
            return embedded.EvaluateDerivatives(u, v, order, derivatives, sideU, sideV);
        if (_clampStoredPlaneDomain && Source is PlanarSurface3d plane)
        {
            if (order > 0)
            {
                derivatives.Clear();
                derivatives[order] = plane.AxisU;
                derivatives[0] = plane.AxisV;
            }
            return plane.Evaluate(u, v);
        }
        if (order == 0)
            return Source.Evaluate(u, v);
        if (order != 1)
            throw new NotSupportedException("This source surface does not expose higher-order derivatives.");
        var (point, du, dv) = Source.EvaluateWithDerivatives(u, v);
        derivatives[0] = dv;
        derivatives[1] = du;
        return point;
    }

    private static void LiftSurfacePartials(VolumeDerivativeJet map, int order,
        ReadOnlySpan<Vector3d> source, Span<Vector3d> result)
    {
        var u = source[order];
        var v = source[0];
        result[order] = map.First(u);
        result[0] = map.First(v);
        if (order < 2)
            return;

        // The U row ends in UV for order two and in UVV for order three.
        var uuSlot = 2 * order;
        var uvSlot = order + 1;
        var uu = source[uuSlot];
        var uv = source[uvSlot];
        var vv = source[1];
        result[uuSlot] = map.Second(u, u, uu);
        result[uvSlot] = map.Second(u, v, uv);
        result[1] = map.Second(v, v, vv);
        if (order == 3)
        {
            result[8] = map.Third(u, u, u, uu, uu, uu, source[8]);
            result[7] = map.Third(u, u, v, uu, uv, uv, source[7]);
            result[5] = map.Third(u, v, v, uv, uv, vv, source[5]);
            result[2] = map.Third(v, v, v, vv, vv, vv, source[2]);
        }
    }

    private static double Clamp(double parameter, ParameterInterval domain, ref SplineKnotSide side)
    {
        var kind = domain.BoundaryKind;
        if (parameter <= domain.Min && kind is IntervalBoundaryKind.Bounded or IntervalBoundaryKind.UnboundedMaximum)
        {
            if (domain.Min < domain.Max)
                side = SplineKnotSide.Right;
            return domain.Min;
        }
        if (parameter >= domain.Max && kind is IntervalBoundaryKind.Bounded or IntervalBoundaryKind.UnboundedMinimum)
        {
            if (domain.Min < domain.Max)
                side = SplineKnotSide.Left;
            return domain.Max;
        }
        return parameter;
    }
}
