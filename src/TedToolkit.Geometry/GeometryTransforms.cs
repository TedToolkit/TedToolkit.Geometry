// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts standalone placement and scale dispatch in topology/proto_topology/p1/api_transform.rs.

namespace TedToolkit.Geometry;

/// <summary>Places independent curves and surfaces in model space.</summary>
public static class GeometryTransforms
{
    private const double EffectiveZero = 1e-12;

    /// <summary>Scales a standalone curve along the world axes, then applies a rigid placement.</summary>
    /// <param name="curve">The independent curve.</param>
    /// <param name="placement">The rotation and translation to apply after scaling.</param>
    /// <param name="scale">The signed scale along each axis. Null uses unit scale.</param>
    /// <param name="scaleCenter">The fixed point of scaling. Null uses the world origin.</param>
    /// <returns>A curve with its original parameterization.</returns>
    /// <remarks>Lines and spline curves take signed axis scales. Conics require a positive uniform scale.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The scale has a nonfinite or near-zero component, or the curve requires a positive uniform scale.</exception>
    /// <exception cref="ArgumentException">The placement or scale center is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve has no standalone transform for this operation.</exception>
    /// <exception cref="ArithmeticException">The resulting geometry exceeds the finite range.</exception>
    public static ICurve3d TransformCurve(ICurve3d curve, Frame3d placement, Vector3d? scale = null, Point3d? scaleCenter = null)
    {
        ArgumentNullException.ThrowIfNull(curve);
        switch (curve)
        {
            case BSplineCurve or HomogeneousBSplineCurve or Line3d or LineSegment3d or Polyline3d:
            {
                var transform = CreatePlacement(placement, scale, scaleCenter);
                return transform == Transform3d.Identity ? curve : Brep.MapCurve(curve, transform);
            }
            case Circle3d or Ellipse3d or CircularArc3d or EllipticalArc3d or Parabola3d or Hyperbola3d:
            {
                var factor = ReadUniformScale(scale);
                var transform = CreatePlacement(placement, new(factor, factor, factor), scaleCenter);
                return transform == Transform3d.Identity ? curve : MapConic(curve, transform, placement, factor);
            }
            default:
                throw new NotSupportedException($"A {curve.GetType().Name} does not support this standalone transform.");
        }
    }

    /// <summary>Scales a standalone surface along the world axes, then applies a rigid placement.</summary>
    /// <param name="surface">The independent surface.</param>
    /// <param name="placement">The rotation and translation to apply after scaling.</param>
    /// <param name="scale">The signed scale along each axis. Null uses unit scale.</param>
    /// <param name="scaleCenter">The fixed point of scaling. Null uses the world origin.</param>
    /// <returns>The transformed surface in the same geometric representation.</returns>
    /// <remarks>Tensor-product splines retain UV coordinates under signed axis scales. Analytic surfaces require
    /// positive uniform scaling. Cylinder and cone V coordinates remain axial distances in model units.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The scale has a nonfinite or near-zero component, or the surface requires a positive uniform scale.</exception>
    /// <exception cref="ArgumentException">The placement or scale center is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface has no standalone transform for this operation.</exception>
    /// <exception cref="ArithmeticException">The resulting geometry exceeds the finite range.</exception>
    public static ISurface3d TransformSurface(ISurface3d surface, Frame3d placement, Vector3d? scale = null, Point3d? scaleCenter = null)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (surface is BSplineSurface or HomogeneousBSplineSurface)
        {
            var affine = CreatePlacement(placement, scale, scaleCenter);
            if (affine == Transform3d.Identity)
                return surface;
            return surface is BSplineSurface spline ? spline.Transform(affine) : ((HomogeneousBSplineSurface)surface).TransformAffine(affine);
        }

        var factor = ReadUniformScale(scale);
        var transform = CreatePlacement(placement, new(factor, factor, factor), scaleCenter);
        return surface switch
        {
            PlanarSurface3d plane => transform == Transform3d.Identity ? plane : Brep.MapPlane(transform, plane),
            CylinderSurface3d cylinder => new CylinderSurface3d(MapFrame(cylinder.Frame, transform, placement), ScaleLength(cylinder.Radius, factor)),
            ConeSurface3d cone => new ConeSurface3d(MapFrame(cone.Frame, transform, placement),
                ScaleLength(cone.RadiusAtOrigin, factor), cone.HalfAngleRadians),
            SphereSurface3d sphere => new SphereSurface3d(MapFrame(sphere.Frame, transform, placement), ScaleLength(sphere.Radius, factor)),
            TorusSurface3d torus => new TorusSurface3d(MapFrame(torus.Frame, transform, placement),
                ScaleLength(torus.MajorRadius, factor), ScaleLength(torus.MinorRadius, factor), torus.TubeStartRadians),
            ToroidalSurface3d torus => new ToroidalSurface3d(MapFrame(torus.Frame, transform, placement),
                ScaleLength(torus.MajorRadius, factor), ScaleLength(torus.MinorRadius, factor), torus.SelectOuter),
            LinearExtrusionSurface3d extrusion => new LinearExtrusionSurface3d(
                TransformCurve(extrusion.Profile, placement, new(factor, factor, factor), scaleCenter),
                Brep.MapVector(transform, extrusion.TranslationPerUnit)),
            DraftedFaceSurface draft => transform == Transform3d.Identity ? draft : draft.Transform(transform),
            PlacedRevolutionSurface3d revolution => transform == Transform3d.Identity ? revolution : new PlacedRevolutionSurface3d(revolution.Profile,
                revolution.AxisOrigin, revolution.AxisDirection, revolution.Placement.WithAffineExtension().ThenChecked(transform),
                revolution.ProfileParameterFirst),
            _ => throw new NotSupportedException($"A {surface.GetType().Name} does not support this standalone transform."),
        };
    }

    private static Transform3d CreatePlacement(Frame3d placement, Vector3d? scale, Point3d? scaleCenter)
    {
        var center = scaleCenter.GetValueOrDefault();
        if (!placement.Origin.IsFinite || placement.CheckAxes() != FrameAxisIssues.None)
            throw new ArgumentException("A finite rigid placement is required.", nameof(placement));
        if (!center.IsFinite)
            throw new ArgumentException("The scale center must be finite.", nameof(scaleCenter));
        if (scale is not { } factors)
            return Transform3d.FromFrame(placement);
        if (!factors.IsFinite || Math.Min(Math.Abs(factors.X), Math.Min(Math.Abs(factors.Y), Math.Abs(factors.Z))) <= EffectiveZero)
            throw new ArgumentOutOfRangeException(nameof(scale), "Each scale magnitude must exceed 1e-12.");

        var offset = new Point3d(center.X * (1 - factors.X), center.Y * (1 - factors.Y), center.Z * (1 - factors.Z));
        var origin = placement.ToWorld(offset);
        if (!origin.IsFinite)
            throw new ArithmeticException("The transformed scale offset exceeds the finite range.");
        return new(origin, placement.XAxis.Scale(factors.X), placement.YAxis.Scale(factors.Y), placement.ZAxis.Scale(factors.Z));
    }

    private static double ReadUniformScale(Vector3d? scale)
    {
        if (scale is not { } factors)
            return 1;
        if (!factors.IsFinite || Math.Min(factors.X, Math.Min(factors.Y, factors.Z)) <= EffectiveZero ||
            !Same(factors.X, factors.Y) || !Same(factors.X, factors.Z))
            throw new ArgumentOutOfRangeException(nameof(scale), "This geometry requires a positive uniform scale.");
        return factors.X;

        static bool Same(double first, double second) =>
            Math.Abs(first - second) <= EffectiveZero * (1 + Math.Max(Math.Abs(first), Math.Abs(second)));
    }

    private static ICurve3d MapConic(ICurve3d curve, Transform3d transform, Frame3d placement, double factor) => curve switch
    {
        Circle3d circle => new Circle3d(MapFrame(circle.Frame, transform, placement), ScaleLength(circle.Radius, factor)),
        Ellipse3d ellipse => MapEllipse(ellipse, transform, placement, factor),
        CircularArc3d arc => new CircularArc3d((Circle3d)MapConic(arc.Circle, transform, placement, factor),
            arc.StartAngleRadians, arc.EndAngleRadians),
        EllipticalArc3d arc => new EllipticalArc3d(MapEllipse(arc.Ellipse, transform, placement, factor),
            arc.StartAngleRadians, arc.SweepRadians),
        Parabola3d parabola => new Parabola3d(MapFrame(parabola.Frame, transform, placement),
            ScaleLength(parabola.FocalDistance, factor), parabola.Domain),
        Hyperbola3d hyperbola => new Hyperbola3d(MapFrame(hyperbola.Frame, transform, placement),
            ScaleLength(hyperbola.SemiAxis, factor), ScaleLength(hyperbola.SemiImaginaryAxis, factor), hyperbola.Domain),
        _ => throw new NotSupportedException(),
    };

    private static Ellipse3d MapEllipse(Ellipse3d ellipse, Transform3d transform, Frame3d placement, double factor) =>
        new(MapFrame(ellipse.Frame, transform, placement), ScaleLength(ellipse.XRadius, factor), ScaleLength(ellipse.YRadius, factor));

    private static Frame3d MapFrame(Frame3d source, Transform3d transform, Frame3d placement)
    {
        if (!Frame3d.TryCreate(Brep.MapPoint(transform, source.Origin), placement.ToWorld(source.XAxis), placement.ToWorld(source.YAxis), out var mapped))
            throw new ArithmeticException("The transformed analytic frame cannot be represented.");
        return mapped;
    }

    private static double ScaleLength(double length, double factor)
    {
        var result = length * factor;
        return double.IsFinite(result) ? result : throw new ArithmeticException("The transformed length exceeds the finite range.");
    }
}
