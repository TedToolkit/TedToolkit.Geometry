using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

/// <summary>Maps parameterized surface data and its kernel evaluator in either direction.</summary>
public static partial class SurfaceConverter
{
    /// <summary>Copies the defining values of a supported surface to a portable record.</summary>
    /// <param name="surface">The parameterized surface to copy.</param>
    /// <returns>A record retaining the original parameterization and defining values.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="NotSupportedException">The surface has no portable representation.</exception>
    public static SurfaceRecord ToRecord(ISurface3d surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return surface switch
        {
            PlanarSurface3d plane => WritePlane(plane),
            CylinderSurface3d cylinder => new CylinderSurfaceRecord(Write(cylinder.Frame), cylinder.Radius),
            ConeSurface3d cone => new ConeSurfaceRecord(Write(cone.Frame), cone.RadiusAtOrigin, cone.HalfAngleRadians),
            SphereSurface3d sphere => new SphereSurfaceRecord(Write(sphere.Frame), sphere.Radius),
            TorusSurface3d torus => new TorusSurfaceRecord(Write(torus.Frame), torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
            ToroidalSurface3d torus => new ToroidalSurfaceRecord(Write(torus.Frame), torus.MajorRadius, torus.MinorRadius, torus.SelectOuter),
            BSplineSurface spline => WriteSpline(spline),
            TSplineSurface3d cage => WriteTSpline(cage),
            HomogeneousBSplineSurface spline => new HomogeneousSplineSurfaceRecord(spline.DegreeU, spline.DegreeV,
                Write(spline.ControlPoints), [.. spline.KnotsU], [.. spline.KnotsV]),
            PeriodicSplineSurface3d periodic => ToRecord(periodic.Spline),
            PlacedRevolutionSurface3d revolution => WriteRevolution(revolution),
            LinearExtrusionSurface3d extrusion => new LinearExtrusionSurfaceRecord(BrepConverter.WriteCurve(extrusion.Profile),
                Write(extrusion.TranslationPerUnit)),
            ProceduralBlendDefinition3d definition => WriteBlendDefinition(definition),
            ProceduralBlendSurface3d blend => WriteProceduralBlend(blend),
            MixedCornerSurface3d corner => WriteMixedCorner(corner),
            SetbackCornerSurface3d corner => WriteSetbackCorner(corner),
            DraftedFaceSurface draft => WriteDraftedFaceSurface(draft),
            OffsetFaceDefinition offset => new OffsetFaceDefinitionRecord(WriteSpline(offset.Basis), offset.Distance,
                offset.FormDeviationBound, new(new(offset.ParameterMap.Origin.X, offset.ParameterMap.Origin.Y),
                    new(offset.ParameterMap.Scale.X, offset.ParameterMap.Scale.Y), offset.ParameterMap.SwapAxes)),
            _ => throw new NotSupportedException($"The record version does not support {surface.GetType().Name}."),
        };
    }

    /// <summary>Constructs a kernel evaluator for a portable surface definition.</summary>
    /// <param name="surface">The definition containing the parameters and defining values.</param>
    /// <returns>A surface with the same parameterization as the record.</returns>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The record has invalid dimensions or geometric values.</exception>
    /// <exception cref="NotSupportedException">The record uses an unsupported representation.</exception>
    public static ISurface3d ToKernel(SurfaceRecord surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (surface is SplineSurfaceRecord spline)
        {
            spline.ValidateStructure();
            return ReadSpline(spline);
        }

        return surface switch
        {
            PlanarSurfaceRecord plane => ReadPlane(plane),
            CylinderSurfaceRecord cylinder => new CylinderSurface3d(ReadFrame(cylinder.Frame), cylinder.Radius),
            ConeSurfaceRecord cone => new ConeSurface3d(ReadFrame(cone.Frame), cone.RadiusAtOrigin, cone.HalfAngleRadians),
            SphereSurfaceRecord sphere => new SphereSurface3d(ReadFrame(sphere.Frame), sphere.Radius),
            TorusSurfaceRecord torus => new TorusSurface3d(ReadFrame(torus.Frame), torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
            ToroidalSurfaceRecord torus => new ToroidalSurface3d(ReadFrame(torus.Frame), torus.MajorRadius, torus.MinorRadius, torus.SelectOuter),
            TSplineSurfaceRecord cage => ReadTSpline(cage),
            HomogeneousSplineSurfaceRecord splineRecord => ReadHomogeneousSpline(splineRecord),
            PlacedRevolutionSurfaceRecord revolution => ReadRevolution(revolution),
            LinearExtrusionSurfaceRecord extrusion => new LinearExtrusionSurface3d(CurveConverter.ToKernel(extrusion.Profile),
                ReadVector(extrusion.TranslationPerUnit)),
            ProceduralBlendDefinitionRecord definition => ReadBlendDefinition(definition),
            ProceduralBlendSurfaceRecord blend => ReadProceduralBlend(blend),
            MixedCornerDefinitionRecord definition => MixedCornerSurface3d.Rebuild(ReadMixedCornerDefinition(definition)),
            MixedCornerSurfaceRecord corner => ReadMixedCorner(corner),
            SetbackCornerDefinitionRecord definition => SetbackCornerSurface3d.Rebuild(ReadSetbackDefinition(definition)),
            SetbackCornerSurfaceRecord corner => ReadSetbackCorner(corner),
            SectionBlendDefinitionRecord section => ToSectionBlendDefinition(section).Rebuild(),
            WeldBeadSectionDefinitionRecord weld => ReadWeldFaceForm(weld),
            DraftedFaceSurfaceRecord draft => ReadDraftedFaceSurface(draft),
            OffsetFaceDefinitionRecord offset => ReadOffsetFaceDefinition(offset),
            _ => throw new NotSupportedException($"Unsupported surface record {surface.GetType().Name}."),
        };
    }

    private static TSplineSurfaceRecord WriteTSpline(TSplineSurface3d surface)
    {
        var runs = ImmutableArray.CreateBuilder<TSplineRunRecord>(surface.Runs.Length);
        foreach (var run in surface.Runs)
            runs.Add(new(run.IsColumn, run.Line, run.From, run.To));
        return new(surface.DegreeU, surface.DegreeV, [.. surface.KnotsU], [.. surface.KnotsV],
            runs.MoveToImmutable(), Write(surface.ControlPoints), [.. surface.Weights]);
    }

    private static TSplineSurface3d ReadTSpline(TSplineSurfaceRecord surface)
    {
        surface.ValidateStructure();
        var runs = new TSplineRun[surface.Runs.Length];
        for (var i = 0; i < runs.Length; i++)
        {
            var edge = surface.Runs[i];
            runs[i] = new(edge.IsColumn, edge.Line, edge.From, edge.To);
        }
        return new(surface.DegreeU, surface.DegreeV, surface.KnotsU.AsSpan(), surface.KnotsV.AsSpan(), runs,
            Read(surface.Controls), surface.Weights.AsSpan());
    }

    private static BSplineSurface ReadWeldFaceForm(WeldBeadSectionDefinitionRecord record)
    {
        var definition = WeldBeadDefinitionConverter.ToKernel(record);
        if (!definition.TryRebuild(out var surface, out var failure))
            throw new ArgumentException($"The weld section surface could not be rebuilt ({failure.Reason}).", nameof(record));
        return surface;
    }

    internal static OffsetFaceDefinition ReadOffsetFaceDefinition(OffsetFaceDefinitionRecord offset)
    {
        if (offset.Basis is not (SplineSurfaceRecord or HomogeneousSplineSurfaceRecord) ||
            ExactRoundBuilder.ReadRoundSupportSpline(ToKernel(offset.Basis)) is not { } basis)
            throw new ArgumentException("An offset face requires a spline basis with positive weights.", nameof(offset));
        var map = offset.ParameterMap;
        return new(basis, offset.Distance, offset.FormDeviationBound,
            new OffsetFaceParameterMap(new(map.Origin.X, map.Origin.Y), new(map.Scale.X, map.Scale.Y), map.SwapAxes));
    }

    internal static PlanarSurfaceRecord WritePlane(PlanarSurface3d plane) => plane.DefiningPoints is { } points
        ? new PlaneThroughPointsRecord(Write(plane.Origin), Write(points.U), Write(points.V))
        : new PlaneSurfaceRecord(Write(plane.Origin), Write(plane.AxisU), Write(plane.AxisV));

    internal static PlanarSurface3d ReadPlane(PlanarSurfaceRecord plane) => plane switch
    {
        PlaneSurfaceRecord axes => new(Read(axes.Origin), ReadVector(axes.AxisU), ReadVector(axes.AxisV)),
        PlaneThroughPointsRecord points => PlanarSurface3d.FromPoints(Read(points.Origin), Read(points.PointU), Read(points.PointV)),
        _ => throw new NotSupportedException($"Unsupported plane record {plane.GetType().Name}."),
    };

    /// <summary>Copies a ball-patch label to its portable surface record.</summary>
    /// <param name="label">The spherical label, with a positive radius.</param>
    /// <returns>The label's center and radius.</returns>
    /// <exception cref="ArgumentException">The label is the default value.</exception>
    public static BallPatchSurfaceRecord ToRecord(BallPatchLabel label)
    {
        if (label.Radius == 0)
            throw new ArgumentException("A ball-patch label requires a positive radius.", nameof(label));
        return new(Write(label.Center), label.Radius);
    }

    /// <summary>Reads a ball-patch label attached to a separate parametric support.</summary>
    /// <param name="record">The portable center and radius of the spherical label.</param>
    /// <returns>The label that identifies the sphere supporting the patch.</returns>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The center or radius is invalid.</exception>
    public static BallPatchLabel ToBallPatch(BallPatchSurfaceRecord record)
    {
        ArgumentNullException.ThrowIfNull(record);
        return new(Read(record.Center), record.Radius);
    }

    /// <summary>Constructs a certified ball patch from its definition and portable spline form.</summary>
    /// <param name="definition">The spherical definition carried with the form.</param>
    /// <param name="form">The spline with the patch's original parameters.</param>
    /// <returns>The evaluable ball patch.</returns>
    /// <exception cref="ArgumentNullException">The definition or form is null.</exception>
    /// <exception cref="ArgumentException">The inputs are invalid or the form cannot be certified on the sphere.</exception>
    public static BallPatchSurface3d ToBallPatch(BallPatchSurfaceRecord definition, SplineSurfaceRecord form)
    {
        ArgumentNullException.ThrowIfNull(form);
        var label = ToBallPatch(definition);
        form.ValidateStructure();
        if (!BallPatchSurface3d.TryCreate(ReadSpline(form), label, out var patch))
            throw new ArgumentException("The spline form cannot be certified on the ball patch's sphere.", nameof(form));
        return patch;
    }

    internal static SplineSurfaceRecord WriteSpline(BSplineSurface surface) => new(surface.DegreeU, surface.DegreeV,
        Write(surface.ControlPoints), [.. surface.KnotsU], [.. surface.KnotsV], [.. surface.Weights]);

    internal static BSplineSurface ReadSpline(SplineSurfaceRecord surface) => BSplineSurface.FromControlNet(
        surface.DegreeU, surface.DegreeV, Read(surface.Controls), surface.KnotsU.AsSpan(), surface.KnotsV.AsSpan(), surface.Weights.AsSpan());

    internal static HomogeneousBSplineSurface ReadHomogeneousSpline(HomogeneousSplineSurfaceRecord surface)
    {
        surface.ValidateStructure();
        return new(surface.DegreeU, surface.DegreeV, Read(surface.Controls), surface.KnotsU.AsSpan(), surface.KnotsV.AsSpan());
    }

    private static PlacedRevolutionSurfaceRecord WriteRevolution(PlacedRevolutionSurface3d surface)
    {
        Span<double> matrix = stackalloc double[16];
        surface.Placement.CopyRowVectorMatrixTo(matrix);
        return new(BrepConverter.WriteCurve(surface.Profile), Write(surface.AxisOrigin), Write(surface.AxisDirection),
            [.. matrix], surface.ProfileParameterFirst);
    }

    private static PlacedRevolutionSurface3d ReadRevolution(PlacedRevolutionSurfaceRecord surface)
    {
        if (surface.PlacementMatrix.IsDefault || surface.PlacementMatrix.Length != 16)
            throw new ArgumentException("A revolution placement requires sixteen matrix coefficients.", nameof(surface));
        if (surface.Profile is not (SegmentRecord or PolylineRecord or SplineCurveRecord or HomogeneousSplineCurveRecord or CircleRecord or EllipseRecord))
            throw new ArgumentException("A revolution profile must be a segment, polyline, circle, ellipse, or spline.", nameof(surface));
        return new(BrepConverter.ReadCurve(surface.Profile), Read(surface.AxisOrigin), ReadVector(surface.AxisDirection),
            Transform3d.FromRowVectorMatrix(surface.PlacementMatrix.AsSpan()), surface.ProfileParameterFirst);
    }
}
