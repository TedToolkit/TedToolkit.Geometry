// Adapts procedural blend conversion in SolidCore's surface/procedural_blend/convert.rs. See NOTICE.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class SurfaceConverter
{
    private static ProceduralBlendSurfaceRecord WriteProceduralBlend(ProceduralBlendSurface3d surface)
    {
        return new(WriteBlendDefinition(surface.Definition), WriteSpline(surface.NurbsForm), surface.FormDeviationBound,
            WriteBlendMap(surface.ParameterMap)) { HasSectionContinuation = surface.HasSectionContinuation };
    }

    internal static ProceduralBlendMapRecord WriteBlendMap(ProceduralBlendParameterMap map) =>
        new(new(map.Offset.X, map.Offset.Y), new(map.Scale.X, map.Scale.Y), map.SwapAxes);

    internal static ProceduralBlendParameterMap ReadBlendMap(ProceduralBlendMapRecord map) =>
        new(new(map.Offset.X, map.Offset.Y), new(map.Scale.X, map.Scale.Y), map.SwapAxes);

    internal static ProceduralBlendDefinitionRecord WriteBlendDefinition(ProceduralBlendDefinition3d definition)
    {
        var first = WriteBlendSupport(definition.First, definition.FirstSeed);
        var second = WriteBlendSupport(definition.Second, definition.SecondSeed);
        var leader = BrepConverter.WriteCurve(definition.Leader);
        var tolerance = definition.Tolerance;
        return definition switch
        {
            ChamferSurface3d chamfer => new(first, second, leader, 0, tolerance, Chamfer: BrepConverter.WriteChamfer(chamfer.Sizes)),
            CircularRoundSurface3d circle => new(first, second, leader, 1, tolerance,
                circle.RadiusLaw is { } law ? (SplineCurveRecord)BrepConverter.WriteCurve(law) : null),
            HighOrderRoundSurface3d round => new(first, second, leader, round.Order, tolerance, Thumbweight: round.Thumbweight),
            _ => throw new NotSupportedException($"Unsupported procedural definition {definition.GetType().Name}."),
        };
    }

    private static ProceduralBlendSupportRecord WriteBlendSupport(RollingBallSupport support, ICurve2d seed)
    {
        var parameters = UvCurveConverter.ToRecord(seed);
        return support.Surface is BallPatchSurface3d ball
            ? new(WriteSpline(ball.Spline), parameters, support.SignedOffset, ToRecord(ball.Label))
            : new(ToRecord(support.Surface), parameters, support.SignedOffset)
            {
                SplineKind = (ProceduralBlendSupportKindRecord)support.SplineKind,
                ExtrusionAlongU = support.SplineKind == RollingBallSplineKind.Extrusion &&
                    (support.ContinuedSides & SurfaceBoundarySides.MinimumU) != 0,
            };
    }

    private static ProceduralBlendSurface3d ReadProceduralBlend(ProceduralBlendSurfaceRecord surface)
    {
        surface.ValidateStructure();
        return new(BuildBlendDefinition(surface.Definition), ReadSpline(surface.Form), surface.FormDeviationBound,
            ReadBlendMap(surface.Map), surface.HasSectionContinuation);
    }

    private static ProceduralBlendDefinition3d ReadBlendDefinition(ProceduralBlendDefinitionRecord definition)
    {
        definition.ValidateStructure();
        return BuildBlendDefinition(definition);
    }

    internal static ProceduralBlendDefinition3d BuildBlendDefinition(ProceduralBlendDefinitionRecord definition)
    {
        var first = ReadBlendSupport(definition.First);
        var second = ReadBlendSupport(definition.Second);
        var firstSeed = UvCurveConverter.ReadCurve(definition.First.Seed);
        var secondSeed = UvCurveConverter.ReadCurve(definition.Second.Seed);
        var leader = BrepConverter.ReadCurve(definition.Leader);
        var tolerance = definition.StationTolerance;
        if (definition.Chamfer is { } chamfer)
        {
            var sizes = BrepConverter.ReadChamfer(chamfer);
            if (!sizes.MatchesNormalOffsets(first.SignedOffset, second.SignedOffset))
                throw new ArgumentException("The stored chamfer offsets disagree with its sizes.", nameof(definition));
            var domain = ExactRoundBuilder.ReadRoundDefinitionDomain(first, second, leader, firstSeed, secondSeed);
            return new ChamferSurface3d(first, second, leader, firstSeed, secondSeed, sizes, domain, tolerance);
        }
        if (definition.SectionOrder == 1)
        {
            var law = definition.RadiusLaw is { } radius ? (BSplineCurve)BrepConverter.ReadCurve(radius) : null;
            return ExactRoundBuilder.CreateCircularRoundSurface(first, second, leader, firstSeed, secondSeed, law, tolerance);
        }
        return ExactRoundBuilder.CreateHighOrderRoundSurface(first, second, leader, firstSeed, secondSeed,
            definition.SectionOrder, definition.Thumbweight, tolerance);
    }

    private static RollingBallSupport ReadBlendSupport(ProceduralBlendSupportRecord support)
    {
        var surface = support.BallPatch is { } ball
            ? ToBallPatch(ball, (SplineSurfaceRecord)support.Surface)
            : ToKernel(support.Surface);
        return support.SplineKind == ProceduralBlendSupportKindRecord.Free
            ? new(surface, support.SignedOffset)
            : RollingBallSupport.FromSplineForm((BSplineSurface)surface, support.SignedOffset, (RollingBallSplineKind)support.SplineKind,
                support.ExtrusionAlongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V);
    }

}
