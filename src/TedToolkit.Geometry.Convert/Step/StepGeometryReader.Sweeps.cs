// Adapts STEP swept and offset entity input in SolidCore's solidcore-step/src/read.rs. See NOTICE.

using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private PlacedRevolutionSurface3d ReadRevolvedSurface(StepEntity entity, int depth)
    {
        var record = ReadData(() => _geometryRecords.ReadRevolution(entity.Id));
        var profile = SpatialBasis(ReadCurve(record.ProfileId, null, depth + 1));
        var axis = BuildAxis(record.AxisId, record.Axis);
        return new(profile, axis.Origin, axis.Direction, Transform3d.Identity);
    }

    private LinearExtrusionSurface3d ReadExtrudedSurface(StepEntity entity, int depth)
    {
        var record = ReadData(() => _geometryRecords.ReadExtrusion(entity.Id));
        var profile = SpatialBasis(ReadCurve(record.ProfileId, null, depth + 1));
        return new(profile, BuildVector(record.VectorId, record.Vector, parameterSpace: false));
    }

    private StepOffsetSurface ReadOffsetSurface(StepEntity entity, int depth)
    {
        var record = ReadData(() => _geometryRecords.ReadOffsetSurface(entity.Id));
        var basis = ReadSurface(record.BasisId, depth + 1);
        var geometry = basis;
        while (geometry is StepRectangularTrimmedSurface trimmed)
            geometry = trimmed.Basis;
        if (geometry is StepOffsetSurface offset)
            geometry = offset.Geometry;
        // The kernel offset uses the unwrapped chart's normal. Keep the authored sign for
        // round trips and for face assembly, where the mapped basis can reverse again.
        var distance = StepRectangularTrimmedSurface.ReversesNormal(basis) ? -record.Distance : record.Distance;
        return new(basis, SelfIntersection(record.SelfIntersecting), record.Distance, new(geometry, distance));
    }

    private StepOffsetCurve ReadOffsetCurve(StepEntity entity, ParameterInterval? openConicInterval, int depth)
    {
        var record = ReadData(() => _geometryRecords.ReadOffsetCurve(entity.Id));
        var basis = ReadCurve(record.BasisId, openConicInterval, depth + 1);
        var distance = record.Distance;
        var flag = SelfIntersection(record.SelfIntersecting);
        var reference = BuildDirection(record.DirectionId, record.ReferenceDirection);
        var evaluator = SpatialBasis(basis);
        if (evaluator is StepOffsetCurve offset)
            evaluator = offset.Geometry;

        if (distance == 0)
            return new(basis, reference, distance, flag, evaluator);
        if (evaluator is Line3d line)
        {
            if (!line.Direction.TryNormalizeDirection(out var tangent) ||
                !tangent.Cross(reference).TryNormalizeDirection(out var normal))
                throw new StepGeometryException(entity.Id, "The offset line is parallel to its reference direction.");
            var origin = line.Origin.Along(normal, distance);
            if (!origin.IsFinite)
                throw new StepGeometryException(entity.Id, "The offset line's origin exceeds the finite range.");
            return new(basis, reference, distance, flag, new Line3d(origin, line.Direction));
        }
        if (!(evaluator.DomainEnd > evaluator.DomainStart && double.IsFinite(evaluator.DomainEnd - evaluator.DomainStart)))
            throw new NotSupportedException($"STEP instance #{entity.Id} requires a bounded nonline offset basis.");
        return new(basis, reference, distance, flag, new OffsetCurve3d(evaluator, reference, distance));
    }

    private static bool? SelfIntersection(StepLogical flag) => flag switch
    {
        StepLogical.True => true,
        StepLogical.False => false,
        _ => null,
    };
}
