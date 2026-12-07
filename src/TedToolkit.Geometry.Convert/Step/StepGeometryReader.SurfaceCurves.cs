using System.Collections.Concurrent;
using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private readonly ConcurrentDictionary<ulong, ISurface3d> _surfaces = new();
    private readonly ConcurrentDictionary<(ulong Curve, Vector2d Scale), ICurve3d> _parameterCurves = new();

    /// <summary>Reads a PCURVE entity using the parameter units of its referenced surface.</summary>
    /// <param name="id">The PCURVE instance ID.</param>
    /// <returns>The planar evaluator and its associated surface.</returns>
    /// <exception cref="StepGeometryException">A required entity is malformed or missing.</exception>
    /// <exception cref="NotSupportedException">The surface or parameter curve kind is unsupported.</exception>
    public StepParameterCurve ReadParameterCurve(ulong id) =>
        ConvertParameterCurve(ReadData(() => _geometryRecords.ReadParameterCurve(id)), 0);

    private StepParameterCurve ConvertParameterCurve(StepParameterCurveRecord record, int depth)
    {
        var surface = ReadSurface(record.SurfaceId, depth);
        var scale = new Vector2d(record.ParameterUnits.X, record.ParameterUnits.Y);
        var planar = _parameterCurves.GetOrAdd((record.CurveId, scale),
            static (key, state) => state.Reader.ReadCurve(key.Curve, null, state.Depth, key.Scale), (Reader: this, Depth: depth));
        return new(record.SurfaceId, surface, planar);
    }

    private StepSurfaceCurve ReadSurfaceCurve(StepEntity entity, ParameterInterval? openConicInterval, int depth)
    {
        var record = ReadData(() => _geometryRecords.ReadSurfaceCurve(entity.Id));
        var spatial = ReadCurve(record.SpatialCurveId, openConicInterval, depth + 1);
        var associated = ImmutableArray.CreateBuilder<StepSurfaceAssociation>(record.Associations.Length);
        foreach (var association in record.Associations)
        {
            associated.Add(association switch
            {
                StepSurfaceAssociationRecord.ParameterCurve parameter => ConvertParameterCurve(parameter.Definition, depth + 1),
                StepSurfaceAssociationRecord.Surface surface => new StepSurfaceAssociation(surface.SurfaceId,
                    ReadSurface(surface.SurfaceId, depth + 1)),
                _ => throw new NotSupportedException(),
            });
        }
        var kind = record.Kind switch
        {
            StepAssociatedCurveKind.Seam => StepSurfaceCurveKind.Seam,
            StepAssociatedCurveKind.Intersection => StepSurfaceCurveKind.Intersection,
            StepAssociatedCurveKind.BoundedSurface => StepSurfaceCurveKind.BoundedSurface,
            _ => StepSurfaceCurveKind.Surface,
        };
        var preferred = record.Preference switch
        {
            StepPreferredCurveRepresentation.FirstParameterCurve => StepCurveRepresentation.FirstParameterCurve,
            StepPreferredCurveRepresentation.SecondParameterCurve => StepCurveRepresentation.SecondParameterCurve,
            _ => StepCurveRepresentation.Curve3d,
        };
        return new(spatial, kind, preferred, associated.MoveToImmutable());
    }
}
