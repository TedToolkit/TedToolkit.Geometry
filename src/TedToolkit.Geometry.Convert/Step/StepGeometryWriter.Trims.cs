// Adapts trimmed and offset geometry output in SolidCore's solidcore-step/src/write.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryWriter
{
    private ulong AddTrimmedCurve(StepTrimmedCurve trim, int depth, bool planar)
    {
        var basis = AddCurve(trim.Basis, depth + 1, planar);
        return AddTrimmedCurve(basis, TrimSelections(trim.Trim1, planar), TrimSelections(trim.Trim2, planar), trim.SenseAgreement, trim.Preference);
    }

    private ulong AddTrimmedCurve(ulong basis, List first, List second, bool sameSense, StepTrimPreference preference) =>
        _writer.AddShared("TRIMMED_CURVE", Unnamed, new Reference(basis), first, second, Flag(sameSense), new Enumeration(preference switch
        {
            StepTrimPreference.Cartesian => "CARTESIAN",
            StepTrimPreference.Parameter => "PARAMETER",
            _ => "UNSPECIFIED",
        }));

    private List TrimSelections(ImmutableArray<StepTrimSelection> selections, bool planar)
    {
        var items = ImmutableArray.CreateBuilder<StepParameter>(selections.Length);
        foreach (var selection in selections)
            items.Add(selection switch
            {
                StepTrimSelection.Cartesian cartesian => new Reference(AddPoint(cartesian.Point, planar)),
                StepTrimSelection.Parameter parameter => ParameterValue(parameter.Value),
                _ => throw new NotSupportedException("The curve has an unsupported STEP trim selection."),
            });
        return new(items.MoveToImmutable());
    }

    private static Typed ParameterValue(double value) => new("PARAMETER_VALUE", [new Real(value)]);

    private ulong AddRectangularTrim(StepRectangularTrimmedSurface rectangle, int depth, out StepSurfaceParameterMap map)
    {
        var basis = AddSurface(rectangle.Basis, depth + 1, out map);
        if (!map.UsesOriginalDirections)
            throw new NotSupportedException("The rectangular trim requires a change of STEP surface coordinates.");
        var first = rectangle.FirstCorner.Along(map.Offset, 1);
        var second = rectangle.SecondCorner.Along(map.Offset, 1);
        return _writer.AddShared("RECTANGULAR_TRIMMED_SURFACE", Unnamed, new Reference(basis),
            new Real(first.X), new Real(second.X), new Real(first.Y), new Real(second.Y), Flag(rectangle.USense), Flag(rectangle.VSense));
    }

    private ulong AddCurveOffset(ulong basis, Vector3d direction, double distance, bool? selfIntersects) =>
        _writer.AddShared("OFFSET_CURVE_3D", Unnamed, new Reference(basis), new Real(distance), Logical(selfIntersects),
            new Reference(AddDirection(direction)));

    private ulong AddKernelCurveOffset(OffsetCurve3d offset, int depth)
    {
        if (offset.SourceInterval != offset.Domain)
            throw new NotSupportedException("The offset parameter interval is shifted relative to its source interval.");
        var source = offset.SourceCurve;
        var needsTrim = offset.IsReversed || offset.DomainStart != source.DomainStart || offset.DomainEnd != source.DomainEnd;
        var basis = AddCurve(source, depth + (needsTrim ? 2 : 1));
        var id = AddCurveOffset(basis, offset.Normal, offset.Distance, null);
        if (!needsTrim)
            return id;

        // The offset uses the original traversal for its side. Direct the trim of the completed offset.
        var first = offset.IsReversed ? offset.DomainEnd : offset.DomainStart;
        var last = offset.IsReversed ? offset.DomainStart : offset.DomainEnd;
        return AddTrimmedCurve(id, new([ParameterValue(first)]), new([ParameterValue(last)]), !offset.IsReversed, StepTrimPreference.Parameter);
    }

    private ulong AddSurfaceOffset(ISurface3d basis, double distance, bool? selfIntersects, int depth, out StepSurfaceParameterMap map)
    {
        var id = AddSurface(basis, depth + 1, out map);
        return _writer.AddShared("OFFSET_SURFACE", Unnamed, new Reference(id),
            new Real(map.Determinant < 0 ? -distance : distance), Logical(selfIntersects));
    }

    private static Enumeration Logical(bool? value) => value is bool flag ? Flag(flag) : Unknown;
}
