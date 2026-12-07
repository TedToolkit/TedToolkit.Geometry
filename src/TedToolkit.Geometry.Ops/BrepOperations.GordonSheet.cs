using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Creates a portable sheet from a certified Gordon curve network.</summary>
    /// <inheritdoc cref="BrepPrimitives.CreateGordonSheet" path="/param|/returns|/exception"/>
    public static (BrepRecord Sheet, double DeviationBound) CreateGordonSheet(ReadOnlySpan<CurveRecord> curvesAlongU,
        ReadOnlySpan<CurveRecord> curvesAlongV, double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var (sheet, bound) = BrepPrimitives.CreateGordonSheet(ReadSweepSection(curvesAlongU), ReadSweepSection(curvesAlongV),
            modelTolerance, cancellationToken);
        return (BrepConverter.ToRecord(sheet), bound);
    }
}
