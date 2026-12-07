using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Fills an ordered loop of portable boundary curves.</summary>
    /// <inheritdoc cref="BrepPrimitives.CreateBoundarySheet" path="/param|/returns|/remarks|/exception"/>
    public static BrepRecord CreateBoundarySheet(ReadOnlySpan<CurveRecord> curves, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToRecord(BrepPrimitives.CreateBoundarySheet(ReadSweepSection(curves), modelTolerance, cancellationToken));
    }

    /// <summary>Fills an ordered polynomial loop and returns the portable sheet and its positional certificate.</summary>
    /// <inheritdoc cref="BrepPrimitives.CreateNSidedSheet" path="/param|/returns|/exception"/>
    public static (BrepRecord Sheet, NSidedPatchCertificate Certificate) CreateNSidedSheet(ReadOnlySpan<CurveRecord> curves,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var (sheet, certificate) = BrepPrimitives.CreateNSidedSheet(ReadSweepSection(curves), modelTolerance, cancellationToken);
        return (BrepConverter.ToRecord(sheet), certificate);
    }

    /// <summary>Creates a portable ruled sheet between two boundary curves.</summary>
    /// <inheritdoc cref="BrepPrimitives.CreateRuledSheet" path="/param|/returns|/exception"/>
    public static BrepRecord CreateRuledSheet(CurveRecord first, CurveRecord last, bool reverseLast = false,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToRecord(BrepPrimitives.CreateRuledSheet(CurveConverter.ToKernel(first), CurveConverter.ToKernel(last),
            reverseLast, modelTolerance, cancellationToken));
    }
}
