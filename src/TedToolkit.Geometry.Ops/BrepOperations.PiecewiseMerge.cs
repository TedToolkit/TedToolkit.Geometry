using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Imprints and merges two portable B-reps, retaining internal interfaces.</summary>
    /// <param name="first">The receiving record.</param>
    /// <param name="second">The contributing record.</param>
    /// <param name="mergeAsSheets">Merges contributing faces separately, retaining their material when a piece encloses it.</param>
    /// <param name="tolerance">The optional positive finite model-space sewing tolerance.</param>
    /// <param name="cancellationToken">Cancels the imprint and merge stages.</param>
    /// <returns>The merged record and the separately imprinted contributing record.</returns>
    /// <inheritdoc cref="Brep.MergePiecewise" path="/remarks|/exception"/>
    public static (BrepRecord Result, BrepRecord ImprintedSecond) MergePiecewise(BrepRecord first, BrepRecord second,
        bool mergeAsSheets = false, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var a = BrepConverter.ToKernel(first, validateTopology: true);
        var b = ReferenceEquals(first, second) ? a : BrepConverter.ToKernel(second, validateTopology: true);
        var (result, imprinted) = Brep.MergePiecewise(a, b, mergeAsSheets, tolerance, cancellationToken);
        return (BrepConverter.ToRecordWithRadialUses(result), BrepConverter.ToRecordWithRadialUses(imprinted));
    }

    /// <summary>Imprints and merges two portable bodies and identifies the input face behind each output face.</summary>
    /// <param name="first">The receiving record.</param>
    /// <param name="second">The contributing record.</param>
    /// <param name="mergeAsSheets">Treats each contributing face as a separate piece.</param>
    /// <param name="tolerance">The optional positive finite model-space sewing tolerance.</param>
    /// <param name="cancellationToken">Cancels the imprint and merge stages.</param>
    /// <returns>The two output records and one input face per output face, in record order.
    /// The merged sources identify their operand; the imprinted sources index the second record.</returns>
    /// <inheritdoc cref="Brep.MergePiecewiseWithFaceSources" path="/remarks|/exception"/>
    public static (BrepRecord Result, BrepRecord ImprintedSecond, (bool FromSecond, BrepFaceId Face)[] ResultFaceSources,
        BrepFaceId[] ImprintedSecondFaceSources) MergePiecewiseWithFaceSources(BrepRecord first, BrepRecord second,
        bool mergeAsSheets = false, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var a = BrepConverter.ToKernel(first, validateTopology: true);
        var b = ReferenceEquals(first, second) ? a : BrepConverter.ToKernel(second, validateTopology: true);
        var (result, imprinted, resultSources, imprintedSources) =
            Brep.MergePiecewiseWithFaceSources(a, b, mergeAsSheets, tolerance, cancellationToken);
        return (BrepConverter.ToRecordWithRadialUses(result), BrepConverter.ToRecordWithRadialUses(imprinted),
            resultSources, imprintedSources);
    }
}
