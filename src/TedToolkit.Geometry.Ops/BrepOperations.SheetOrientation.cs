using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Reverses the orientation of a portable B-rep's open face shells.</summary>
    /// <param name="sheet">The portable sheet, optionally with wire or vertex shells.</param>
    /// <returns>The turned sheet with its spatial edge indices at the same positions.</returns>
    /// <exception cref="ArgumentException">The record is invalid.</exception>
    /// <exception cref="InvalidOperationException">The record contains a closed shell.</exception>
    public static BrepRecord ReverseSheetOrientation(BrepRecord sheet) =>
        BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(sheet, validateTopology: true).ReverseSheetOrientation());
}
