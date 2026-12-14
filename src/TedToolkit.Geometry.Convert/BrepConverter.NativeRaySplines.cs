using System.Collections.Immutable;
using System.Runtime.CompilerServices;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    // The native form belongs to the exact imported record, not a clone, kernel export, or portable JSON record.
    private static readonly ConditionalWeakTable<BrepRecord, ImmutableDictionary<int, SurfaceRecord>> NativeRaySplines = new();

    internal static SurfaceRecord? ReadNativeRaySpline(BrepRecord record, int nativeFace) =>
        NativeRaySplines.TryGetValue(record, out var forms) && forms.TryGetValue(nativeFace, out var form) ? form : null;

    private static void RegisterNativeRaySplines(BrepRecord record, Dictionary<int, SurfaceRecord>? forms)
    {
        if (forms is { Count: > 0 })
            NativeRaySplines.Add(record, forms.ToImmutableDictionary());
    }
}
