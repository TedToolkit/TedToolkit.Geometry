using System.Collections.Immutable;
using System.Runtime.CompilerServices;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    // Only the exact imported record can bypass requalification of its stored native forms.
    private static readonly ConditionalWeakTable<BrepRecord, ImmutableDictionary<int, SurfaceRecord>> NativeRaySplines = new();

    // An operation can retain the immutable spline while replacing the loops or renumbering a face.
    // A transformed or rebuilt spline has a different identity and cannot inherit the old numerators.
    private static readonly ConditionalWeakTable<BSplineSurface, HomogeneousSplineSurfaceRecord> NativeRationalSplines = new();

    internal static bool MatchesNativeProjection(HomogeneousSplineSurfaceRecord raw, SplineSurfaceRecord surface)
    {
        if (raw.Controls.IsDefaultOrEmpty || surface.DegreeU != raw.DegreeU || surface.DegreeV != raw.DegreeV ||
            !raw.KnotsU.AsSpan().SequenceEqual(surface.KnotsU.AsSpan()) ||
            !raw.KnotsV.AsSpan().SequenceEqual(surface.KnotsV.AsSpan()) ||
            surface.Controls.IsDefault || surface.Controls.Length != raw.Controls.Length ||
            surface.Weights.IsDefault || surface.Weights.Length != raw.Controls.Length)
            return false;

        // Match the divisions in SolidCoreGeometryReader.FaceSpline, without reconstructing numerators.
        for (var i = 0; i < raw.Controls.Length; i++)
        {
            var (point, weight) = raw.Controls[i];
            if (!(weight > 0) || !double.IsNormal(weight) || !point.IsFinite || surface.Weights[i] != weight ||
                surface.Controls[i] != new Coordinate3(point.X / weight, point.Y / weight, point.Z / weight))
                return false;
        }
        return true;
    }

    internal static SurfaceRecord? ReadNativeRaySpline(BrepRecord record, int nativeFace) =>
        NativeRaySplines.TryGetValue(record, out var forms) && forms.TryGetValue(nativeFace, out var form) ? form : null;

    private static void RegisterNativeRaySplines(BrepRecord record, Dictionary<int, SurfaceRecord>? forms)
    {
        if (forms is { Count: > 0 })
            NativeRaySplines.Add(record, forms.ToImmutableDictionary());
    }
}
