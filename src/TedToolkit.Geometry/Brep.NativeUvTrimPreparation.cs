// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Runtime.CompilerServices;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static readonly ConditionalWeakTable<ICurve3d, object> NativeSynthesizedUvTrims = new();
    private static readonly object SynthesizedUvTrim = new();
    private int[]? _nativePreparedUvTrimFaces;

    // The boxed pcurve already describes the managed boundary. Its source provenance
    // records that the native primitive starts without a UV curve on either coedge.
    internal static ICurve3d MarkNativeSynthesizedUvTrim(ICurve3d pcurve)
    {
        NativeSynthesizedUvTrims.GetValue(pcurve, static _ => SynthesizedUvTrim);
        return pcurve;
    }

    internal bool HasNativePreparedUvTrims(BrepFaceId id, BrepFace face) =>
        HasPreparedNativeUvTrimFace(id) || !HasNativeSynthesizedUvTrim(face);

    internal bool HasNativeSynthesizedUvTrimProvenance()
    {
        foreach (var face in _faces)
            if (HasNativeSynthesizedUvTrim(face))
                return true;
        return false;
    }

    private void RecordNativeUvTrimPreparation(BrepFaceId id, BrepFace face)
    {
        if (HasPreparedNativeUvTrimFace(id) || !HasNativeSynthesizedUvTrim(face))
            return;
        var prepared = LazyInitializer.EnsureInitialized(ref _nativePreparedUvTrimFaces, () => new int[_faces.Length]);
        Volatile.Write(ref prepared[id.Index], 1);
    }

    private bool HasPreparedNativeUvTrimFace(BrepFaceId id) =>
        Volatile.Read(ref _nativePreparedUvTrimFaces) is { } prepared && Volatile.Read(ref prepared[id.Index]) != 0;

    private bool HasNativeSynthesizedUvTrim(BrepFace face)
    {
        foreach (var loopId in face.Loops)
        {
            var loop = GetLoop(loopId);
            for (var i = 0; i < loop.TrimCount; i++)
                if (loop.GetTrim(i).ParameterCurve is { } curve && NativeSynthesizedUvTrims.TryGetValue(curve, out _))
                    return true;
        }
        return false;
    }
}
