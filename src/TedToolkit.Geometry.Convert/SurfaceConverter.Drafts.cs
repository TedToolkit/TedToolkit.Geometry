// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts draft_to_record and draft_rebuild from solidcore/src/surface/procedural_blend/convert.rs.

using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

public static partial class SurfaceConverter
{
    /// <summary>Copies the neutral plane, pull direction, and angle of a surface draft.</summary>
    /// <param name="draft">The normalized draft parameters.</param>
    /// <returns>The portable draft parameters.</returns>
    /// <exception cref="ArgumentNullException">The draft is null.</exception>
    public static SurfaceDraftRecord ToRecord(SurfaceDraft draft)
    {
        ArgumentNullException.ThrowIfNull(draft);
        return new(Write(draft.NeutralPlane.Origin), Write(draft.NeutralPlane.Normal), Write(draft.PullDirection), draft.AngleRadians);
    }

    /// <summary>Reads stored draft parameters with their original direction components.</summary>
    /// <param name="draft">The portable parameters.</param>
    /// <returns>The draft parameters in kernel form.</returns>
    /// <exception cref="ArgumentNullException">The draft is null.</exception>
    /// <exception cref="ArgumentException">A parameter is nonfinite or a direction lacks unit length.</exception>
    public static SurfaceDraft ToKernel(SurfaceDraftRecord draft)
    {
        ArgumentNullException.ThrowIfNull(draft);
        return SurfaceDraft.FromStored(new(Read(draft.NeutralOrigin), ReadVector(draft.NeutralNormal)),
            ReadVector(draft.PullDirection), draft.AngleRadians);
    }

    /// <summary>Imports and certifies the SolidCore draft definition and both authored spline forms.</summary>
    /// <param name="draft">The native DraftRecord JSON object.</param>
    /// <returns>The validated portable surface record.</returns>
    /// <exception cref="InvalidDataException">The record is malformed or its net fails draft certification.</exception>
    public static DraftedFaceSurfaceRecord FromSolidCoreDraftRecord(JsonElement draft)
    {
        try
        {
            var record = new SolidCoreGeometryReader().ReadDraft(draft);
            _ = ReadDraftedFaceSurface(record);
            return record;
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException or InvalidOperationException)
        {
            throw new InvalidDataException("The native draft failed surface certification.", exception);
        }
    }

    internal static DraftedFaceSurfaceRecord WriteDraftedFaceSurface(DraftedFaceSurface draft) =>
        new(new(ToRecord(draft.OriginalSupport), WriteSpline(draft.OriginalForm)), draft.UsesOutwardNormal, ToRecord(draft.Draft),
            new(ToRecord(draft.Support), WriteSpline(draft.Form)));

    internal static DraftFaceDefinitionRecord WriteDraftFaceDefinition(DraftedFaceSurface draft) =>
        new(new(ToRecord(draft.OriginalSupport), WriteSpline(draft.OriginalForm)), draft.UsesOutwardNormal, ToRecord(draft.Draft));

    internal static BrepFace ReadDraftFaceDefinition(BrepFace face, DraftFaceDefinitionRecord record)
    {
        record.ValidateStructure();
        var source = ReadCertifiedKind(record.Source);
        return face.WithDraftedSurface(source.Form, source.Support, record.Outward, ToKernel(record.Draft));
    }

    private static DraftedFaceSurface ReadDraftedFaceSurface(DraftedFaceSurfaceRecord record)
    {
        var source = ReadCertifiedKind(record.Source);
        var net = ReadCertifiedKind(record.Net);
        return DraftedFaceSurface.FromCertifiedData(net.Form, net.Support, source.Form, source.Support, record.Outward, ToKernel(record.Draft));
    }

    private static (BSplineSurface Form, ISurface3d Support) ReadCertifiedKind(DraftSupportRecord value)
    {
        ArgumentNullException.ThrowIfNull(value);
        if (value.Support is not (PlanarSurfaceRecord or CylinderSurfaceRecord or ConeSurfaceRecord) || value.Form is null)
            throw new ArgumentException("A draft requires a spline and a plane, cylinder or cone label.", nameof(value));
        value.Form.ValidateStructure();
        return (ReadSpline(value.Form), ToKernel(value.Support));
    }
}
