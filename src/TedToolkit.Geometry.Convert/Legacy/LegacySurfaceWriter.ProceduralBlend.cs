// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/geometry_write.rs::write_procedural_blend for imported plane-cylinder blends.

using static TedToolkit.Geometry.Convert.LegacyGeometryFormat;

namespace TedToolkit.Geometry.Convert;

public static partial class LegacySurfaceWriter
{
    private static void WriteProceduralBlend(LegacyDatabaseWriter writer, ProceduralBlendSurface3d blend, ulong version, int depth)
    {
        if (version != LegacyBrepFileHeader.CurrentVersion || blend.Definition is not HighOrderRoundSurface3d { Order: 2 } definition ||
            !LegacySurfaceReader.TryGetStoredPlaneCylinderBlend(blend, out var supports))
            throw new NotSupportedException("Legacy procedural blend output requires the imported plane-cylinder definition in version 42.");

        var map = blend.ParameterMap;
        writer.WriteObjectType(ProceduralBlendType);
        if (writer.IsAscii)
        {
            writer.WriteInt64(definition.Order);
            writer.Text(" "u8);
            writer.WriteFlag(map.SwapAxes);
            writer.Text(" "u8);
            writer.WriteFlag(false);
            writer.Text(" SmProceduralBlend order, swapped, has a law\n"u8);
        }
        else
        {
            writer.LongField(definition.Order);
            WriteNativeBoolean(writer, map.SwapAxes);
            WriteNativeBoolean(writer, false);
        }

        var first = definition.First.SignedOffset;
        var second = definition.Second.SignedOffset;
        writer.Reals([Math.Sign(first), Math.Sign(second), Math.Abs(first), Math.Abs(second), definition.Thumbweight ?? 2,
            blend.FormDeviationBound, map.Offset.X, map.Scale.X, map.Offset.Y, map.Scale.Y]);
        writer.Text(" SmProceduralBlend->Support\n"u8);
        WritePlane(writer, supports.Plane, version, useStoredSplineMetadata: true);
        writer.Text(" SmProceduralBlend->Support\n"u8);
        WriteRevolution(writer, supports.Cylinder, version, depth + 1, nativeBooleanOrder: true);
        writer.Text(" SmProceduralBlend->Leader\n"u8);
        LegacyCurveWriter.WriteCurve(writer, definition.Leader, version, depth + 1);
        writer.Text(" SmProceduralBlend->Seed\n"u8);
        LegacyCurveWriter.WriteParameterBoundary(writer, definition.FirstSeed, version, depth + 1);
        writer.Text(" SmProceduralBlend->Seed\n"u8);
        LegacyCurveWriter.WriteParameterBoundary(writer, definition.SecondSeed, version, depth + 1);
        WriteSpline(writer, blend.NurbsForm, version);
    }
}
