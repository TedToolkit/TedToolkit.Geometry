// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Record.SolidCoreNativeBrepFile;

namespace TedToolkit.Geometry.Convert;

internal sealed partial class SolidCoreGeometryReader
{
    internal DraftedFaceSurfaceRecord ReadDraft(JsonElement draft)
    {
        Fields(draft, ["source", "outward", "neutral_origin", "neutral_normal", "pull", "angle", "net"]);
        var parameters = new SurfaceDraftRecord(Point3(Member(draft, "neutral_origin")), Point3(Member(draft, "neutral_normal")),
            Point3(Member(draft, "pull")), Scalar(Member(draft, "angle")));
        var (sourceKind, source) = ReadDraftSupport(Member(draft, "source"));
        var (netKind, net) = ReadDraftSupport(Member(draft, "net"));
        Check((sourceKind, netKind) is (BlendSupportKindRecord.Plane, BlendSupportKindRecord.Plane) or
            (BlendSupportKindRecord.Cylinder or BlendSupportKindRecord.Cone, BlendSupportKindRecord.Cone),
            "A native draft preserves the planar or conical support family.");
        return new(source, Flag(Member(draft, "outward")), parameters, net);
    }

    private (BlendSupportKindRecord Kind, DraftSupportRecord Support) ReadDraftSupport(JsonElement value)
    {
        var (kind, form) = ReadNurbsSupport(value);
        var data = FaceSpline(form);
        var spline = (BSplineSurface)SurfaceConverter.ToKernel(data);
        ISurface3d? support = kind switch
        {
            BlendSupportKindRecord.Plane => DraftedFaceSurface.ReadNativePlane(spline),
            BlendSupportKindRecord.Cylinder => spline.RecognizeAnalyticSupport(0) as CylinderSurface3d,
            BlendSupportKindRecord.Cone => spline.RecognizeAnalyticSupport(0),
            _ => null,
        };
        if (support is not (PlanarSurface3d or CylinderSurface3d or ConeSurface3d))
            throw new InvalidDataException("The native draft's analytic label cannot be rebuilt from its form.");
        return (kind, new(SurfaceConverter.ToRecord(support), data));
    }
}
