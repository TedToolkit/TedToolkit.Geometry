// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/face_surface.rs::record_face and solidcore-convert/src/brep/record.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    private static BrepRecord ScaleNativeSweepPlaneCharts(BrepRecord source)
    {
        var faces = source.Faces.ToBuilder();
        var loops = source.Loops.ToBuilder();
        for (var fi = 0; fi < faces.Count; fi++)
        {
            var face = faces[fi];
            if (face.Plane is not PlaneSurfaceRecord plane || face.ModeledDomain is not { } domain)
                continue;
            var u = new Vector3d(plane.AxisU.X, plane.AxisU.Y, plane.AxisU.Z);
            var v = new Vector3d(plane.AxisV.X, plane.AxisV.Y, plane.AxisV.Z);
            if (!u.TryGetLengthAndDirection(out var scaleU, out var axisU) || !v.TryGetLengthAndDirection(out var scaleV, out var axisV))
                throw new InvalidOperationException("A native swept plane requires a finite nonzero chart scale.");
            if (scaleU == 1 && scaleV == 1)
                continue;

            faces[fi] = face with
            {
                Plane = new PlaneSurfaceRecord(plane.Origin, new(axisU.X, axisU.Y, axisU.Z), new(axisV.X, axisV.Y, axisV.Z)),
                ModeledDomain = new FaceDomainRecord(domain.UStart * scaleU, domain.VStart * scaleV,
                    domain.UEnd * scaleU, domain.VEnd * scaleV),
            };
            foreach (var index in face.Loops)
            {
                var loop = loops[index];
                var trims = loop.Trims.ToBuilder();
                for (var ti = 0; ti < trims.Count; ti++)
                {
                    var trim = trims[ti];
                    if (trim.ParameterCurve is not SplineCurve2dRecord curve)
                        throw new InvalidOperationException("A native swept plane requires a bounded two-dimensional trim.");
                    trims[ti] = trim with { ParameterCurve = curve with
                    {
                        Controls = [.. curve.Controls.Select(point => new Coordinate2(point.X * scaleU, point.Y * scaleV))],
                    } };
                }
                loops[index] = loop with { Trims = trims.MoveToImmutable() };
            }
        }
        return source with { Faces = faces.MoveToImmutable(), Loops = loops.MoveToImmutable() };
    }
}
