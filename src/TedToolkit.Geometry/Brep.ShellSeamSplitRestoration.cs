// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts seams_back for a rejoined analytic seam split in solidcore/src/offset/shell_seams.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? TryRestoreShellSeamSplit(BrepFaceId faceId, Vector3d originalDirection,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var face = GetFace(faceId);
        var frame = face.SurfaceLabel switch
        {
            CylinderFaceLabel cylinder => (Frame3d?)cylinder.Frame,
            ConeFaceLabel cone => cone.Frame,
            _ => null,
        };
        if (frame is not { } support || !TryReadSeamBandChart(face, out var chart, out var swapped))
            return null;
        var domain = chart.ActiveSurfaceBounds;
        var slack = FaceUvRegion.ReadResolution(domain);
        try
        {
            if (ReadBandSeamParameter(chart, support, originalDirection,
                    (face.SurfaceLabel as CylinderFaceLabel)?.Radius) is not { } parameter ||
                chart.MoveClosedUSeam(parameter) is not { } turned)
                return null;

            var loops = (BrepLoop[])_loops.Clone();
            var crosses = false;
            foreach (var id in face.Loops)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!ReadBandHoleTrims(GetLoop(id), swapped, out var trims, out var angular) ||
                    angular.Length >= domain.Width - slack ||
                    !domain.U.Contains(angular.Min, slack) || !domain.U.Contains(angular.Max, slack))
                    return null;
                crosses |= angular.Min < parameter - slack && angular.Max > parameter + slack;
                var shift = angular.Max < parameter - slack ? domain.Width : 0;
                loops[id.Index] = new(Array.ConvertAll(trims, trim => ShiftHoleTrim(trim, swapped, shift)));
            }
            if (!crosses || PlaceTurnedBandFace(face, support, chart, turned, swapped, parameter, face.Loops.ToArray()) is not { } placed)
                return null;
            var faces = (BrepFace[])_faces.Clone();
            faces[faceId.Index] = placed;
            var staged = new Brep(_vertices, _edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
            var axis = swapped ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
            return staged.TryPartitionFaceAtPeriodicSeam(faceId, axis, out var restored, out _, cancellationToken) &&
                (!IsManifoldSolid || restored.IsManifoldSolid) && restored.CheckTopology(cancellationToken).Length == 0 ? restored : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
