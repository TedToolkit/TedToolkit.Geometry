// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sweep/topology_sweep/engine.rs::sweep_whole and the translational sweep start frame.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryPrepareNativeCurvedSweepScene(Vector3d displacement, Vector3d direction,
        out Brep scene, out BrepEdgeId[] outline, out bool nativeStitch, CancellationToken cancellationToken)
    {
        nativeStitch = false;
        // This producer route uses a bounded polynomial sheet with a single free-form face.
        if (_faces is not [var face] || face.Plane is not null || face.SurfaceLabel is not null ||
            !face.Surface.Weights.IsEmpty || face.Surface.IsPlanar() ||
            _shells is not [var sheet] || sheet.Faces.Length != 2 ||
            sheet.Faces[0].Face != sheet.Faces[1].Face || sheet.Faces[0].IsReversed == sheet.Faces[1].IsReversed ||
            !TryReadNativeCurvedSweepTransforms(displacement, out var toScene, out var toModel))
            return TryPrepareSweepSilhouettes(direction, out scene, out outline, cancellationToken);

        // The scene is cut in the sweep frame, then both its geometry and original
        // vertex coordinates are copied back. The two native transforms round each
        // stage's vertex coordinates before the diagonal stitch sort.
        var local = Transform(toScene, preserveTolerances: true);
        var view = new Vector3d(0, 0, 1);
        if (local.TryPrepareNativeCurvedSweepSpatialImprint(out scene, out outline, cancellationToken))
        {
            scene = scene.Transform(toModel, preserveTolerances: true);
            nativeStitch = true;
            return true;
        }
        if (!local.TryPrepareSweepSilhouettesCore(view, out scene, out outline, cancellationToken,
                orderNativeBoundaries: true) &&
            !local.TryPrepareSweepSilhouettes(view, out scene, out outline, cancellationToken))
            return false;
        scene = scene.Transform(toModel, preserveTolerances: true);
        return true;
    }

    private static bool TryReadNativeCurvedSweepTransforms(Vector3d displacement, out Transform3d toScene,
        out Transform3d toModel)
    {
        toScene = toModel = default;
        var a = Math.Abs(displacement.X);
        var b = Math.Abs(displacement.Y);
        var c = Math.Abs(displacement.Z);
        Vector3d reference = a <= b && a <= c ? new(1, 0, 0) : b <= c ? new(0, 1, 0) : new(0, 0, 1);
        if (!TryNativeUnit(displacement.Cross(reference), out var y) ||
            !TryNativeUnit(y.Cross(displacement), out var x))
            return false;

        // Axis2Placement::set_canonical keeps a unit axis within its looser initial
        // threshold. GetZAxis uses Vec3::unitize independently in each placement.
        if (!TryNativeAxis(x, out x) || !TryNativeAxis(y, out y) ||
            Math.Abs(x.Dot(y)) > 1e-12 || !TryNativeUnit(x.Cross(y), out var z))
            return false;
        var inverseX = new Vector3d(x.X, y.X, z.X);
        var inverseY = new Vector3d(x.Y, y.Y, z.Y);
        if (!TryNativeUnit(inverseX.Cross(inverseY), out var inverseZ))
            return false;

        toModel = new(default, x, y, z);
        toScene = new(default, inverseX, inverseY, inverseZ);
        return true;

        static bool TryNativeAxis(Vector3d value, out Vector3d axis)
        {
            axis = value;
            return Math.Abs(value.LengthSquared - 1) <= 1e-14 || TryNativeUnit(value, out axis);
        }

        static bool TryNativeUnit(Vector3d value, out Vector3d unit)
        {
            unit = default;
            var squared = value.LengthSquared;
            if (!(squared >= 1e-24 && double.IsFinite(squared)))
                return false;
            if (Math.Abs(squared - 1) <= 1e-24)
            {
                unit = value;
                return true;
            }
            var length = Math.Sqrt(squared);
            unit = new(value.X / length, value.Y / length, value.Z / length);
            return true;
        }
    }
}
