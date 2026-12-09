// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts slab_is_prism in solidcore/src/blend/run_out.rs and face_straying in prism/measure.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Checks whether the faces of a blend's backing slab can be carried along its normal.</summary>
    /// <param name="frame">The slab frame with its Z axis in the direction of extension.</param>
    /// <param name="lowerLevel">The lower slab plane's signed Z coordinate in model units.</param>
    /// <param name="upperLevel">The upper slab plane's signed Z coordinate in model units.</param>
    /// <param name="cancellationToken">Cancels the face checks.</param>
    /// <returns>True when the snapshot has faces and every face is a supported wall or a cap at one supplied level.</returns>
    /// <remarks>The snapshot represents the already clipped slab. Wall deviation uses half the body tolerance,
    /// while the cap tests use the body tolerance. The levels must be finite and increasing.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool IsBlendBackingSlabPrismatic(Frame3d frame, double lowerLevel, double upperLevel,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (Faces.IsEmpty || !frame.Origin.IsFinite || frame.CheckAxes() != FrameAxisIssues.None ||
            !(lowerLevel < upperLevel && double.IsFinite(lowerLevel) && double.IsFinite(upperLevel)))
            return false;

        var normal = frame.ZAxis;
        var approximation = Tolerance * .5;
        for (var i = 0; i < Faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = Faces[i];
            try
            {
                var bounds = GetFaceBounds(new(i), BrepBoundsMode.Tight, approximation);
                var size = bounds.Size.Length;
                if (!bounds.IsValid || !double.IsFinite(size))
                    return false;
                var formError = face.ProceduralBlend?.FormDeviationBound ?? face.OffsetDefinition?.FormDeviationBound ??
                    face.ProceduralSweep?.FormDeviationBound ?? 0;
                var isPlanar = TryGetPrismPlane(face, out var plane, out var deviation);
                var planeNormal = plane.ZAxis;
                if (!isPlanar && face.Surface.IsPlanar(out var fitted, out deviation, approximation))
                {
                    isPlanar = true;
                    planeNormal = fitted.Normal;
                }
                var wallError = isPlanar
                    ? SlabPlaneWallDeviation(planeNormal, normal, size) + 2 * deviation
                    : SlabSplineWallDeviation(face, normal, size);
                if (wallError + formError <= approximation)
                    continue;
                if (!isPlanar || !(deviation + formError <= approximation) ||
                    !(planeNormal.Cross(normal).Length * size <= Tolerance) ||
                    !IsBlendSlabCapAtEitherLevel(face, frame, lowerLevel, upperLevel))
                    return false;
            }
            catch (Exception e) when (IsPrismRefusal(e))
            {
                return false;
            }
        }
        return true;
    }

    private bool IsBlendSlabCapAtEitherLevel(BrepFace face, Frame3d frame, double lower, double upper)
    {
        var atLower = true;
        var atUpper = true;
        foreach (var vertex in GetFaceBoundary(face).Vertices)
        {
            var level = frame.ToLocal(GetVertex(vertex).Point).Z;
            atLower &= Math.Abs(level - lower) <= Tolerance;
            atUpper &= Math.Abs(level - upper) <= Tolerance;
            if (!atLower && !atUpper)
                return false;
        }
        return true;
    }

    private static double SlabPlaneWallDeviation(Vector3d planeNormal, Vector3d slabNormal, double size)
    {
        var roundoff = 1024 * PrismRoundoff * (1 + Math.Abs(planeNormal.X * slabNormal.X) +
            Math.Abs(planeNormal.Y * slabNormal.Y) + Math.Abs(planeNormal.Z * slabNormal.Z));
        return 2 * size * (Math.Abs(planeNormal.Dot(slabNormal)) + roundoff);
    }

    private static double SlabSplineWallDeviation(BrepFace face, Vector3d direction, double size)
    {
        var surface = face.Surface;
        var cylinder = ReadAnalyticFootSupport(face)?.Surface as CylinderSurface3d ??
            surface.RecognizeAnalyticSupport(0) as CylinderSurface3d;
        if (cylinder is not null)
            return 4 * size * (cylinder.Frame.ZAxis.Cross(direction).Length + 1024 * PrismRoundoff);
        var points = surface.ControlPoints;
        var weights = surface.Weights;
        if (points.Length > 16_384 || surface.ControlPointCountU < 2 || surface.ControlPointCountV < 2)
            return double.PositiveInfinity;

        var maximumWeight = 1d;
        var minimumWeight = 1d;
        if (!weights.IsEmpty)
        {
            maximumWeight = 0;
            minimumWeight = double.PositiveInfinity;
            foreach (var weight in weights)
            {
                maximumWeight = Math.Max(maximumWeight, weight);
                minimumWeight = Math.Min(minimumWeight, weight);
            }
        }
        var weightRatio = minimumWeight / maximumWeight;
        if (!(weightRatio >= 1e-6))
            return double.PositiveInfinity;
        var magnitude = 1d;
        foreach (var point in points)
            magnitude = Math.Max(magnitude, point.OffsetFrom(default).Length);
        if (!double.IsFinite(magnitude))
            return double.PositiveInfinity;

        var countU = surface.ControlPointCountU;
        var countV = surface.ControlPointCountV;
        var alongV = SlabNetWallDeviation(points, weights, countU, countV, countV, 1,
            maximumWeight, weightRatio, magnitude, direction);
        var alongU = SlabNetWallDeviation(points, weights, countV, countU, 1, countV,
            maximumWeight, weightRatio, magnitude, direction);
        return Math.Min(alongV, alongU);
    }

    private static double SlabNetWallDeviation(ReadOnlySpan<Point3d> controls, ReadOnlySpan<double> weights,
        int rows, int columns, int rowStride, int columnStride, double maximumWeight, double minimumWeightRatio,
        double magnitude, Vector3d direction)
    {
        var sideways = 0d;
        var rankError = 0d;
        var referenceWeight = weights.IsEmpty ? 1 : weights[0] / maximumWeight;
        for (var row = 0; row < rows; row++)
        {
            var rowStart = row * rowStride;
            var baseline = controls[rowStart];
            var rowWeight = weights.IsEmpty ? 1 : weights[rowStart] / maximumWeight;
            for (var column = 1; column < columns; column++)
            {
                var offset = column * columnStride;
                var index = rowStart + offset;
                sideways = Math.Max(sideways, controls[index].OffsetFrom(baseline).Cross(direction).Length);
                if (weights.IsEmpty)
                    continue;
                var lhs = weights[index] / maximumWeight * referenceWeight;
                var rhs = weights[offset] / maximumWeight * rowWeight;
                rankError = Math.Max(rankError, Math.Abs(lhs - rhs));
            }
        }
        // Rank-one weights preserve the reference row's rational coefficients as the surface runs along the slab.
        return 2 * sideways + magnitude * (8 * rankError + 2048 * PrismRoundoff) /
            (minimumWeightRatio * minimumWeightRatio);
    }
}
