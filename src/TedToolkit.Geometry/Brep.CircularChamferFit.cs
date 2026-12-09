// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the unequal-offset curvature refusal and its fit margin in SolidCore's fillet executive.

namespace TedToolkit.Geometry;

/// <summary>A cylindrical support whose normal offset would pass through its axis.</summary>
/// <param name="Support">The limiting face in the source snapshot.</param>
/// <param name="RequestedOffset">The requested normal offset on that face, in model units.</param>
/// <param name="CollapseOffset">The inward offset at which the cylinder collapses, in model units.</param>
/// <param name="SuggestedScale">The common scale for both dimensions with clearance from this fold.</param>
public readonly record struct BrepChamferOffsetFold(BrepFaceId Support, double RequestedOffset, double CollapseOffset, double SuggestedScale);

public sealed partial class Brep
{
    // SolidCore reserves one thousand stored edge tolerances at an open fit limit.
    private static double GetChamferOpenFitMargin(double edgeTolerance) => 1000 * edgeTolerance;

    /// <summary>Finds a cylindrical offset fold caused by a chamfer with unequal offsets on a closed circular edge.</summary>
    /// <param name="edge">The selected closed edge.</param>
    /// <param name="firstSupport">The face used for the first dimension.</param>
    /// <param name="size">The requested chamfer dimensions.</param>
    /// <param name="fold">The limiting cylinder and a smaller common scale on success.</param>
    /// <returns>True when the request is known to fold a cylindrical support.</returns>
    /// <remarks>The scale clears the identified cylinder's curvature limit. Insertion also checks the retained trims and the rest of the solid.</remarks>
    /// <exception cref="ArgumentNullException">The size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge or face ID is invalid.</exception>
    public bool TryFindCircularChamferOffsetFold(BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size, out BrepChamferOffsetFold fold)
    {
        fold = default;
        return TryPrepareChamfer(edge, firstSupport, size, out var prepared) && TryFindCircularChamferOffsetFold(prepared, out fold);
    }

    internal bool TryFindCircularChamferOffsetFold(BrepChamferPreparation prepared, out BrepChamferOffsetFold fold)
    {
        fold = default;
        var edge = GetEdge(prepared.Edge);
        if (prepared.FirstNormalOffset == prepared.SecondNormalOffset || edge.StartVertex is null || edge.StartVertex != edge.EndVertex ||
            GetFace(prepared.FirstSupport).SurfaceLabel is not CylinderFaceLabel &&
            GetFace(prepared.SecondSupport).SurfaceLabel is not CylinderFaceLabel)
            return false;
        var uses = GetRadialEdgeUses(prepared.Edge);
        if (!TryReadChamferFaceSides(uses[0].Face, uses[1].Face, out var firstSide, out var secondSide) ||
            !TryGetEdgeUseBinormal(uses[0], edge.Interval.Midpoint, firstSide, out var a) ||
            !TryGetEdgeUseBinormal(uses[1], edge.Interval.Midpoint, secondSide, out var b))
            return false;

        var first = ReadFold(firstSide.Face, a, b);
        var second = ReadFold(secondSide.Face, b, a);
        if (first is null && second is null)
            return false;
        fold = first is { } f && (second is null || f.SuggestedScale <= second.Value.SuggestedScale) ? f : second!.Value;
        return true;

        BrepChamferOffsetFold? ReadFold(BrepFaceId faceId, BrepEdgeUseBinormal frame, BrepEdgeUseBinormal other)
        {
            var entity = GetFace(faceId);
            var offset = faceId == prepared.FirstSupport ? prepared.FirstNormalOffset : prepared.SecondNormalOffset;
            if (entity.SurfaceLabel is not CylinderFaceLabel cylinder || !(offset > cylinder.Radius) ||
                !entity.NurbsForm.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
                return null;
            var local = cylinder.Frame.ToLocal(frame.Point);
            var radial = cylinder.Frame.XAxis.Scale(local.X).Add(cylinder.Frame.YAxis.Scale(local.Y));
            var direction = frame.Binormal.Dot(other.FaceNormal);
            if (Math.Abs(direction) <= 1e-8 || frame.FaceNormal.Dot(radial) * direction >= 0)
                return null;

            var limit = cylinder.Radius / offset;
            var margin = GetChamferOpenFitMargin(edge.Tolerance) / Math.Max(prepared.FirstNormalOffset, prepared.SecondNormalOffset);
            return new(faceId, offset, cylinder.Radius, Math.Max(0, limit - margin));
        }
    }
}
