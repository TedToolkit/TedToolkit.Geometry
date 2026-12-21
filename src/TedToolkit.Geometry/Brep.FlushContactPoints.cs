// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/flush_contact.rs in SolidCore.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Tests whether the facing planes through two centroids are back-to-back within tolerance.</summary>
    /// <param name="toolNormal">The first face's outward unit normal.</param>
    /// <param name="toolCentroid">The first face's area centroid.</param>
    /// <param name="targetNormal">The other face's outward unit normal.</param>
    /// <param name="targetCentroid">The other face's area centroid.</param>
    /// <param name="planeTolerance">The positive distance tolerance perpendicular to the second plane.</param>
    /// <returns>True when the normals are nearly opposed and the first centroid lies strictly within the second plane's tolerance.</returns>
    public static bool AreFacePlanesInFlushContact(Vector3d toolNormal, Point3d toolCentroid, Vector3d targetNormal,
        Point3d targetCentroid, double planeTolerance) =>
        toolNormal.Dot(targetNormal) < -1 + 1e-4 &&
        Math.Abs(targetNormal.Dot(toolCentroid.OffsetFrom(targetCentroid))) < planeTolerance;

    /// <summary>Finds area centroids of another body's planar faces with positive-area back-to-back overlap with this body.</summary>
    /// <param name="tool">The body whose face centroids are reported.</param>
    /// <returns>Up to eight qualifying centroids in tool face order. An unusable body extent yields an empty array.</returns>
    /// <remarks>Faces smaller than 1e-4 square model units are skipped. The plane tolerance is the larger of 1e-3
    /// and 1e-4 times the larger body diagonal. Both diagonals must be positive and less than 1e7. The test uses
    /// normals, the centroid-to-plane distance, and strict overlap of the trimmed faces. Edge and vertex contacts are excluded.</remarks>
    /// <exception cref="ArgumentNullException">The tool is null.</exception>
    public Point3d[] FindFlushContactPoints(Brep tool)
    {
        ArgumentNullException.ThrowIfNull(tool);
        if (ReadFlushContactSpan() is not { } targetSpan || tool.ReadFlushContactSpan() is not { } toolSpan)
            return [];
        var tolerance = Math.Max(.001, Math.Max(targetSpan, toolSpan) * 1e-4);
        var targetFaces = ReadFlushContactFaces().ToArray();
        var points = new List<Point3d>(8);
        foreach (var face in tool.ReadFlushContactFaces())
        {
            if (!targetFaces.Any(other => AreFacePlanesInFlushContact(face.Normal, face.Centroid, other.Normal, other.Centroid, tolerance) &&
                    DoFlushFacesOverlap(face, other, tolerance)))
                continue;
            points.Add(face.Centroid);
            if (points.Count == 8)
                break;
        }
        return points.ToArray();
    }

    private double? ReadFlushContactSpan()
    {
        try
        {
            var extent = GetBounds(BrepBoundsMode.Tight);
            var span = extent.Size.Length;
            return extent.IsValid && span > 0 && span < 1e7 ? span : null;
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    private IEnumerable<FlushPlanarFace> ReadFlushContactFaces()
    {
        var exterior = ReadExteriorContactSides();
        var preparation = PrepareRayQueries();
        for (var i = 0; i < _faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var contact = ReadPlanarFace(id);
            if (contact is not null)
                yield return contact;
        }

        FlushPlanarFace? ReadPlanarFace(BrepFaceId id)
        {
            try
            {
                if (ReadContactFaceFrame(id, exterior) is not { } frame)
                    return null;
                var measure = new FaceIntegration(this, GetFace(id), 1e-8, FaceIntegral.AreaCentroid,
                    recoverTrim: (loop, index, trim) => preparation.ReadTrim(id, loop, index, trim)).MeasureArea();
                if (double.IsFinite(measure.Area) && measure.Area >= 1e-4 && measure.Centroid.IsFinite)
                {
                    var bounds = GetFaceBounds(id, BrepBoundsMode.Tight);
                    if (bounds.IsValid)
                        return new(this, id, frame.Normal, measure.Centroid, bounds, preparation);
                }
            }
            catch (ArithmeticException)
            {
                // A face without a usable normal or centroid contributes no contact.
            }
            return null;
        }
    }
}
