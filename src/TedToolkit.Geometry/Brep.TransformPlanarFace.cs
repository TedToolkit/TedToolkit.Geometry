// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar support of SolidCore's transformed_face_surface in topology/brep/local_operation.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Moves one planar support of a convex solid and trims its neighbors to meet the moved support.</summary>
    /// <param name="face">The selected face in this snapshot.</param>
    /// <param name="translation">The finite displacement applied after rotation, in model units.</param>
    /// <param name="pivot">A finite point on the rotation line.</param>
    /// <param name="axis">The finite nonzero direction of the rotation line.</param>
    /// <param name="angleRadians">The signed rotation angle in radians.</param>
    /// <param name="tolerance">The positive finite modeling tolerance, or the body's tolerance.</param>
    /// <param name="cancellationToken">Cancels validation and reconstruction.</param>
    /// <returns>The result solid, or this snapshot when the motion leaves the selected support invariant.</returns>
    /// <remarks>A changed solid requires one outward convex planar cell and a one-to-one correspondence of its support
    /// faces and edges. The rebuilt cell keeps the planar charts and face mass attributes. Its vertex and edge attributes
    /// use the planar cutter's defaults, with newly assigned boundary intervals and local tolerances.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face or modeling tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The motion is invalid or the body is invalid or inward.</exception>
    /// <exception cref="NotSupportedException">The body or its planar charts are outside the supported cell geometry.</exception>
    /// <exception cref="ArithmeticException">The moved support cannot be resolved at the available precision.</exception>
    /// <exception cref="InvalidOperationException">The displaced supports fail to enclose an outward cell with the same incidence.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep TransformPlanarFace(BrepFaceId face, Vector3d translation, Point3d pivot, Vector3d axis,
        double angleRadians, double? tolerance = null, CancellationToken cancellationToken = default) =>
        TransformPlanarFaceWithSources(face, translation, pivot, axis, angleRadians, tolerance, cancellationToken).Body;

    internal (Brep Body, int[][] FaceSources, int[][] EdgeSources) TransformPlanarFaceWithSources(BrepFaceId face,
        Vector3d translation, Point3d pivot, Vector3d axis, double angleRadians, double? tolerance,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)face.Index >= (uint)_faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        var reach = tolerance ?? Tolerance;
        if (!(reach > 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!axis.TryNormalizeDirection(out var unit))
            throw new ArgumentException("The rotation direction must be finite and nonzero.", nameof(axis));
        if (!Transform3d.TryCreateRigidMotion(translation, pivot, unit, angleRadians, out var transform, angleTolerance: 0))
            throw new ArgumentException("The pivoted rotation followed by translation must be finite.");
        if (!IsManifoldSolid || GetMaterialCensus() != (1, 0))
            throw new NotSupportedException("Transforming a planar face requires one solid with a single exterior boundary.");
        if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            throw new ArgumentException("Transforming a planar face requires a valid outward solid.");

        var charts = Array.ConvertAll(_faces, item => item.Plane ??
            SurfaceParameterCurves.TryReadAffinePatch(item.Surface, relativeTolerance: 0) ??
            throw new NotSupportedException("Each face requires an authored plane or an exact affine spline."));
        var chart = charts[face.Index];
        // Test the represented displacement before adding it to the plane origin, which can round away a normal move.
        var fixesDirection = angleRadians == 0 || IsExactlyPerpendicular(chart.AxisU, axis) &&
            IsExactlyPerpendicular(chart.AxisV, axis);
        if (fixesDirection && ExactVectorAlignment.IsCoplanar(chart.AxisU, chart.AxisV, translation))
            return Unchanged();

        if (IsMotionBelowResolution(transform))
            throw new ArithmeticException("The face motion is below the surface transform's resolution.");
        var movedChart = MapPlane(transform, chart);
        if (!fixesDirection && IsExactlySamePlane(chart, movedChart))
            return Unchanged();

        var (origin, resolution) = ReadPlanarCellFrame(translation.MaximumMagnitude, reach);
        var supports = ReadPlanarFaceSupports(new bool[_faces.Length], origin, resolution, cancellationToken);
        if (!IsConvexCell(supports, origin, resolution, cancellationToken) ||
            GroupCoincidentSupports(supports, resolution) is not { } unique || unique.Length != supports.Length)
            throw new NotSupportedException("The solid requires distinct convex planar supports.");

        var held = supports[face.Index];
        var normal = movedChart.Normal;
        if (normal.Dot(MapVector(transform, held.Normal)) < 0)
            normal = normal.Scale(-1);
        var level = normal.Dot(movedChart.Origin.OffsetFrom(origin));
        var replacement = new PlanarCellSupport(normal, level, true);
        if (!double.IsFinite(level) || held.IsCoincidentWith(replacement, resolution))
            throw new ArithmeticException("The displaced planar support cannot be resolved.");
        supports[face.Index] = replacement;
        charts[face.Index] = movedChart;

        var emitted = new List<int>(supports.Length);
        var rebuilt = BrepPrimitives.BuildPlanarCell(supports, origin, 0, reach, resolution, cancellationToken,
            emitted, charts);
        if (emitted.Count != _faces.Length || rebuilt._edges.Length != _edges.Length || rebuilt._vertices.Length != _vertices.Length)
            throw new InvalidOperationException("The displaced supports do not retain the source cell incidence.");

        var lineage = new SupportOffsetLineage();
        lineage.ReadPlanar(this, rebuilt, Enumerable.Range(0, _faces.Length).ToArray(), emitted);
        var faceSources = lineage.Faces!;
        var edgeSources = lineage.Edges!;
        if (edgeSources.Any(sources => sources.Length != 1) ||
            edgeSources.Select(sources => sources[0]).Distinct().Count() != _edges.Length)
            throw new InvalidOperationException("The displaced edges do not have a one-to-one source correspondence.");
        for (var i = 0; i < faceSources.Length; i++)
            rebuilt._faces[i] = rebuilt._faces[i].WithMassAttribute(_faces[faceSources[i][0]].MassAttribute);

        if (!rebuilt.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !rebuilt.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            throw new InvalidOperationException("The displaced supports do not enclose a valid outward solid.");
        return (rebuilt, faceSources, edgeSources);

        (Brep, int[][], int[][]) Unchanged() =>
            (this, Enumerable.Range(0, _faces.Length).Select(i => new[] { i }).ToArray(),
                Enumerable.Range(0, _edges.Length).Select(i => new[] { i }).ToArray());

        static bool IsExactlyPerpendicular(Vector3d tangent, Vector3d direction) =>
            FloatingPointExpansion.TryDot(tangent, direction, out var dot) && FloatingPointExpansion.IsZero(dot);

        static bool IsMotionBelowResolution(Transform3d motion)
        {
            // Axis2Placement::is_identity compares the origin and both stored axes component by component.
            const double threshold = 1e-12;
            var x = motion.XAxis;
            var y = motion.YAxis;
            return motion.Origin.OffsetFrom(default).MaximumMagnitude <= threshold &&
                x.X >= 1 - threshold && x.X <= 1 + threshold && Math.Abs(x.Y) <= threshold && Math.Abs(x.Z) <= threshold &&
                y.Y >= 1 - threshold && y.Y <= 1 + threshold && Math.Abs(y.X) <= threshold && Math.Abs(y.Z) <= threshold;
        }

        static bool IsExactlySamePlane(PlanarSurface3d source, PlanarSurface3d moved) =>
            ExactVectorAlignment.IsCoplanar(source.AxisU, source.AxisV, moved.AxisU) &&
            ExactVectorAlignment.IsCoplanar(source.AxisU, source.AxisV, moved.AxisV) &&
            FloatingPointExpansion.TryDeterminant(source.AxisU, source.AxisV, source.Origin.OffsetFrom(default), out var before) &&
            FloatingPointExpansion.TryDeterminant(source.AxisU, source.AxisV, moved.Origin.OffsetFrom(default), out var after) &&
            FloatingPointExpansion.IsZero(FloatingPointExpansion.Subtract(after, before));
    }
}
