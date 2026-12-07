// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable face selection and loft_to_point in solidcore-ops/src/sweep.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Creates a portable pyramid from an ordered polygonal section and an apex off its plane.</summary>
    /// <param name="section">The base segments in traversal order.</param>
    /// <param name="apex">The apex in model coordinates.</param>
    /// <returns>The manifold solid with its base and one triangular face for each base segment.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateLoftToPoint" path="/exception"/>
    public static BrepRecord LoftToPoint(ReadOnlySpan<SegmentRecord> section, Point3d apex)
    {
        var segments = new LineSegment3d[section.Length];
        for (var i = 0; i < segments.Length; i++)
        {
            var segment = section[i];
            ArgumentNullException.ThrowIfNull(segment);
            segments[i] = new(new(segment.Start.X, segment.Start.Y, segment.Start.Z), new(segment.End.X, segment.End.Y, segment.End.Z));
        }
        return BrepConverter.ToRecord(BrepPrimitives.CreateLoftToPoint(segments, apex));
    }

    /// <summary>Creates a portable loft from a planar curve loop to a tangent apex.</summary>
    /// <param name="section">The bounded portable boundary curves in closed-loop traversal order.</param>
    /// <param name="apex">The finite point above or below the section plane.</param>
    /// <param name="cancellationToken">Cancels preparation and sewing.</param>
    /// <returns>The closed body with its planar base and rational walls.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateTangentLoftToPoint" path="/exception"/>
    public static BrepRecord LoftToPointTangent(ReadOnlySpan<CurveRecord> section, Point3d apex,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateTangentLoftToPoint(ReadSweepSection(section), apex, cancellationToken));

    /// <summary>Creates a portable solid with straight rulings from the section to its apex.</summary>
    /// <param name="section">The bounded portable boundary curves in closed-loop traversal order.</param>
    /// <param name="apex">The finite point above or below the section plane.</param>
    /// <param name="cancellationToken">Cancels preparation and sewing.</param>
    /// <returns>The closed body with planar or ruled walls for the respective section pieces.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateRuledLoftToPoint" path="/exception"/>
    public static BrepRecord LoftToPointRuled(ReadOnlySpan<CurveRecord> section, Point3d apex,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateRuledLoftToPoint(ReadSweepSection(section), apex, cancellationToken));

    /// <summary>Creates a portable loft through section curves at explicit sites and closes it at an apex.</summary>
    /// <param name="sections">Corresponding portable curves at each station, with a planar base section.</param>
    /// <param name="apex">The finite point above or below the base plane.</param>
    /// <param name="sectionParameters">The increasing section and apex sites from zero to one.</param>
    /// <param name="cancellationToken">Cancels conversion and sewing.</param>
    /// <returns>The closed body with a planar base and interpolated walls.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateLoftToPointThrough" path="/exception"/>
    public static BrepRecord LoftToPointThrough(ReadOnlySpan<ImmutableArray<CurveRecord>> sections, Point3d apex,
        ReadOnlySpan<double> sectionParameters, CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateLoftToPointThrough(ReadLoftRecords(sections, cancellationToken), apex,
            sectionParameters, cancellationToken));

    /// <summary>Returns the portable spline sections attributed to an indexed record face.</summary>
    /// <param name="body">The portable body that owns the face.</param>
    /// <param name="face">The face ID in the input record.</param>
    /// <param name="plane">The cutting plane.</param>
    /// <param name="tolerance">The model-space tolerance in the range [1e-9, 1e3).</param>
    /// <param name="cancellationToken">Cancels conversion and sectioning.</param>
    /// <returns>The bounded sections, or an empty array when the face contributes none.</returns>
    /// <inheritdoc cref="Brep.GetFacePlaneSections" path="/exception"/>
    public static SplineCurveRecord[] GetFacePlaneSections(BrepRecord body, BrepFaceId face, Plane3d plane,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return Array.ConvertAll(BrepConverter.ToKernel(body, validateTopology: true)
            .GetFacePlaneSections(face, plane, tolerance, cancellationToken), PackFaceSweepSpline);
    }

    /// <summary>Projects portable curves along parallel lines and clips their images to an indexed record face.</summary>
    /// <param name="body">The portable body that owns the face.</param>
    /// <param name="face">The face ID in the input record.</param>
    /// <param name="curves">The bounded source curves in processing order.</param>
    /// <param name="direction">The projection direction, with a search in both senses.</param>
    /// <param name="tolerance">The model-space tolerance in the range [1e-9, 1e3).</param>
    /// <param name="cancellationToken">Cancels conversion and projection.</param>
    /// <returns>The bounded images, or an empty array when there are none.</returns>
    /// <inheritdoc cref="Brep.ProjectCurvesOnFace" path="/exception"/>
    public static SplineCurveRecord[] ProjectCurvesOnFace(BrepRecord body, BrepFaceId face, ReadOnlySpan<CurveRecord> curves,
        Vector3d direction, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return Array.ConvertAll(BrepConverter.ToKernel(body, validateTopology: true)
            .ProjectCurvesOnFace(face, ReadSweepSection(curves), direction, tolerance, cancellationToken), PackFaceSweepSpline);
    }

    /// <summary>Drops portable curves normally onto the parameter rectangle of an indexed record face.</summary>
    /// <param name="body">The portable body that owns the face.</param>
    /// <param name="face">The face ID in the input record.</param>
    /// <param name="curves">The bounded source curves in processing order.</param>
    /// <param name="tolerance">The model-space tolerance in the range [1e-9, 1e3).</param>
    /// <param name="cancellationToken">Cancels conversion and the processing of subsequent pieces.</param>
    /// <returns>The bounded spatial splines in the input curve order.</returns>
    /// <inheritdoc cref="Brep.DropCurvesOnFace" path="/remarks|/exception"/>
    public static SplineCurveRecord[] DropCurvesOnFace(BrepRecord body, BrepFaceId face, ReadOnlySpan<CurveRecord> curves,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return Array.ConvertAll(BrepConverter.ToKernel(body, validateTopology: true)
            .DropCurvesOnFace(face, ReadSweepSection(curves), tolerance, cancellationToken), PackFaceSweepSpline);
    }

    private static SplineCurveRecord PackFaceSweepSpline(BSplineCurve curve) => (SplineCurveRecord)CurveConverter.ToRecord(curve);
}
