// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/morph.rs::morph_by_surface and reference-face setup in deform/brep.rs.
// The trim extent follows topology/face/p1.rs::uv_curve_box and nurbs/b_spline_curve/p2.rs::calculate_bounding_box_onto.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Morphs a whole target body between the effective UV trim bounds of two reference faces.</summary>
    /// <param name="body">The portable target body. It must contain at least one face.</param>
    /// <param name="baseBody">The body bearing the base face onto which target points are projected.</param>
    /// <param name="baseFace">The base face ID in <paramref name="baseBody"/>.</param>
    /// <param name="controlBody">The body bearing the control face that receives normalized UV parameters.</param>
    /// <param name="controlFace">The control face ID in <paramref name="controlBody"/>.</param>
    /// <param name="result">The portable morphed body on success, or <see langword="null"/> on refusal.</param>
    /// <param name="options">The projection, offset and UV correspondence options. The tolerance applies to projection
    /// and refitting, and defaults to 0.01 model units when options are omitted. The two normal directions follow the faces' primary uses.</param>
    /// <param name="cancellationToken">Cancels trim inspection, morphing and solid verification.</param>
    /// <returns>True when the reference trim bounds and the complete body's morph can be verified.</returns>
    /// <remarks>Each reference requires edge-linked UV trims. It supports straight trims and clamped, single-span
    /// quadratic UV splines with positive weights. Quadratic trim bounds use the midpoint-subdivided control hull of
    /// the active interval. An ambiguous nearly straight trim can be refused when the hull extends past its endpoints.
    /// The effective rectangle lies within the face's modeled chart, and its spans must exceed 1e-12.
    /// Each reference keeps its authored UV axes. Refitting uses the whole-body guarantees of
    /// <see cref="Brep.TryMorph"/>. An identity result can reuse the immutable input record.</remarks>
    /// <exception cref="ArgumentNullException">An input record is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A reference face ID or the tolerance is outside its admitted range.</exception>
    /// <exception cref="ArgumentException">A record fails validation, the target has no faces, or the projection options are invalid.</exception>
    /// <exception cref="ArithmeticException">A supplied record cannot be represented at the available precision.</exception>
    /// <exception cref="NotSupportedException">A record geometry representation is unsupported.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryMorphBySurface(BrepRecord body, BrepRecord baseBody, BrepFaceId baseFace,
        BrepRecord controlBody, BrepFaceId controlFace, [NotNullWhen(true)] out BrepRecord? result,
        SurfaceMorphOptions? options = null, CancellationToken cancellationToken = default) =>
        TryMorphBySurface(body, baseBody, baseFace, controlBody, controlFace, [], out result, options, cancellationToken);

    /// <summary>Morphs selected faces between the effective UV trim bounds of two reference faces.</summary>
    /// <param name="body">The portable target body. It must contain at least one face.</param>
    /// <param name="baseBody">The body bearing the base face onto which target points are projected.</param>
    /// <param name="baseFace">The base face ID in <paramref name="baseBody"/>.</param>
    /// <param name="controlBody">The body bearing the control face that receives normalized UV parameters.</param>
    /// <param name="controlFace">The control face ID in <paramref name="controlBody"/>.</param>
    /// <param name="targetFaces">The target face IDs. Repeated IDs select the same face once. An empty or complete selection morphs the whole body.</param>
    /// <param name="result">The portable morphed body on success, or <see langword="null"/> on refusal.</param>
    /// <param name="options">The projection, offset and UV correspondence options. The tolerance defaults to 0.01 model units
    /// when options are omitted. The references' primary face uses determine the two normal directions.</param>
    /// <param name="cancellationToken">Cancels trim inspection, morphing and verification.</param>
    /// <returns>True when the selected morph can be verified, with the original topology and entity IDs.</returns>
    /// <remarks>A proper subset requires one open sheet with regular affine spline panels, straight incident edges without separate labels,
    /// and an orientation-preserving affine map that fixes its interface with the untouched faces exactly.
    /// Its reference trims and UV bounds follow the same rules as the whole-body operation.</remarks>
    /// <exception cref="ArgumentNullException">An input record is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID or the tolerance is outside its admitted range.</exception>
    /// <exception cref="ArgumentException">A record fails validation, the target has no faces, or the projection options are invalid.</exception>
    /// <exception cref="ArithmeticException">A supplied record cannot be represented at the available precision.</exception>
    /// <exception cref="NotSupportedException">A record geometry representation is unsupported.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryMorphBySurface(BrepRecord body, BrepRecord baseBody, BrepFaceId baseFace,
        BrepRecord controlBody, BrepFaceId controlFace, ReadOnlySpan<BrepFaceId> targetFaces,
        [NotNullWhen(true)] out BrepRecord? result, SurfaceMorphOptions? options = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(baseBody);
        ArgumentNullException.ThrowIfNull(controlBody);
        if ((uint)baseFace.Index >= (uint)baseBody.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(baseFace));
        if ((uint)controlFace.Index >= (uint)controlBody.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(controlFace));
        options ??= new(Tolerance: .01);
        if (!(options.Tolerance > 0 && double.IsFinite(options.Tolerance)))
            throw new ArgumentOutOfRangeException(nameof(options), "The morph tolerance must be positive and finite.");
        cancellationToken.ThrowIfCancellationRequested();

        body.ValidateTopology(requireMatchingTrimParameters: true);
        baseBody.ValidateTopology(requireMatchingTrimParameters: true);
        controlBody.ValidateTopology(requireMatchingTrimParameters: true);
        var target = BrepConverter.ToKernel(body);
        var basis = BrepConverter.ToKernel(baseBody);
        var control = BrepConverter.ToKernel(controlBody);
        if (target.Faces.IsEmpty)
            throw new ArgumentException("The target body must contain at least one face.", nameof(body));

        HashSet<BrepFaceId>? selected = targetFaces.IsEmpty ? null : [];
        if (selected is not null)
            foreach (var id in targetFaces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if ((uint)id.Index >= (uint)target.Faces.Length)
                    throw new ArgumentOutOfRangeException(nameof(targetFaces));
                selected.Add(id);
            }

        result = null;
        var baseEntity = basis.GetFace(baseFace);
        var controlEntity = control.GetFace(controlFace);
        if (!TryReadMorphTrimDomain(basis, baseEntity, cancellationToken, out var baseDomain) ||
            !TryReadMorphTrimDomain(control, controlEntity, cancellationToken, out var controlDomain))
            return false;

        var map = new SurfaceMorphMap((ISurface3d?)baseEntity.Plane ?? baseEntity.Surface, baseDomain,
            (ISurface3d?)controlEntity.Plane ?? controlEntity.Surface, controlDomain, options with
            {
                BaseForward = !baseEntity.FirstSideIsReversed,
                TargetForward = !controlEntity.FirstSideIsReversed,
            });
        if (selected is not null && selected.Count != target.Faces.Length)
        {
            if (!target.TryMorphSelectedSheet(map, selected, options.Tolerance, out var partial, cancellationToken))
                return false;
            var updated = ReferenceEquals(target, partial)
                ? body : WriteSelectedMorphGeometry(body, target, partial, selected, cancellationToken);
            updated.ValidateTopology(requireMatchingTrimParameters: true);
            result = updated;
            return true;
        }

        if (!target.TryMorph(map, options.Tolerance, out var morphed, cancellationToken))
            return false;
        if (ReferenceEquals(target, morphed))
        {
            result = body;
            return true;
        }

        if (target.IsManifoldSolid && !morphed.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward &&
            target.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return false;

        var record = BrepConverter.ToRecord(morphed);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        result = record;
        return true;
    }

    private static BrepRecord WriteSelectedMorphGeometry(BrepRecord body, Brep source, Brep result,
        HashSet<BrepFaceId> selected, CancellationToken cancellationToken)
    {
        var vertices = body.Vertices.ToBuilder();
        for (var i = 0; i < vertices.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = result.Vertices[i].Point;
            if (point != source.Vertices[i].Point)
                vertices[i] = vertices[i] with { Point = Write(point) };
        }

        var edges = body.Edges.ToBuilder();
        for (var i = 0; i < edges.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var curve = result.Edges[i].Curve;
            if (!ReferenceEquals(curve, source.Edges[i].Curve))
                edges[i] = edges[i] with { Curve = BrepConverter.WriteCurve(curve) };
        }

        var faces = body.Faces.ToBuilder();
        foreach (var id in selected)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = result.GetFace(id);
            if (ReferenceEquals(face, source.GetFace(id)))
                continue;
            faces[id.Index] = face.Plane is { } plane
                ? faces[id.Index] with { Plane = SurfaceConverter.WritePlane(plane) }
                : faces[id.Index] with { Surface = SurfaceConverter.WriteSpline(face.NurbsForm) };
        }

        return body with { Vertices = vertices.ToImmutable(), Edges = edges.ToImmutable(), Faces = faces.ToImmutable() };
    }

    private static bool TryReadMorphTrimDomain(Brep body, BrepFace face, CancellationToken cancellationToken,
        out Bounds2d domain)
    {
        domain = default;
        Bounds2d? trimBounds = null;
        foreach (var loopId in face.Loops)
        {
            var loop = body.GetLoop(loopId);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(i);
                if (trim.Edge is null)
                    return false;

                var curve = trim.ParameterCurve;
                var support = curve is BoundedUvCurve bounded ? bounded.Source : curve;
                Bounds2d bounds;
                if (support is LineSegment3d or BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 } or
                    BSplineCurve { Degree: 1, ControlPoints.Length: 2 })
                {
                    var first = curve.Evaluate(curve.DomainStart);
                    var last = curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
                    if (!first.IsFinite || !last.IsFinite)
                        return false;
                    bounds = new(new Point2d(first.X, first.Y), new Point2d(last.X, last.Y));
                }
                else if (!TryReadQuadraticMorphTrimBounds(support, new(curve.DomainStart, curve.DomainEnd), out bounds))
                    return false;

                trimBounds = trimBounds?.Union(bounds) ?? bounds;
            }
        }

        return trimBounds is { } trimmed && trimmed.TryIntersect(face.Surface.ActiveSurfaceBounds, out domain) &&
            domain.Width > 1e-12 && domain.Height > 1e-12 && double.IsFinite(domain.MaximumLength);
    }

    private static bool TryReadQuadraticMorphTrimBounds(ICurve3d support, ParameterInterval interval, out Bounds2d bounds)
    {
        bounds = default;
        var source = support switch
        {
            BSplineCurve2d { Degree: 2, ControlPoints.Length: 3 } polynomial => polynomial.EmbeddedCurve,
            HomogeneousBSplineCurve2d { Degree: 2, ControlPoints.Length: 3 } rational => rational.EmbeddedCurve,
            _ => null,
        };
        if (source is null || source.Knots[0] != source.DomainStart || source.Knots[^1] != source.DomainEnd)
            return false;
        foreach (var control in source.ControlPoints)
            if (!(control.Weight > 0))
                return false;

        try
        {
            // The native bounding box sees the installed trim's own natural interval.
            var active = source.Extract(interval);
            var (left, right) = active.Reparameterize(new(0, 1)).Split(.5);
            if (!left.ControlPoints[0].TryGetCartesianPoint(out var first) ||
                !left.ControlPoints[1].TryGetCartesianPoint(out var firstHandle) ||
                !right.ControlPoints[1].TryGetCartesianPoint(out var lastHandle) ||
                !right.ControlPoints[2].TryGetCartesianPoint(out var last))
                return false;

            var ends = new Bounds2d(new Point2d(first.X, first.Y), new Point2d(last.X, last.Y));
            var hull = ends.Union(new(new Point2d(firstHandle.X, firstHandle.Y), new Point2d(lastHandle.X, lastHandle.Y)));
            if (hull != ends)
            {
                // Refuse ambiguous cases in which the native near-line test could choose endpoint bounds.
                var sampleParameter = interval.Min + (1d / 3) * interval.Length;
                if (!(interval.Min < sampleParameter && sampleParameter < interval.Max) ||
                    !CertifiedCurveSegments.TryGetPoint(active, sampleParameter, SplineKnotSide.Right, out var sample))
                    return false;
                var start = new RoundedVector3d(first);
                var expected = start + (new RoundedVector3d(last) - start) / 3;
                if (!((sample - expected).ScaledLength().Low > 4e-12 * (1 + hull.MaximumMagnitude)))
                    return false;
            }

            bounds = hull;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
