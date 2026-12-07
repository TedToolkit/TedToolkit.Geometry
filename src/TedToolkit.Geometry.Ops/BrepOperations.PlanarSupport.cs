// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts planar_tensor, rectangular_trim and opposed in SolidCore's solidcore-ops/src/face_surface.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static readonly PlanarSurface3d LegacyTrimPlane = new(default, new(1, 0, 0), new(0, 1, 0));

    /// <summary>Replaces an unlabelled planar spline face with an analytic plane and reprojects all its edge trims.</summary>
    /// <param name="body">The portable body containing the face, loops, and model-space edges.</param>
    /// <param name="face">The face index in record order.</param>
    /// <param name="result">The recharted body on success.</param>
    /// <returns>True when a planar spline was recognized and its boundary could be transferred.</returns>
    /// <remarks>The new trims follow the spatial edges in their modeled intervals. Boundary and shell traversal order is retained.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face index is outside the record.</exception>
    /// <exception cref="ArgumentException">The face has invalid geometry, invalid edge references or no finite two-dimensional trim box.</exception>
    /// <exception cref="NotSupportedException">A boundary includes a vertex loop, a singular trim or a non-spline edge.</exception>
    /// <exception cref="ArithmeticException">A projected coordinate exceeds the finite range.</exception>
    public static bool TryUsePlanarFaceSupport(BrepRecord body, int face, [NotNullWhen(true)] out BrepRecord? result)
    {
        var source = ReadSurfaceFace(body, face);
        result = null;
        if (source.Plane is not null || source.SurfaceLabel is not null || source.ProceduralBlend is not null || source.Draft is not null)
            return false;
        var spline = (BSplineSurface)SurfaceConverter.ToKernel(source.Surface ??
            throw new ArgumentException("The face has no spline support.", nameof(body)));
        if (!PlanarSplineChart.TryCreate(spline, out var chart, ReadFaceRectangle(source)))
            return false;

        var loops = body.Loops.ToBuilder();
        var faceLoops = ImmutableArray.CreateBuilder<int>(source.Loops.Length);
        var projected = new List<ICurve2d>();
        var loopRemaps = new Dictionary<int, int>();
        foreach (var loopId in source.Loops)
        {
            if (loopRemaps.TryGetValue(loopId, out var existing))
            {
                faceLoops.Add(existing);
                continue;
            }
            if ((uint)loopId >= (uint)body.Loops.Length || body.Loops[loopId] is not { } loop)
                throw new ArgumentException("The face refers to a missing boundary loop.", nameof(body));
            if (loop.Vertex is not null)
                throw new NotSupportedException("Plane recharting requires loops of spatial spline edges.");
            var trims = ImmutableArray.CreateBuilder<TrimRecord>(loop.Trims.Length);
            foreach (var trim in loop.Trims)
            {
                if (trim.Edge is not int edgeId || trim.SingularVertex is not null)
                    throw new NotSupportedException("Plane recharting requires each trim to refer to a spatial edge.");
                if ((uint)edgeId >= (uint)body.Edges.Length || body.Edges[edgeId] is not { } edge)
                    throw new ArgumentException("The trim refers to a missing spatial edge.", nameof(body));
                var curve = chart.ProjectCurve(CurveConverter.ToKernel(edge.Curve));
                if (!(edge.Start >= curve.DomainStart && edge.Start < edge.End && edge.End <= curve.DomainEnd))
                    throw new ArgumentException("The modeled edge interval is outside its spline domain.", nameof(body));
                var interval = (edge.Start, edge.End) == (curve.DomainStart, curve.DomainEnd)
                    ? (TrimIntervalRecord?)null
                    : new TrimIntervalRecord(edge.Start, edge.End);
                trims.Add(trim with { ParameterCurve = UvCurveConverter.ToRecord(curve), ParameterInterval = interval });
                projected.Add(curve);
            }
            var target = loop with { Trims = trims.MoveToImmutable() };
            var shared = false;
            for (var i = 0; i < body.Faces.Length; i++)
                if (i != face && body.Faces[i].Loops.Contains(loopId))
                {
                    shared = true;
                    break;
                }
            var targetId = shared ? loops.Count : loopId;
            if (shared)
                loops.Add(target);
            else
                loops[targetId] = target;
            loopRemaps.Add(loopId, targetId);
            faceLoops.Add(targetId);
        }
        if (!PlanarSplineChart.TryGetTrimBounds(projected.ToArray(), out var domain))
            throw new ArgumentException("The complete trim hulls must have a finite positive-area box.", nameof(body));
        var replacement = source with
        {
            Surface = null,
            Plane = (PlanarSurfaceRecord)SurfaceConverter.ToRecord(chart.Plane),
            ModeledDomain = new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y),
            Loops = faceLoops.MoveToImmutable(),
        };
        result = body with { Faces = body.Faces.SetItem(face, replacement), Loops = loops.ToImmutable() };
        return true;
    }

    /// <summary>Checks that a face has one edge loop whose complete trim control hulls follow all four sides of a rectangle.</summary>
    /// <param name="body">The portable body containing the face and its trims.</param>
    /// <param name="face">The face index in record order.</param>
    /// <param name="rectangle">The rectangle in the face's own UV chart.</param>
    /// <returns>True when every trim qualifies and every rectangle side is represented.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face index is outside the record.</exception>
    public static bool HasRectangularFaceTrim(BrepRecord body, int face, Bounds2d rectangle)
    {
        var source = ReadSurfaceFace(body, face);
        if (source.Loops.Length != 1 || (uint)source.Loops[0] >= (uint)body.Loops.Length ||
            body.Loops[source.Loops[0]] is not { Vertex: null } loop)
            return false;
        var curves = new ICurve2d[loop.Trims.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            var trim = loop.Trims[i];
            if (trim.Edge is null || trim.SingularVertex is not null)
                return false;
            try
            {
                curves[i] = trim.ParameterCurve switch
                {
                    UvCurveRecord uv => UvCurveConverter.ToKernel(uv),
                    SplineCurveRecord or HomogeneousSplineCurveRecord =>
                        PlanarSplineChart.ProjectSpline(LegacyTrimPlane, CurveConverter.ToKernel(trim.ParameterCurve)),
                    _ => throw new NotSupportedException(),
                };
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }
        return PlanarSplineChart.IsRectangularTrim(curves, rectangle);
    }

    /// <summary>Compares the natural chart orientations of two already qualified coplanar faces.</summary>
    /// <param name="face">The first face in its modeled parameters.</param>
    /// <param name="support">The second face in its modeled parameters.</param>
    /// <returns>Whether their natural normals oppose, or null when either regular interior normal is unavailable.</returns>
    /// <exception cref="ArgumentNullException">Either face is null.</exception>
    /// <exception cref="ArgumentException">Either support or its modeled rectangle is missing or invalid.</exception>
    public static bool? HaveOpposedFaceOrientations(FaceRecord face, FaceRecord support)
    {
        ArgumentNullException.ThrowIfNull(face);
        ArgumentNullException.ThrowIfNull(support);
        var (first, firstDomain) = Read(face);
        var (second, secondDomain) = Read(support);
        return PlanarSplineChart.HaveOpposedOrientations(first, firstDomain, second, secondDomain);

        static (ISurface3d Surface, Bounds2d Domain) Read(FaceRecord face)
        {
            var surface = SurfaceConverter.ToKernel((SurfaceRecord?)face.Plane ?? face.Surface ??
                throw new ArgumentException("The face has no modeled surface.", nameof(face)));
            var domain = ReadFaceRectangle(face) ?? (surface is BSplineSurface spline ? spline.ActiveSurfaceBounds :
                throw new ArgumentException("An affine face requires a modeled rectangle.", nameof(face)));
            return (surface, domain);
        }
    }

    private static FaceRecord ReadSurfaceFace(BrepRecord body, int index)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)index >= (uint)body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(index));
        return body.Faces[index] ?? throw new ArgumentException("The face record is missing.", nameof(body));
    }

    private static Bounds2d? ReadFaceRectangle(FaceRecord face) => face.ModeledDomain is { } box
        ? new Bounds2d(box.UStart, box.VStart, box.UEnd, box.VEnd)
        : null;
}
