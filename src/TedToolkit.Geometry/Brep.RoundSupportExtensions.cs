// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/carried_face.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A planar support and the slab available to extend it for a concave-edge round.</summary>
public sealed class RoundSupportExtension
{
    internal RoundSupportExtension(BrepFaceId face, Frame3d frame, ImmutableArray<Point2d> outline,
        ParameterInterval depth, double edgeLength, double startSlope, double endSlope, int otherMaterialSide) =>
        (Face, Frame, Outline, Depth, EdgeLength, StartSlope, EndSlope, OtherMaterialSide) =
        (face, frame, outline, depth, edgeLength, startSlope, endSlope, otherMaterialSide);

    /// <summary>Gets the support face.</summary>
    public BrepFaceId Face { get; }
    /// <summary>Gets the frame at the edge start, with X along the edge and Z along the outward normal.</summary>
    public Frame3d Frame { get; }
    /// <summary>Gets the counterclockwise slab corners in the support frame, starting on the negative across side.</summary>
    public ImmutableArray<Point2d> Outline { get; }
    /// <summary>Gets the slab's limits along the frame normal.</summary>
    public ParameterInterval Depth { get; }
    /// <summary>Gets the distance between the edge's endpoints.</summary>
    public double EdgeLength { get; }
    /// <summary>Gets the change along the edge per unit across at the start.</summary>
    public double StartSlope { get; }
    /// <summary>Gets the change along the edge per unit across at the end.</summary>
    public double EndSlope { get; }
    /// <summary>Gets the sign of the across direction on which the adjoining face bounds material.</summary>
    public int OtherMaterialSide { get; }

    /// <summary>Gets the portion of the slab past the edge on the adjoining material side.</summary>
    /// <param name="width">The positive finite width from the edge, capped by the slab's outline.</param>
    /// <exception cref="ArgumentOutOfRangeException">The width is nonpositive or nonfinite.</exception>
    public ImmutableArray<Point2d> GetPastEdgeOutline(double width)
    {
        if (!(width > 0 && double.IsFinite(width)))
            throw new ArgumentOutOfRangeException(nameof(width));
        return OtherMaterialSide > 0
            ? GetBand(EdgeLength, StartSlope, EndSlope, 0, Math.Min(width, Outline[2].Y))
            : GetBand(EdgeLength, StartSlope, EndSlope, Math.Max(-width, Outline[0].Y), 0);
    }

    internal static ImmutableArray<Point2d> ReadOutline(double length, double start, double end, double need, double reach)
    {
        if (!(double.IsFinite(length) && double.IsFinite(start) && double.IsFinite(end) &&
              double.IsFinite(need) && double.IsFinite(reach)))
            throw new ArgumentException("The length, end slopes, contact distance, and reach must be finite.");
        var closing = end - start;
        var from = -reach;
        var to = reach;
        if (closing != 0)
        {
            var crossing = length / Math.Abs(closing);
            if (crossing <= need)
                return [];
            var safeReach = Math.Min(reach, 0.5 * need + 0.5 * crossing);
            if (closing > 0)
                from = -safeReach;
            else
                to = safeReach;
        }
        return GetBand(length, start, end, from, to);
    }

    private static ImmutableArray<Point2d> GetBand(double length, double start, double end, double from, double to) =>
        [new(start * from, from), new(length + end * from, from), new(length + end * to, to), new(start * to, to)];
}

public sealed partial class Brep
{
    /// <summary>Finds the planar supports that can extend past a straight concave edge for a round of the given radius.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="radius">The finite positive radius of the intended round.</param>
    /// <param name="cancellationToken">Cancels the boundary search.</param>
    /// <returns>The available slabs in radial occurrence order. Inapplicable supports are omitted.</returns>
    /// <remarks>Each slab ends at the qualifying incident plane nearest to square at each vertex. The slab stops
    /// short of crossing end planes and must extend far enough for the round's contact line.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or radius is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public RoundSupportExtension[] GetRoundSupportExtensions(BrepEdgeId edge, double radius,
        CancellationToken cancellationToken = default)
    {
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        var guide = RequireEdgeForQuery(edge);
        cancellationToken.ThrowIfCancellationRequested();
        if (guide.StartVertex is not { } start || guide.EndVertex is not { } end || start == end || !(guide.Interval.Length > 0))
            return [];
        var origin = GetVertex(start).Point;
        if (!GetVertex(end).Point.OffsetFrom(origin).TryGetLengthAndDirection(out var length, out var along) || !double.IsFinite(length))
            return [];
        var radial = GetRadialEdgeUses(edge);
        if (radial.Length != 2 || radial[0].Face == radial[1].Face ||
            !TryReadRadialFaceSides(radial[0].Face, radial[1].Face, out var first, out var second, requireMaterial: true) ||
            !TryGetEdgeUseBinormal(radial[0], guide.Interval.Midpoint, first, out var a, projectWhenTrimMissing: true) ||
            !TryGetEdgeUseBinormal(radial[1], guide.Interval.Midpoint, second, out var b, projectWhenTrimMissing: true) ||
            !(b.Binormal.Dot(a.FaceNormal) < -Math.Sin(Math.PI / 360)))
            return [];

        // The material-side uses supply concavity. The slab points into the complementary side.
        var normalA = a.FaceNormal.Scale(-1);
        var normalB = b.FaceNormal.Scale(-1);

        var size = GetBounds().Size.Length;
        var reach = 4 * (size + radius);
        if (!(size > 0 && double.IsFinite(reach)))
            return [];
        var tolerance = Math.Max(size * 1e-9, 1e-9);
        if (BrepCurveGeometry.ReadExactAffineSpline(guide.Curve, guide.Interval) is not { } spline)
            return [];
        foreach (var control in spline.ControlPoints)
            if (control.OffsetFrom(origin).Cross(along).Length > tolerance)
                return [];

        var startPlanes = new List<Vector3d>();
        var endPlanes = new List<Vector3d>();
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            if (id == first.Face || id == second.Face)
                continue;
            var face = _faces[i];
            var vertices = GetFaceBoundary(face).Vertices;
            var atStart = vertices.Contains(start);
            var atEnd = vertices.Contains(end);
            if (!(atStart || atEnd) || ReadPlaneNormal(face, tolerance) is not { } normal)
                continue;
            if (atStart)
                startPlanes.Add(normal);
            if (atEnd)
                endPlanes.Add(normal);
        }

        var extensions = new List<RoundSupportExtension>(2);
        AddSupport(first.Face, normalA, normalB);
        AddSupport(second.Face, normalB, normalA);
        return extensions.ToArray();

        void AddSupport(BrepFaceId id, Vector3d normal, Vector3d other)
        {
            const double square = 1e-9;
            if (ReadPlaneNormal(GetFace(id), tolerance) is null || Math.Abs(normal.Dot(along)) > square ||
                !Frame3d.TryCreateFromStep(origin, normal, along, out var frame) ||
                ReadEndSlope(startPlanes, frame) is not { } startSlope || ReadEndSlope(endPlanes, frame) is not { } endSlope)
                return;
            var cosine = Math.Clamp(normal.Dot(other), -1, 1);
            var need = radius * Math.Max(1, Math.Sqrt((1 - cosine) / Math.Max(1 + cosine, Math.ScaleB(1, -1022))));
            if (!double.IsFinite(need))
                return;
            var outline = RoundSupportExtension.ReadOutline(length, startSlope, endSlope, need, reach);
            if (!outline.IsEmpty)
                extensions.Add(new(id, frame, outline, new(-reach, 0), length, startSlope, endSlope,
                    other.Dot(frame.YAxis) < 0 ? 1 : -1));
        }

        static Vector3d? ReadPlaneNormal(BrepFace face, double tolerance) => face.ProceduralBlend is not null ? null :
            face.Plane?.Normal ?? (face.Surface.IsPlanar(out var plane, out _, tolerance) ? plane.Normal : null);

        static double? ReadEndSlope(List<Vector3d> normals, Frame3d frame)
        {
            const double square = 1e-9;
            double? best = null;
            foreach (var normal in normals)
            {
                var lean = normal.Dot(frame.XAxis);
                if (Math.Abs(lean) > 1 - square)
                    return 0;
                if (Math.Abs(normal.Dot(frame.ZAxis)) > square || Math.Abs(lean) < 0.5)
                    continue;
                var slope = -normal.Dot(frame.YAxis) / lean;
                if (best is null || Math.Abs(slope) < Math.Abs(best.Value))
                    best = slope;
            }
            return best;
        }
    }
}
