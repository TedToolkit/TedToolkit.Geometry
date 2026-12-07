// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset_profile in primitive/primitive_creation/p1/offset_profile.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Offsets the closed contours of a coplanar profile and builds the resulting sheet faces.</summary>
    /// <param name="curves">Bounded curves forming closed loops in arbitrary order and orientation.</param>
    /// <param name="distance">The finite offset distance. A negative value swaps the generated sides.</param>
    /// <param name="side">Left insets the material, right expands it, and both constructs the faces between the offset contours.</param>
    /// <param name="roundCorners">Whether to use circular fillets at expanding corners. Otherwise the adjacent tangents are extended.</param>
    /// <param name="shellRegion">For a one-sided positive offset, retains the region between the input and the offset.
    /// With both sides, the result is bounded by the two offset contours.</param>
    /// <param name="modelTolerance">The positive finite model distance for planar joins and offset intersections.</param>
    /// <param name="cancellationToken">Cancels curve preparation and face assembly.</param>
    /// <returns>The planar sheet with its outer contours, holes, and islands.</returns>
    /// <exception cref="ArgumentException">The source curves do not bound a closed planar profile.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance, side, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The offset or the requested one-sided shell cannot bound a region.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static Brep CreateOffsetProfile(ReadOnlySpan<ICurve3d> curves, double distance,
        CurveOffsetSide side = CurveOffsetSide.Left, bool roundCorners = false, bool shellRegion = false,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (side is not (CurveOffsetSide.Left or CurveOffsetSide.Right or CurveOffsetSide.Both))
            throw new ArgumentOutOfRangeException(nameof(side));
        var shell = shellRegion && side != CurveOffsetSide.Both;
        var source = CreatePlanarFaces(curves, modelTolerance, cancellationToken);
        if (distance == 0 && !shell)
            return source;
        if (distance <= 0 && shell)
            throw new ArithmeticException("The requested profile difference has no material.");

        var requests = new List<CompositeOffsetRequest>();
        var normal = source.Faces[0].Plane!.Normal;
        var boundaryCurves = new List<ICurve3d>();
        foreach (var face in source.Faces)
            foreach (var loopId in face.Loops)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var loop = source.GetLoop(loopId);
                var segments = new CompositeCurveSegment[loop.Edges.Length];
                for (var i = 0; i < segments.Length; i++)
                {
                    var use = loop.Edges[i];
                    var edge = source.GetEdge(use.Edge);
                    var curve = (BSplineCurve)edge.Curve;
                    segments[i] = new(curve, use.IsReversed);
                    if (shell)
                        boundaryCurves.Add(curve);
                }
                requests.Add(new(new(segments, isClosed: true), side));
            }

        var corner = roundCorners ? CurveOffsetCorner.Fillet : CurveOffsetCorner.LinearExtension;
        var offsets = CompositeCurve3d.CreateTrimmedOffsets(requests.ToArray(), normal, distance, corner, modelTolerance);
        if (offsets.Length == 0)
            throw new ArithmeticException("The offset leaves no closed planar region.");
        var fitTolerance = modelTolerance / 4;
        foreach (var piece in offsets)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (curve, _, deviation) = piece.ApproximateAsSpline(fitTolerance);
            if (deviation > fitTolerance)
                throw new ArithmeticException("An offset contour exceeds the requested fitting tolerance.");
            boundaryCurves.Add(curve);
        }
        // The trimmed offset construction excludes the source boundaries by the offset distance.
        // Nest the disjoint contours together to retain the difference with exact spline trims.
        try
        {
            return CreatePlanarFaces(boundaryCurves.ToArray(), modelTolerance, cancellationToken);
        }
        catch (ArgumentException error)
        {
            throw new ArithmeticException("The retained offset contours could not bound a planar region.", error);
        }
    }
}
