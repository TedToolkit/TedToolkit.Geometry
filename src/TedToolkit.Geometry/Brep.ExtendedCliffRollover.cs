// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the extended-side branch of process_full_roll_over and the cliff face construction in fillet_geom/p4.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>Represents the two terminating sections of an open cliff rollover.</summary>
/// <param name="Start">The first section, directed from the original side edge to the blend.</param>
/// <param name="End">The last section, directed from the original side edge to the blend.</param>
public sealed record CliffRolloverOpenEnds(BSplineCurve Start, BSplineCurve End);

/// <summary>Represents the joined extension patches and their shared sections with the blend.</summary>
/// <param name="Patches">The sewn side patches, closed at the blend boundary when the original guide run is closed.</param>
/// <param name="Segments">The blend rail sections and source side faces, in traversal order.</param>
public sealed record ExtendedCliffRollover(Brep Patches, ImmutableArray<CliffRolloverRailSegment> Segments);

public sealed partial class Brep
{
    /// <summary>Extends the side supports of a classified cliff run and builds their joined patches.</summary>
    /// <param name="blend">The bounded blend support on which the new rails lie.</param>
    /// <param name="firstBoundaryUse">The initial trim of the guide run in this snapshot.</param>
    /// <param name="boundaryEdgeCount">The number of successive guide trims.</param>
    /// <param name="extensionDistance">The finite positive tangent extension in model units on each side support.</param>
    /// <param name="rollover">The prepared patch shell and its rail sections on success.</param>
    /// <param name="openEnds">The two terminating sections for an open run. Null requires a complete guide loop and adds a blend face.</param>
    /// <param name="reverseBoundary">Whether to traverse the guide loop against its natural direction.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for construction and sewing.</param>
    /// <param name="cancellationToken">Cancels support extension, intersection, and trim validation.</param>
    /// <returns>True when the extended supports, rails, and patches form the requested joined shell.</returns>
    /// <remarks>At an interior junction, the original guide vertex anchors the intersection of the two continued
    /// side surfaces. The first contact of that intersection with the blend is shared by both rail pieces.
    /// Each side patch spans from its original guide edge to its new blend rail. A terminating section can
    /// come from <see cref="ExactRoundBuilder.TryPrepareCliffRolloverSide"/>.</remarks>
    /// <exception cref="ArgumentNullException">The blend or a supplied terminating section is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The guide occurrence, count, distance, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryCreateExtendedCliffRollover(BSplineSurface blend, BrepEdgeUseReference firstBoundaryUse, int boundaryEdgeCount,
        double extensionDistance, [NotNullWhen(true)] out ExtendedCliffRollover? rollover,
        CliffRolloverOpenEnds? openEnds = null, bool reverseBoundary = false, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(blend);
        if (!(extensionDistance > 0 && double.IsFinite(extensionDistance)))
            throw new ArgumentOutOfRangeException(nameof(extensionDistance));
        if (!(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance && tolerance / 100 > 0))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (openEnds is not null)
        {
            ArgumentNullException.ThrowIfNull(openEnds.Start);
            ArgumentNullException.ThrowIfNull(openEnds.End);
        }

        rollover = null;
        var closed = openEnds is null;
        if (!TryReadCliffBoundary(firstBoundaryUse, boundaryEdgeCount, reverseBoundary, closed, cancellationToken, out var sides))
            return false;
        try
        {
            var supports = new BSplineSurface[sides.Length];
            for (var i = 0; i < supports.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (ExactRoundBuilder.ReadCliffSupport(GetFace(sides[i].Face), extensionDistance, cancellationToken) is not { } surface)
                    return false;
                supports[i] = surface;
            }

            var joints = new CliffSideJoint[closed ? sides.Length : sides.Length + 1];
            if (openEnds is not null)
            {
                joints[0] = new(openEnds.Start, null);
                joints[^1] = new(openEnds.End, null);
            }
            for (var i = 0; i < (closed ? sides.Length : sides.Length - 1); i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var next = (i + 1) % joints.Length;
                if (sides[i].To is not { } vertex || sides[next].From != vertex ||
                    !ExactRoundBuilder.TryCreateRolloverSupportEdge(supports[i], supports[next], blend,
                        GetVertex(vertex).Point, out var edge, tolerance, cancellationToken))
                    return false;
                joints[next] = new(edge.Section.Curve, edge.Section);
            }

            var segments = ImmutableArray.CreateBuilder<CliffRolloverRailSegment>(sides.Length);
            var sheets = new Brep[sides.Length + (closed ? 1 : 0)];
            for (var i = 0; i < sides.Length; i++)
            {
                var from = joints[i];
                var to = joints[(i + 1) % joints.Length];
                var support = supports[i];
                cancellationToken.ThrowIfCancellationRequested();
                if (!TrySectionCliffRail(blend, support, CurveEndPoint(from.Curve), CurveEndPoint(to.Curve),
                        tolerance, cancellationToken, out var section))
                    return false;
                if (!ExactRoundBuilder.TryCutOriginalCliffRail(GetEdge(sides[i].Edge),
                        from.Curve.Evaluate(from.Curve.DomainStart), to.Curve.Evaluate(to.Curve.DomainStart),
                        out var original))
                    return false;

                List<SurfaceParameterEdgeUse> boundary = [CliffUse(original)];
                if (IsCliffSectionSpan(to.Curve, tolerance))
                    boundary.Add(CliffUse(to.Curve, to.Intersection?.FirstParameters));
                boundary.Add(CliffUse(section.Curve, section.SecondParameters, reverse: true));
                if (IsCliffSectionSpan(from.Curve, tolerance))
                    boundary.Add(CliffUse(from.Curve, from.Intersection?.SecondParameters, reverse: true));
                if (!TryBuildCliffSheet(support, CollectionsMarshal.AsSpan(boundary), tolerance, cancellationToken, out var sheet))
                    return false;
                sheets[i] = sheet;
                segments.Add(new(sides[i].Face, section));
            }

            if (closed)
            {
                var boundary = new SurfaceParameterEdgeUse[segments.Count];
                for (var i = 0; i < boundary.Length; i++)
                {
                    var section = segments[i].Section;
                    boundary[i] = CliffUse(section.Curve, section.FirstParameters);
                }
                if (!TryBuildCliffSheet(blend, boundary, tolerance, cancellationToken, out var cap))
                    return false;
                sheets[^1] = cap;
            }

            var patches = BrepStitcher.IntoShell(sheets, tolerance).Body;
            var freeEdges = 0;
            for (var i = 0; i < patches.Edges.Length; i++)
                if (patches.GetRadialEdgeUses(new(i)).Length == 1)
                    freeEdges++;
            var expectedFree = sides.Length;
            if (openEnds is not null)
                expectedFree += sides.Length + (IsCliffSectionSpan(openEnds.Start, tolerance) ? 1 : 0) +
                    (IsCliffSectionSpan(openEnds.End, tolerance) ? 1 : 0);
            if (patches.Faces.Length != sheets.Length || patches.Shells.Length != 1 || freeEdges != expectedFree ||
                patches.CheckTopology(cancellationToken).Length != 0 ||
                !patches.CertifyTrimmedSurfaceLifts(tolerance, cancellationToken))
                return false;
            rollover = new(patches, segments.MoveToImmutable());
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    /// <summary>Replaces a solid's guide face with a blend face and the extended sides of a closed cliff run.</summary>
    /// <param name="blend">The support of the replacement face.</param>
    /// <param name="firstBoundaryUse">An occurrence on the original guide face's single loop.</param>
    /// <param name="extensionDistance">The finite positive tangent extension in model units on each adjacent support.</param>
    /// <param name="body">The closed replacement solid on success.</param>
    /// <param name="reverseBoundary">Whether to traverse the guide loop against its natural direction.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for construction and sewing.</param>
    /// <param name="cancellationToken">Cancels construction and validation.</param>
    /// <returns>True when the guide can be replaced and the result is a closed manifold solid.</returns>
    /// <remarks>The original adjacent faces are kept and sewn to their extensions at their existing edges.</remarks>
    /// <exception cref="ArgumentNullException">The blend is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The guide occurrence, distance, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryReplaceGuideFaceWithCliffRollover(BSplineSurface blend, BrepEdgeUseReference firstBoundaryUse,
        double extensionDistance, [NotNullWhen(true)] out Brep? body, bool reverseBoundary = false,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(blend);
        if ((uint)firstBoundaryUse.Face.Index >= (uint)_faces.Length)
            throw new ArgumentOutOfRangeException(nameof(firstBoundaryUse));
        body = null;
        var face = GetFace(firstBoundaryUse.Face);
        if (!IsManifoldSolid || face.Loops.Length != 1)
            return false;
        var numberOfEdges = GetLoop(face.Loops[0]).TrimCount;
        if (!TryCreateExtendedCliffRollover(blend, firstBoundaryUse, numberOfEdges, extensionDistance, out var rollover,
                reverseBoundary: reverseBoundary, tolerance: tolerance, cancellationToken: cancellationToken))
            return false;
        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            var open = RemoveFaces([firstBoundaryUse.Face], cancellationToken);
            return TryCloseCliffOpening(open, rollover.Patches, numberOfEdges, tolerance, cancellationToken, out body);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryCloseCliffOpening(Brep retained, Brep fill, int edgeCount, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? body)
    {
        body = null;
        var stitch = BrepStitcher.ClosePreparedOpening(retained, fill, tolerance);
        if (!IsValidRolloverClosure(stitch, edgeCount, cancellationToken))
            return false;
        body = stitch.Body;
        return true;
    }

    private bool IsValidRolloverClosure(BrepStitchResult stitch, int edgeCount, CancellationToken cancellationToken) =>
        stitch.ProducesSolid && stitch.StitchedEdgeCount == edgeCount &&
        stitch.Body.GetMaterialCensus() == GetMaterialCensus() &&
        stitch.Body.CheckTopology(cancellationToken).Length == 0;

    private readonly record struct CliffSideJoint(BSplineCurve Curve, SplineSurfaceIntersectionCurve? Intersection);

    private static Point3d CurveEndPoint(BSplineCurve curve) => curve.Evaluate(curve.DomainEnd);

    private static bool IsCliffSectionSpan(BSplineCurve curve, double tolerance) =>
        curve.GetArcLength() > tolerance;

    internal static SurfaceParameterEdgeUse CliffUse(BSplineCurve curve, BSplineCurve? parameters = null, bool reverse = false) =>
        new(new(curve, new(curve.DomainStart, curve.DomainEnd), reverse), parameters is null ? null : PlanarCliffTrim(parameters));

    private static ICurve2d PlanarCliffTrim(BSplineCurve curve)
    {
        if (curve.Weights.IsEmpty)
            return BSplineCurve2d.FromPolynomialFit(curve);
        var controls = curve.ToHomogeneousCurve().ControlPoints;
        var uv = new HomogeneousPoint2d[controls.Length];
        for (var i = 0; i < uv.Length; i++)
            uv[i] = new(new(controls[i].Numerator.X, controls[i].Numerator.Y), controls[i].Weight);
        return new HomogeneousBSplineCurve2d(curve.Degree, uv, curve.Knots);
    }

    internal static bool TryBuildCliffSheet(BSplineSurface surface, ReadOnlySpan<SurfaceParameterEdgeUse> boundary,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? sheet, IBrepFaceLabel? label = null)
    {
        sheet = null;
        if (boundary.Length < 2 ||
            !SurfaceParameterCurves.TryRecoverFittedLoop(surface, boundary, out var parameters, tolerance, surface.ActiveSurfaceBounds))
            return false;
        var vertices = new BrepVertex[boundary.Length];
        var edges = new BrepEdge[boundary.Length];
        var uses = new BrepEdgeUse[boundary.Length];
        for (var i = 0; i < boundary.Length; i++)
        {
            var current = boundary[i].Edge;
            var next = boundary[(i + 1) % boundary.Length].Edge;
            var (from, to) = ReadEnds(current);
            var gap = to.OffsetFrom(ReadEnds(next).Start).Length;
            if (gap > tolerance || parameters[i] is not ICurve3d trim)
                return false;
            var here = new BrepVertexId(i);
            var after = new BrepVertexId((i + 1) % boundary.Length);
            vertices[i] = new(from) { Tolerance = tolerance };
            edges[i] = new(current.Curve, current.Interval, current.IsReversed ? after : here,
                current.IsReversed ? here : after) { Tolerance = tolerance };
            uses[i] = new(new(i), current.IsReversed, trim);
        }

        var built = MakeSheet();
        var winding = built.GetFaceLoopUvOrientation(new(0), new(0), cancellationToken);
        if (winding == BrepLoopOrientation.Undetermined)
            return false;
        if (winding == BrepLoopOrientation.Clockwise)
        {
            Array.Reverse(uses);
            for (var i = 0; i < uses.Length; i++)
                uses[i] = uses[i] with { IsReversed = !uses[i].IsReversed };
            built = MakeSheet();
        }
        if (built.CheckFaceLoops(new(0), checkIntersections: true, cancellationToken).Length != 0)
            return false;
        sheet = built;
        return true;

        Brep MakeSheet() => new(vertices, edges, [new BrepLoop(uses)], [new(surface, [new(0)], false, null, null, label)],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], tolerance);

        static (Point3d Start, Point3d End) ReadEnds(SurfaceBoundaryEdge edge)
        {
            var start = edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right);
            var end = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            return edge.IsReversed ? (end, start) : (start, end);
        }
    }
}
