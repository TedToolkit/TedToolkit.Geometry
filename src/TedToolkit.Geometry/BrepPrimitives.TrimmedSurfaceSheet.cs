// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts primitive/api_trim_ops.rs::trim_surface_with_3d_curves and topology/trimming_tools.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Builds a two-sided spline sheet bounded by ordered spatial curves on its support.</summary>
    /// <param name="surface">The spline support in the chart that the sheet retains.</param>
    /// <param name="boundaries">The counterclockwise outer loop followed by clockwise holes, each in traversal order.</param>
    /// <param name="tolerance">The model distance for endpoint joins and the bound on each recovered UV lift.</param>
    /// <param name="cancellationToken">Cancels trim recovery, geometry certification, and assembly.</param>
    /// <returns>A sheet retaining the supplied support and bounded spatial curves.</returns>
    /// <remarks>C0 creases divide the trimmed support into separate sheets, first in U and then in V.
    /// Crossed periodic seams join adjacent face patches with shared edges.
    /// Each patch keeps its original parameter coordinates.</remarks>
    /// <exception cref="ArgumentNullException">The support is null.</exception>
    /// <exception cref="ArgumentException">The loops are empty, open, or do not bound valid regions of the support.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is outside (0, 1000].</exception>
    /// <exception cref="ArithmeticException">The UV lift or topology cannot be represented within tolerance.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static Brep CreateTrimmedSurfaceSheet(BSplineSurface surface, ReadOnlySpan<ImmutableArray<ICurve3d>> boundaries,
        double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default) =>
        CreateTrimmedSurfaceSheetWithVertexLoops(surface, boundaries, [], tolerance, cancellationToken);

    /// <summary>Builds a trimmed spline sheet and assigns additional vertex loops to its occupied crease pieces.</summary>
    /// <param name="surface">The spline support in its original UV chart.</param>
    /// <param name="boundaries">The counterclockwise outer loop followed by clockwise holes, each in traversal order.</param>
    /// <param name="loopPoints">The finite spatial points of additional vertex loops.</param>
    /// <param name="tolerance">The model distance for endpoint joins, UV lifts and the point-to-piece gap.</param>
    /// <param name="cancellationToken">Cancels trim recovery, crease partitioning, vertex placement and assembly.</param>
    /// <returns>The trimmed sheet with its vertex loops on the occupied support pieces.</returns>
    /// <remarks>A point on multiple pieces belongs to the first in U-then-V parameter order. Only pieces containing
    /// boundary loops can hold a vertex loop. The original spatial point is retained.</remarks>
    /// <exception cref="ArgumentNullException">The support is null.</exception>
    /// <exception cref="ArgumentException">A boundary is invalid, or a vertex loop point is nonfinite or lies on no occupied piece within tolerance.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is outside (0, 1000].</exception>
    /// <exception cref="ArithmeticException">A trim, point placement or topology cannot be resolved.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static Brep CreateTrimmedSurfaceSheetWithVertexLoops(BSplineSurface surface,
        ReadOnlySpan<ImmutableArray<ICurve3d>> boundaries, ReadOnlySpan<Point3d> loopPoints,
        double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ValidateTrimmedSheetInput(surface, boundaries.Length, loopPoints, tolerance, cancellationToken);
        var domain = surface.ActiveSurfaceBounds;
        var periodic = SurfaceSeamDirections.None;
        if (surface.IsPeriodic(SurfaceParameterAxis.U) && surface.IsClosed(SurfaceParameterAxis.U, distanceTolerance: tolerance))
            periodic |= SurfaceSeamDirections.U;
        if (surface.IsPeriodic(SurfaceParameterAxis.V) && surface.IsClosed(SurfaceParameterAxis.V, distanceTolerance: tolerance))
            periodic |= SurfaceSeamDirections.V;
        var recoveryTolerance = periodic == SurfaceSeamDirections.None ? tolerance : Math.Max(tolerance / 4, double.Epsilon);
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new BrepLoop[boundaries.Length];
        for (var i = 0; i < boundaries.Length; i++)
        {
            var boundary = boundaries[i];
            if (boundary.IsDefaultOrEmpty || boundary.Length > SurfaceParameterCurves.MaximumBoundaryUses)
                throw new ArgumentException("Each boundary needs a finite nonempty sequence of curves.", nameof(boundaries));
            var firstVertex = vertices.Count;
            var uses = new SurfaceParameterEdgeUse[boundary.Length];
            for (var j = 0; j < boundary.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var spatial = ReadSweepSpline(boundary[j], tolerance, nameof(boundaries));
                uses[j] = new(new(spatial, new(spatial.DomainStart, spatial.DomainEnd)));
            }
            if (!SurfaceParameterCurves.TryRecoverFittedLoop(surface, uses, out var parameters, recoveryTolerance, domain))
                throw new ArgumentException("A boundary could not be recovered as a closed UV trim on the support.", nameof(boundaries));

            var trims = new BrepTrim[uses.Length];
            for (var j = 0; j < uses.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var previous = uses[(j + uses.Length - 1) % uses.Length].Edge;
                var edge = uses[j].Edge;
                var start = edge.Curve.Evaluate(edge.Interval.Min);
                var end = previous.Curve.Evaluate(previous.Interval.Max, SplineKnotSide.Left);
                var join = start.OffsetFrom(end).Length;
                if (join > tolerance)
                    throw new ArgumentException("Consecutive spatial trims do not join within tolerance.", nameof(boundaries));
                if (parameters[j] is not ICurve3d uv)
                    throw new ArithmeticException("The recovered trim is not a planar spline.");
                vertices.Add(new(start) { Tolerance = join });
                trims[j] = new(new BrepEdgeId(edges.Count), null, false, uv);
                edges.Add(new(edge.Curve, edge.Interval, new(firstVertex + j), new(firstVertex + (j + 1) % uses.Length)));
            }
            loops[i] = new(trims);
        }

        var ids = Enumerable.Range(0, loops.Length).Select(i => new BrepLoopId(i)).ToArray();
        var face = new BrepFace(surface, ids);
        var result = new Brep(vertices.ToArray(), edges.ToArray(), loops, [face],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], tolerance);
        if (periodic != SurfaceSeamDirections.None)
            result = result.CloseRecoveredPeriodicTrims(periodic, tolerance, cancellationToken);
        return FinishTrimmedSheets(result, surface, loopPoints, tolerance, cancellationToken);
    }

    /// <summary>Builds sheets from disjoint outer loops and their holes in the support's UV chart.</summary>
    /// <param name="surface">The position-continuous support with its original UV coordinates.</param>
    /// <param name="boundaries">The counterclockwise outer loops and clockwise holes, each a traversal-ordered chain
    /// of polynomial or single-sign homogeneous planar splines in the active chart.</param>
    /// <param name="loopPoints">Additional finite spatial points to install as vertex loops.</param>
    /// <param name="tolerance">The model distance for joins, certified lifts and point-to-piece acceptance.</param>
    /// <param name="cancellationToken">Cancels boundary lifting, partitioning and vertex placement.</param>
    /// <returns>A sheet face for each outer loop on each occupied support piece, with the associated inner loops.</returns>
    /// <remarks>On a creased support the first occupied piece reached in U then V owns a point. Within that piece,
    /// the first enclosing outer loop takes it, with the first group as fallback. Keep seam crossings within one chart.</remarks>
    /// <exception cref="ArgumentNullException">The support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is outside (0, 1000].</exception>
    /// <exception cref="ArgumentException">The points, spline trims, loop nesting or winding are invalid.</exception>
    /// <exception cref="ArithmeticException">A trim lift, point placement or topology cannot be resolved.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static Brep CreateUvTrimmedSurfaceSheets(BSplineSurface surface,
        ReadOnlySpan<ImmutableArray<ICurve2d>> boundaries, ReadOnlySpan<Point3d> loopPoints = default,
        double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ValidateTrimmedSheetInput(surface, boundaries.Length, loopPoints, tolerance, cancellationToken);
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new BrepLoop[boundaries.Length];
        for (var i = 0; i < boundaries.Length; i++)
        {
            var boundary = boundaries[i];
            if (boundary.IsDefaultOrEmpty || boundary.Length > SurfaceParameterCurves.MaximumBoundaryUses)
                throw new ArgumentException("Each boundary needs a finite nonempty sequence of trims.", nameof(boundaries));
            var first = vertices.Count;
            var trims = new BrepTrim[boundary.Length];
            for (var j = 0; j < boundary.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var embedded = boundary[j] switch
                {
                    BSplineCurve2d planar => planar.EmbeddedCurve,
                    HomogeneousBSplineCurve2d rational => rational.EmbeddedCurve,
                    _ => throw new ArgumentException("Supply planar spline trims.", nameof(boundaries)),
                };
                if (!embedded.TryToBSplineCurve(out var uv))
                    throw new ArgumentException("Supply finite UV splines with nonzero weights of one sign.", nameof(boundaries));
                var range = new ParameterInterval(uv.DomainStart, uv.DomainEnd);
                var box = surface.ActiveSurfaceBounds;
                var bounds = uv.GetEdgeExtremumBounds(range, includeNativeKnots: true);
                if (!box.Contains(new(bounds.X.Min, bounds.Y.Min)) || !box.Contains(new(bounds.X.Max, bounds.Y.Max)))
                    throw new ArgumentException("The UV trim must stay in the active chart.", nameof(boundaries));
                var (spatial, _) = surface.LiftCurve(uv, Math.Max(tolerance / 4, double.Epsilon));
                trims[j] = new(new BrepEdgeId(edges.Count), null, false, uv);
                edges.Add(new(spatial, range, new(first + j), new(first + (j + 1) % boundary.Length)));
            }
            for (var j = 0; j < boundary.Length; j++)
            {
                var edge = edges[first + j];
                var previous = edges[first + (j + boundary.Length - 1) % boundary.Length];
                var start = edge.Curve.Evaluate(edge.Interval.Min);
                var end = previous.Curve.Evaluate(previous.Interval.Max, SplineKnotSide.Left);
                var join = start.OffsetFrom(end).Length;
                if (join > tolerance)
                    throw new ArgumentException("Consecutive lifted trims must join within tolerance.", nameof(boundaries));
                vertices.Add(new(start) { Tolerance = join });
            }
            loops[i] = new(trims);
        }

        var ids = Enumerable.Range(0, loops.Length).Select(i => new BrepLoopId(i)).ToArray();
        var corners = vertices.ToArray();
        var lifted = edges.ToArray();
        var chart = new Brep(corners, lifted, loops, [new(surface, ids)],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], tolerance);
        if (!chart.TryClassifyFaceLoops(new(0), out var roles, cancellationToken) ||
            roles.Any(role => role.Role is not (BrepFaceLoopRole.Outer or BrepFaceLoopRole.Inner)))
            throw new ArgumentException("Supply disjoint outer loops with separate unnested holes.", nameof(boundaries));

        var faces = new List<BrepFace>();
        var shells = new List<BrepShell>();
        foreach (var outer in roles)
        {
            if (outer.Role != BrepFaceLoopRole.Outer)
                continue;
            var group = roles.Where(role => role.Parent == outer.Loop).Select(role => role.Loop);
            var id = new BrepFaceId(faces.Count);
            faces.Add(new(surface, [outer.Loop, .. group]));
            shells.Add(new(new(0), [new(id, false), new(id, true)]));
        }
        var shellIds = Enumerable.Range(0, shells.Count).Select(i => new BrepShellId(i)).ToArray();
        var sheets = new Brep(corners, lifted, loops, faces.ToArray(),
            shells.ToArray(), [new(true, shellIds)], tolerance);
        return FinishTrimmedSheets(sheets, surface, loopPoints, tolerance, cancellationToken);
    }

    private static void ValidateTrimmedSheetInput(BSplineSurface surface, int boundaryCount,
        ReadOnlySpan<Point3d> loopPoints, double tolerance, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (boundaryCount == 0)
            throw new ArgumentException("Supply an outer trim loop.", "boundaries");
        foreach (var point in loopPoints)
            if (!point.IsFinite)
                throw new ArgumentException("Supply finite vertex loop points.", nameof(loopPoints));
        cancellationToken.ThrowIfCancellationRequested();
        var continuityU = surface.GetKnotContinuities(SurfaceParameterAxis.U);
        var continuityV = surface.GetKnotContinuities(SurfaceParameterAxis.V);
        if (continuityU.MinimumInterior == SurfaceContinuityLevel.Discontinuous ||
            continuityV.MinimumInterior == SurfaceContinuityLevel.Discontinuous)
            throw new ArgumentException("The support must be position-continuous.", nameof(surface));
    }

    private static Brep FinishTrimmedSheets(Brep result, BSplineSurface surface, ReadOnlySpan<Point3d> loopPoints,
        double tolerance, CancellationToken cancellationToken)
    {
        var (creasesU, creasesV) = surface.FindKnotsByMaxContinuity(SurfaceContinuityLevel.C0, exact: true);
        if (!result.CertifyTrimmedSurfaceLifts(tolerance, cancellationToken))
            throw new ArithmeticException("The recovered trim lift could not be certified within tolerance.");
        for (var i = 0; i < result.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var boundariesOnFace = result.GetFace(id).Loops;
            for (var j = 0; j < boundariesOnFace.Length; j++)
            {
                var winding = j == 0 ? BrepLoopOrientation.Counterclockwise : BrepLoopOrientation.Clockwise;
                if (result.GetFaceLoopUvOrientation(id, boundariesOnFace[j], cancellationToken) != winding)
                    throw new ArgumentException("Supply the outer loop counterclockwise and each hole clockwise.", "boundaries");
            }
            if (result.CheckFaceLoops(id, checkIntersections: true, cancellationToken).Length != 0)
                throw new ArgumentException("The holes must lie inside the outer loop and have distinct boundaries.", "boundaries");
        }
        var output = result.SplitTrimmedSurfaceAtCreases(surface, creasesU, creasesV, loopPoints, tolerance, cancellationToken);
        if (output.CheckTopology(cancellationToken).Length != 0)
            throw new ArithmeticException("The trimmed sheet topology is invalid.");
        return output;
    }
}
