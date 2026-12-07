// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nurbs-grid-mesh/src/trim.rs::mesh_trimmed.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Tess;

/// <summary>A vertex of a sampled NURBS face and its position in the surface chart.</summary>
/// <param name="Parameters">The U and V parameters.</param>
/// <param name="Position">The model-space position.</param>
public readonly record struct NurbsTrimVertex(Point2d Parameters, Point3d Position)
{
    internal bool IsFinite => double.IsFinite(Parameters.X) && double.IsFinite(Parameters.Y) && Position.IsFinite;
}

/// <summary>Three vertex indices in the mesh's requested winding order.</summary>
public readonly record struct NurbsMeshTriangle(int A, int B, int C);

/// <summary>An indexed mesh of one trimmed NURBS face.</summary>
/// <param name="Vertices">Vertices containing model-space positions and chart parameters.</param>
/// <param name="Triangles">The faces of the mesh.</param>
public sealed record TrimmedNurbsMesh(ImmutableArray<NurbsTrimVertex> Vertices, ImmutableArray<NurbsMeshTriangle> Triangles)
{
    /// <summary>Gets the number of grid lines along U and V, including lines inserted to split enclosed loops.</summary>
    public (int U, int V) GridSize { get; init; }

    /// <summary>Gets the number of spans where the initial curvature estimate reached its division cap.</summary>
    public int CappedSpans { get; init; }

    /// <summary>Gets the number of grid lines added by midpoint refinement.</summary>
    public int RefinedLines { get; init; }

    /// <summary>Gets the number of zero-area or numerically collapsed triangles removed.</summary>
    public int DroppedDegenerateTriangles { get; init; }

    /// <summary>Gets whether grid refinement stopped before confirming the sampled chord criterion.</summary>
    public bool RefinementLimitReached { get; init; }
}

/// <summary>Meshes a NURBS face while preserving prescribed spatial boundary polylines.</summary>
public static class NurbsSurfaceTessellator
{
    /// <summary>Triangulates the part of the surface between the outline and its holes.</summary>
    /// <param name="surface">The spline support of the face.</param>
    /// <param name="boundaries">Nonintersecting closed loops in either orientation. Consecutive samples define straight
    /// model-space chords. The largest loop in UV is the outline. Loops with fewer than three samples are skipped.</param>
    /// <param name="chordTolerance">The positive finite model-space tolerance for preparing the grid.</param>
    /// <param name="reverseWinding">Whether to wind triangles against the surface normal.</param>
    /// <param name="minimumCells">The requested minimum grid density in each direction.</param>
    /// <param name="maximumDivisionsPerSpan">The initial cap on subdivision of any knot span.</param>
    /// <param name="measuredFraction">The fraction in (0, 1] of the tolerance used by the midpoint checks.</param>
    /// <returns>An indexed mesh with grid diagnostics.</returns>
    /// <remarks>Boundary vertices stay on the supplied spatial polylines. UV coordinates at grid lines may shift
    /// slightly to disambiguate a crossing. Neighbors that use different grids can share the same spatial boundary
    /// with different sample indices. Caller-supplied chord accuracy affects the result.</remarks>
    /// <exception cref="ArgumentNullException">The surface or boundaries are null.</exception>
    /// <exception cref="ArgumentException">The boundaries have no valid outline, contain invalid samples, or leave a cut cell open.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An option is outside its supported range.</exception>
    /// <exception cref="InvalidOperationException">The requested grid exceeds the supported point budget.</exception>
    public static TrimmedNurbsMesh Tessellate(BSplineSurface surface, IReadOnlyList<IReadOnlyList<NurbsTrimVertex>> boundaries,
        double chordTolerance, bool reverseWinding = false, int minimumCells = 8, int maximumDivisionsPerSpan = 64,
        double measuredFraction = .75) =>
        TessellateOrThrow(surface, boundaries, reverseWinding,
            window => NurbsMeshGrid.Create(surface, chordTolerance, window, minimumCells, maximumDivisionsPerSpan, measuredFraction));

    /// <summary>Attempts to triangulate a trimmed spline face and reports a failed meshing check.</summary>
    /// <param name="surface">The spline support of the face.</param>
    /// <param name="boundaries">Closed outline and hole loops with their prescribed model-space chords.</param>
    /// <param name="chordTolerance">The positive finite model-space tolerance for preparing the grid.</param>
    /// <param name="mesh">The complete indexed mesh on success.</param>
    /// <param name="failure">The failed check on refusal, including cell indices for an open cell.</param>
    /// <param name="reverseWinding">Whether to wind triangles against the surface normal.</param>
    /// <param name="minimumCells">The requested minimum grid density in each direction.</param>
    /// <param name="maximumDivisionsPerSpan">The cap on initial subdivision within each knot span.</param>
    /// <param name="measuredFraction">The fraction in (0, 1] of the tolerance used by the midpoint checks.</param>
    /// <returns>True when the mesh was constructed.</returns>
    /// <exception cref="ArgumentNullException">The surface or boundaries are null.</exception>
    public static bool TryTessellate(BSplineSurface surface, IReadOnlyList<IReadOnlyList<NurbsTrimVertex>> boundaries,
        double chordTolerance, [NotNullWhen(true)] out TrimmedNurbsMesh? mesh,
        [NotNullWhen(false)] out NurbsMeshingFailure? failure, bool reverseWinding = false, int minimumCells = 8,
        int maximumDivisionsPerSpan = 64, double measuredFraction = .75)
    {
        try
        {
            mesh = TessellateCore(surface, boundaries, reverseWinding, Prepare);
            failure = null;
            return true;
        }
        catch (NurbsTrimRefusal refusal)
        {
            mesh = null;
            failure = refusal.Failure;
            return false;
        }
        NurbsMeshGrid Prepare(Bounds2d window)
        {
            try
            {
                return NurbsMeshGrid.Create(surface, chordTolerance, window, minimumCells, maximumDivisionsPerSpan, measuredFraction);
            }
            catch (ArgumentOutOfRangeException error)
            {
                throw new NurbsTrimRefusal(NurbsMeshingFailureKind.InvalidOptions, error);
            }
            catch (InvalidOperationException error)
            {
                throw new NurbsTrimRefusal(NurbsMeshingFailureKind.GridLimit, error);
            }
        }
    }

    /// <summary>Triangulates a trimmed spline using parameter lines selected by sampled surface criteria.</summary>
    /// <param name="surface">The spline support of the face.</param>
    /// <param name="boundaries">Nonintersecting closed loops with their prescribed model-space chords.</param>
    /// <param name="tolerance">The requested chord and optional normal-turn limits for the grid lines.</param>
    /// <param name="maximumSideLength">The optional positive finite length limit for sampled grid chords.</param>
    /// <param name="maximumLinesPerAxis">The initial directional line budget. Cell refinement and trim crossings may add lines.</param>
    /// <param name="reverseWinding">Whether to wind triangles against the surface normal.</param>
    /// <returns>The trimmed mesh. Its diagnostics report when grid preparation stopped at a limit.</returns>
    /// <remarks>Grid preparation also measures cell edge and diagonal midpoints. Spatial boundary samples stay on their prescribed chords.</remarks>
    public static TrimmedNurbsMesh TessellateAdaptive(BSplineSurface surface, IReadOnlyList<IReadOnlyList<NurbsTrimVertex>> boundaries,
        MeshTolerance tolerance, double? maximumSideLength = null, int maximumLinesPerAxis = SurfaceGridSubdivision.DefaultMaximumLines,
        bool reverseWinding = false) =>
        TessellateOrThrow(surface, boundaries, reverseWinding,
            window => NurbsMeshGrid.CreateAdaptive(surface, window, tolerance, maximumSideLength, maximumLinesPerAxis));

    /// <summary>Triangulates a trimmed spline using grid lines seeded by the chart's boundary curves.</summary>
    /// <param name="surface">The spline support of the face.</param>
    /// <param name="boundaries">Nonintersecting closed loops and their prescribed spatial chords.</param>
    /// <param name="chordHeight">The positive finite model-space sag for curve checks and grid refinement.</param>
    /// <param name="tangentAngleRadians">The optional curve tangent turn in [0, π]. Zero disables this criterion.</param>
    /// <param name="maximumSideLength">The requested spatial length of a sampled chord. Zero disables length-based seeding.</param>
    /// <param name="checkDiagonals">Whether boundary sampling should check the diagonal traces of a chart with straight sides.</param>
    /// <param name="maximumLinesPerAxis">The initial line budget for each axis. Cell and trim refinement may add lines.</param>
    /// <param name="reverseWinding">Whether to wind triangles against the surface normal.</param>
    /// <returns>The trimmed mesh with its grid and refinement diagnostics.</returns>
    /// <remarks>The resulting grid is refined at edge and diagonal midpoints. The prescribed spatial boundary chords remain in the mesh.</remarks>
    public static TrimmedNurbsMesh TessellateByBoundarySampling(BSplineSurface surface,
        IReadOnlyList<IReadOnlyList<NurbsTrimVertex>> boundaries, double chordHeight, double tangentAngleRadians = 0,
        double maximumSideLength = 0, bool checkDiagonals = true,
        int maximumLinesPerAxis = SurfaceGridSubdivision.DefaultMaximumLines, bool reverseWinding = false) =>
        TessellateOrThrow(surface, boundaries, reverseWinding,
            window => NurbsMeshGrid.CreateBoundarySampled(surface, window, chordHeight, tangentAngleRadians,
                maximumSideLength, maximumLinesPerAxis, checkDiagonals));

    private static TrimmedNurbsMesh TessellateOrThrow(BSplineSurface surface, IReadOnlyList<IReadOnlyList<NurbsTrimVertex>> boundaries,
        bool reverseWinding, Func<Bounds2d, NurbsMeshGrid> prepare)
    {
        try
        {
            return TessellateCore(surface, boundaries, reverseWinding, prepare);
        }
        catch (NurbsTrimRefusal refusal)
        {
            throw refusal.Cause;
        }
    }

    private static TrimmedNurbsMesh TessellateCore(BSplineSurface surface, IReadOnlyList<IReadOnlyList<NurbsTrimVertex>> boundaries,
        bool reverseWinding, Func<Bounds2d, NurbsMeshGrid> prepare)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(boundaries);
        var rings = new List<NurbsTrimVertex[]>();
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        var min = new Point2d(double.PositiveInfinity, double.PositiveInfinity);
        var max = new Point2d(double.NegativeInfinity, double.NegativeInfinity);
        foreach (var boundary in boundaries)
        {
            if (boundary is null)
                throw new NurbsTrimRefusal(NurbsMeshingFailureKind.InvalidBoundary,
                    new ArgumentException("A trim loop is missing.", nameof(boundaries)));
            var count = boundary.Count;
            if (count > 1 && boundary[0] == boundary[count - 1])
                count--;
            if (count < 3)
                continue;
            var ring = new NurbsTrimVertex[count];
            for (var i = 0; i < count; i++)
            {
                var sample = boundary[i];
                var (u, v) = sample.Parameters;
                if (!sample.IsFinite || u < u0 || u > u1 || v < v0 || v > v1)
                    throw new NurbsTrimRefusal(NurbsMeshingFailureKind.InvalidBoundary,
                        new ArgumentException("Trim samples must be finite with parameters in the active domain.", nameof(boundaries)));
                ring[i] = sample;
                min = new(Math.Min(min.X, u), Math.Min(min.Y, v));
                max = new(Math.Max(max.X, u), Math.Max(max.Y, v));
            }
            rings.Add(ring);
        }
        if (rings.Count == 0 || min.X >= max.X || min.Y >= max.Y)
            throw new NurbsTrimRefusal(rings.Count == 0 ? NurbsMeshingFailureKind.NoBoundaryLoops : NurbsMeshingFailureKind.LoopInsideCell,
                new ArgumentException("A trimmed face needs an outline with positive parameter extents.", nameof(boundaries)));

        try
        {
            var grid = prepare(new(min, max));
            return new NurbsGridClipping(surface, grid, reverseWinding).Build(rings);
        }
        catch (ArithmeticException error)
        {
            throw new NurbsTrimRefusal(NurbsMeshingFailureKind.SurfaceEvaluation, error);
        }
    }
}
