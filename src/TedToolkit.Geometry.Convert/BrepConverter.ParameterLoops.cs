using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Identifies an oriented edge occurrence used to assemble a portable trim loop.</summary>
/// <param name="Edge">The index of the edge in the supplied record edge table.</param>
/// <param name="IsReversed">Whether the boundary traverses the edge backwards.</param>
/// <param name="AuthoredCurve">A producer's optional UV spline in the modeled edge parameters.</param>
/// <param name="EdgeTolerance">An optional larger model-space tolerance specific to this occurrence.</param>
public readonly record struct ParameterLoopUse(int Edge, bool IsReversed = false,
    UvCurveRecord? AuthoredCurve = null, double EdgeTolerance = 0);

public static partial class BrepConverter
{
    /// <summary>Builds a portable trim loop from modeled edge records in traversal order.</summary>
    /// <param name="surface">The surface supplying the output loop's UV coordinates.</param>
    /// <param name="edges">The edge table referenced by the occurrences in <paramref name="boundary"/>.</param>
    /// <param name="boundary">The edge occurrences in boundary traversal order.</param>
    /// <param name="loop">The portable loop with the same edge indices and directions on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance, at most 1000 model units.</param>
    /// <param name="faceDomain">The optional modeled rectangle used to select the loop's width at poles.</param>
    /// <returns>True when every occurrence has an authored or recoverable exact UV spline.</returns>
    /// <remarks>The loop may have UV jumps at poles. The caller supplies the subsequent topology validation.</remarks>
    /// <exception cref="ArgumentNullException">The surface, edge table, or one of its referenced edges is null.</exception>
    /// <exception cref="ArgumentException">An occurrence or curve record is invalid.</exception>
    /// <exception cref="NotSupportedException">A referenced surface or curve has no supported representation.</exception>
    public static bool TryRecoverExactParameterLoop(ISurface3d surface, IReadOnlyList<EdgeRecord> edges,
        ReadOnlySpan<ParameterLoopUse> boundary, [NotNullWhen(true)] out LoopRecord? loop,
        double tolerance = 1e-7, Bounds2d? faceDomain = null) =>
        TryBuildParameterLoop(surface, edges, boundary, out loop, tolerance, faceDomain, fitMissing: false);

    /// <summary>Builds a portable trim loop, fitting UV splines when the modeled edges lack exact trims.</summary>
    /// <param name="surface">The surface in the modeled UV chart.</param>
    /// <param name="edges">The modeled edge table used by the boundary occurrences.</param>
    /// <param name="boundary">The edge occurrences in boundary traversal order.</param>
    /// <param name="loop">The portable loop on success, retaining edge indices and orientation.</param>
    /// <param name="tolerance">The finite positive model-space lift tolerance, at most 1000 model units.</param>
    /// <param name="faceDomain">The optional modeled chart rectangle used to bound fitted trims.</param>
    /// <returns>True when the loop's UV curves can be recovered within the sampled lift tolerance.</returns>
    /// <exception cref="ArgumentException">A table, occurrence, surface, or fitting argument is invalid.</exception>
    /// <exception cref="NotSupportedException">A curve or surface has no supported representation.</exception>
    public static bool TryRecoverFittedParameterLoop(ISurface3d surface, IReadOnlyList<EdgeRecord> edges,
        ReadOnlySpan<ParameterLoopUse> boundary, [NotNullWhen(true)] out LoopRecord? loop,
        double tolerance = 1e-7, Bounds2d? faceDomain = null) =>
        TryBuildParameterLoop(surface, edges, boundary, out loop, tolerance, faceDomain, fitMissing: true);

    internal static bool TryRecoverStepSplineLoop(BSplineSurface surface, IReadOnlyList<EdgeRecord> edges,
        ReadOnlySpan<ParameterLoopUse> boundary, [NotNullWhen(true)] out LoopRecord? loop,
        double tolerance, Bounds2d? faceDomain, double shortKnotSpanLimit) =>
        TryBuildParameterLoop(surface, edges, boundary, out loop, tolerance, faceDomain, fitMissing: true,
            shortKnotSpanLimit: shortKnotSpanLimit);

    internal static bool TryRecoverFittedParameterLoop(SurfaceSplineForm form, IReadOnlyList<EdgeRecord> edges,
        ReadOnlySpan<ParameterLoopUse> boundary, [NotNullWhen(true)] out LoopRecord? loop, double tolerance) =>
        TryBuildParameterLoop(form.Spline, edges, boundary, out loop, tolerance, form.ModeledDomain, fitMissing: true, analyticForm: form);

    internal static bool TryRecoverTrackedSplineParameterLoop(BSplineSurface spline, IReadOnlyList<EdgeRecord> edges,
        ReadOnlySpan<ParameterLoopUse> boundary, [NotNullWhen(true)] out LoopRecord? loop, double tolerance)
    {
        loop = null;
        if (boundary.Length < 2)
            return false;

        var uses = ReadParameterUses(edges, boundary, []);
        var original = new ICurve2d[uses.Length];
        var missing = -1;
        for (var i = 0; i < uses.Length; i++)
        {
            var use = uses[i];
            if (use.AuthoredCurve is { } authored)
                original[i] = authored;
            else if (SurfaceParameterCurves.TryRecoverFittedEdge(spline, use.Edge, out var recovered, tolerance, null))
                original[i] = recovered;
            else if (missing >= 0)
                return false;
            else
                missing = i;
        }
        if (missing < 0)
            return false;

        var before = (missing + uses.Length - 1) % uses.Length;
        var after = (missing + 1) % uses.Length;
        var start = SurfaceParameterCurves.TrackUseEnd(original[before], uses[before].Edge.IsReversed, end: true);
        var end = SurfaceParameterCurves.TrackUseEnd(original[after], uses[after].Edge.IsReversed, end: false);
        var edge = uses[missing].Edge;
        if (edge.IsReversed)
            (start, end) = (end, start);
        var periodic = new PeriodicSplineSurface3d(spline);
        if (!SurfaceParameterCurves.TryTrackSplineTrim(periodic, edge, start, end, tolerance, out var fitted))
            return false;

        var range = edge.Interval;
        // In the missing slot, only the neighbors' endpoints describe the original chart placement.
        original[missing] = new BSplineCurve2d(1, [start, end], [range.Min, range.Min, range.Max, range.Max]);
        var periods = new Vector2d(periodic.IsPeriodicU ? periodic.DomainU.Length : 0,
            periodic.IsPeriodicV ? periodic.DomainV.Length : 0);
        if (!SurfaceParameterCurves.TryInstallTrackedTrim(original, uses, missing, fitted, periods, out var installed))
            return false;
        loop = WriteParameterLoop(boundary, installed);
        return true;
    }

    internal static int GetDistantPeriodicSplineTrimLimit(int boundaryLength)
    {
        if (boundaryLength is < 2 or > SurfaceParameterCurves.MaximumBoundaryUses)
            return 0;

        // Each installation revisits the whole loop. Budget two installations at the largest
        // supported loop. Pending neighbors also limit the number of independent occurrences.
        const int visitBudget = 2 * SurfaceParameterCurves.MaximumBoundaryUses;
        return Math.Min(visitBudget / boundaryLength, boundaryLength / 2);
    }

    internal static bool TryReplaceDistantSplineParameterTrims(PeriodicSplineSurface3d surface,
        IReadOnlyList<EdgeRecord> edges, ParameterLoopUse[] boundary, ReadOnlySpan<int> indices, double tolerance,
        [NotNullWhen(true)] out ParameterLoopUse[]? repaired)
    {
        repaired = null;
        if (boundary.Length is < 2 or > SurfaceParameterCurves.MaximumBoundaryUses || indices.IsEmpty)
            return false;

        var limit = surface.IsPeriodicU || surface.IsPeriodicV ? GetDistantPeriodicSplineTrimLimit(boundary.Length) : 2;
        if (indices.Length > limit)
            return false;

        var previous = -1;
        foreach (var index in indices)
        {
            if (index <= previous || index >= boundary.Length)
                return false;
            previous = index;
        }

        var uses = ReadParameterUses(edges, boundary, []);
        var original = new ICurve2d[uses.Length];
        for (var i = 0; i < uses.Length; i++)
        {
            var use = uses[i];
            if (use.AuthoredCurve is { } authored)
                original[i] = authored;
            else if (SurfaceParameterCurves.TryRecoverFittedEdge(surface.Spline, use.Edge, out var fitted, tolerance, null))
                original[i] = fitted;
            else
                return false;
        }
        var installed = original;
        for (var i = 0; i < indices.Length; i++)
        {
            var index = indices[i];
            var before = (index + uses.Length - 1) % uses.Length;
            var after = (index + 1) % uses.Length;
            var waiting = indices[(i + 1)..];
            // Both neighboring pcurves must be usable before they supply the endpoint chart.
            if (waiting.Contains(before) || waiting.Contains(after) ||
                !SurfaceParameterCurves.TryReplaceDistantSplineTrim(surface, installed, uses, index, tolerance, out var next))
                return false;
            installed = next;
        }

        repaired = new ParameterLoopUse[boundary.Length];
        for (var i = 0; i < repaired.Length; i++)
        {
            var use = boundary[i];
            repaired[i] = ReferenceEquals(original[i], installed[i]) && use.AuthoredCurve is not null
                ? use
                : use with { AuthoredCurve = UvCurveConverter.ToRecord(installed[i]) };
        }
        return true;
    }

    private static bool TryBuildParameterLoop(ISurface3d surface, IReadOnlyList<EdgeRecord> edges,
        ReadOnlySpan<ParameterLoopUse> boundary, [NotNullWhen(true)] out LoopRecord? loop,
        double tolerance, Bounds2d? faceDomain, bool fitMissing, SurfaceSplineForm? analyticForm = null,
        double shortKnotSpanLimit = 0)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(edges);
        if (boundary.Length > SurfaceParameterCurves.MaximumBoundaryUses)
            throw new ArgumentOutOfRangeException(nameof(boundary));

        var uses = ReadParameterUses(edges, boundary, []);
        loop = null;
        ICurve2d[]? recovered;
        if (analyticForm is not null)
            SurfaceParameterCurves.TryRecoverFittedLoop(analyticForm, uses, out recovered, tolerance);
        else if (shortKnotSpanLimit > 0)
            SurfaceParameterCurves.TryRecoverFittedStepLoop(surface, uses, out recovered, tolerance, faceDomain, shortKnotSpanLimit);
        else if (fitMissing)
            SurfaceParameterCurves.TryRecoverFittedLoop(surface, uses, out recovered, tolerance, faceDomain);
        else
            SurfaceParameterCurves.TryRecoverLoop(surface, uses, out recovered, tolerance, faceDomain);
        if (recovered is null)
            return false;
        loop = WriteParameterLoop(boundary, recovered);
        return true;
    }

    /// <summary>Builds portable trim loops on a cylindrical or conical multi-turn form.</summary>
    /// <param name="form">The spline support and axis created by <see cref="SurfaceSplineForm.CreateWound"/>.</param>
    /// <param name="edges">The edge table referenced by the boundary occurrences.</param>
    /// <param name="boundaries">Ordered edge occurrences for each loop.</param>
    /// <param name="loops">The loops in their input order and with the same edge indices and directions on success.</param>
    /// <param name="tolerance">The finite positive model-space tracing tolerance, at most 1000 model units.</param>
    /// <returns>True when all trims can be recovered and placed on a unique turn of the face.</returns>
    /// <exception cref="ArgumentNullException">The form, edge table, boundaries, or one of their elements is null.</exception>
    /// <exception cref="ArgumentException">The form, an edge occurrence, or a curve record is invalid.</exception>
    /// <exception cref="NotSupportedException">A curve record has no supported representation.</exception>
    public static bool TryRecoverWoundParameterLoops(SurfaceSplineForm form, IReadOnlyList<EdgeRecord> edges,
        IReadOnlyList<IReadOnlyList<ParameterLoopUse>> boundaries, [NotNullWhen(true)] out LoopRecord[]? loops,
        double tolerance = 1e-7)
    {
        ArgumentNullException.ThrowIfNull(form);
        ArgumentNullException.ThrowIfNull(edges);
        ArgumentNullException.ThrowIfNull(boundaries);
        var count = 0;
        foreach (var boundary in boundaries)
        {
            ArgumentNullException.ThrowIfNull(boundary);
            if (boundary.Count == 0 || boundary.Count > SurfaceParameterCurves.MaximumBoundaryUses - count)
                throw new ArgumentOutOfRangeException(nameof(boundaries));
            count += boundary.Count;
        }
        var records = new ParameterLoopUse[boundaries.Count][];
        var uses = new SurfaceParameterEdgeUse[boundaries.Count][];
        var read = new Dictionary<int, BrepEdge>();
        for (var i = 0; i < boundaries.Count; i++)
        {
            records[i] = [.. boundaries[i]];
            uses[i] = ReadParameterUses(edges, records[i], read);
        }
        loops = null;
        if (!SurfaceParameterCurves.TryRecoverWoundLoops(form, uses, out var recovered, tolerance))
            return false;
        loops = new LoopRecord[records.Length];
        for (var i = 0; i < records.Length; i++)
            loops[i] = WriteParameterLoop(records[i], recovered[i]);
        return true;
    }

    private static SurfaceParameterEdgeUse[] ReadParameterUses(IReadOnlyList<EdgeRecord> edges,
        ReadOnlySpan<ParameterLoopUse> boundary, Dictionary<int, BrepEdge> read)
    {
        var uses = new SurfaceParameterEdgeUse[boundary.Length];
        for (var i = 0; i < uses.Length; i++)
        {
            var use = boundary[i];
            if (use.Edge < 0 || use.Edge >= edges.Count)
                throw new ArgumentOutOfRangeException(nameof(boundary), $"Occurrence {i} references edge {use.Edge}.");
            if (!read.TryGetValue(use.Edge, out var edge))
            {
                var record = edges[use.Edge];
                ArgumentNullException.ThrowIfNull(record);
                if (!(record.Start < record.End))
                    throw new ArgumentException($"Edge {use.Edge} must have an increasing modeled interval.", nameof(edges));
                edge = ReadEdge(record);
                read.Add(use.Edge, edge);
            }
            uses[i] = new(new(edge.Curve, edge.Interval, use.IsReversed),
                use.AuthoredCurve is { } authored ? UvCurveConverter.ToKernel(authored) : null, use.EdgeTolerance);
        }
        return uses;
    }

    private static LoopRecord WriteParameterLoop(ReadOnlySpan<ParameterLoopUse> boundary, ICurve2d[] recovered)
    {
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(recovered.Length);
        for (var i = 0; i < recovered.Length; i++)
        {
            var use = boundary[i];
            trims.Add(new(use.Edge, null, use.IsReversed, UvCurveConverter.ToRecord(recovered[i])));
        }
        return new(trims.MoveToImmutable());
    }
}
