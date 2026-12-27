// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype.rs::smooth, doc/src/forms.rs::editable_control,
// feature-forms/src/smooth.rs::smooth_points and engine/src/forms_prototype.rs::set_hierarchical.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class FormControlCage3d
{
    /// <summary>Smooths visible controls on their editing levels and fits the resulting positions back to cage details.</summary>
    /// <param name="splits">Logical face splits in authoring order, including retired slot IDs in the numbering.</param>
    /// <param name="levels">Existing details and sharpness overrides from the base through the evaluator. Empty starts a clean hierarchy.</param>
    /// <param name="vertices">Distinct visible control IDs. Empty selects every visible control on the skin.</param>
    /// <param name="previewLevels">Display subdivisions before limit evaluation, zero through four.</param>
    /// <param name="surface">Step and fit limit positions if true, evaluator controls if false.</param>
    /// <param name="edited">Replacement levels in authoring order, empty on refusal.</param>
    /// <param name="weights">One weight in [0, 1] per pick. Omit for unit weights.</param>
    /// <param name="mode">Interior smoothing rule.</param>
    /// <param name="strength">Fraction of a full weighted step, above zero and at most one.</param>
    /// <param name="iterations">One through 100 simultaneous steps.</param>
    /// <param name="mirrorPartners">Reciprocal evaluator IDs for sharing weights. Omitted trailing indices pair with themselves.</param>
    /// <param name="fixedBoundary">Indices removed from the selection after weight sharing.</param>
    /// <param name="frozen">Visible controls to keep at their original evaluator positions during the fit.</param>
    /// <param name="deletedFaces">Distinct active logical slots removed together after subdivision.</param>
    /// <param name="creases">Base edge sharpness before level overrides.</param>
    /// <param name="cornerSharpness">Optional sharpness per original control.</param>
    /// <param name="cancellationToken">Cancels replay, smoothing handoff or fitting.</param>
    /// <returns>True if a control moved and the edit fits the hierarchy and response budgets.</returns>
    /// <remarks>All depths take a simultaneous step in the shared evaluator frame. Each control uses the
    /// neighbourhood of its birth level, including hidden neighbours. A pair shares its larger weight.
    /// The partner table controls pick expansion only. Positions are solved in local coordinates.</remarks>
    /// <exception cref="OperationCanceledException">The edit was cancelled.</exception>
    public bool TrySmoothRefinedSelection(ReadOnlySpan<FormFaceRefinement> splits, ReadOnlySpan<FormCageLevel> levels,
        ReadOnlySpan<int> vertices, int previewLevels, bool surface, out ImmutableArray<FormCageLevel> edited,
        ImmutableArray<double> weights = default, FormCageSmoothing mode = FormCageSmoothing.Smooth,
        double strength = .5, int iterations = 1, ReadOnlySpan<int> mirrorPartners = default,
        ReadOnlySpan<int> fixedBoundary = default, ReadOnlySpan<int> frozen = default,
        ReadOnlySpan<int> deletedFaces = default, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default, CancellationToken cancellationToken = default) =>
        TrySmoothLevelFit(splits, levels, vertices, previewLevels, surface, out edited, weights, mode,
            strength, iterations, mirrorPartners, null, fixedBoundary, frozen, deletedFaces, creases,
            cornerSharpness, cancellationToken);

    /// <summary>Fits a mirrored smoothing step to the details of an existing quad hierarchy.</summary>
    /// <param name="splits">Logical face splits in authoring order, including retired slot IDs in the numbering.</param>
    /// <param name="levels">Existing details and sharpness overrides from the base through the evaluator. Empty starts a clean hierarchy.</param>
    /// <param name="vertices">Distinct visible control IDs. Empty selects every visible control on the skin.</param>
    /// <param name="previewLevels">Display subdivisions before limit evaluation, zero through four.</param>
    /// <param name="surface">Step and fit limit positions if true, evaluator controls if false.</param>
    /// <param name="edited">Replacement levels in authoring order, empty on refusal.</param>
    /// <param name="weights">One weight in [0, 1] per pick. Omit for unit weights.</param>
    /// <param name="mode">Interior smoothing rule.</param>
    /// <param name="strength">Fraction of a full weighted step, above zero and at most one.</param>
    /// <param name="iterations">One through 100 simultaneous steps.</param>
    /// <param name="mirror">The authored plane in the local cage frame with a unit normal.</param>
    /// <param name="partners">The current reciprocal mirror table, including hidden evaluator stations.</param>
    /// <param name="fixedBoundary">Indices removed from the selection after weight sharing.</param>
    /// <param name="frozen">Visible controls to keep at their original evaluator positions during the fit.</param>
    /// <param name="deletedFaces">Distinct active logical slots removed together after subdivision.</param>
    /// <param name="creases">Base edge sharpness before level overrides.</param>
    /// <param name="cornerSharpness">Optional sharpness per original control.</param>
    /// <param name="cancellationToken">Cancels replay, smoothing handoff or fitting.</param>
    /// <returns>True if a control moved and the edit fits the hierarchy and response budgets.</returns>
    /// <remarks>All depths take a simultaneous step in the shared evaluator frame. Each control uses the
    /// neighbourhood of its birth level, including hidden neighbours. A pair shares its larger weight.
    /// After smoothing, remove frozen picks and project the remaining targets once in their requested
    /// space. The fit preserves frozen evaluator positions. The mirrored evaluator must retain the
    /// supplied correspondence, including face winding, logical charts, sharpness and control depths.
    /// Edits requiring a different partner assignment are refused.</remarks>
    /// <exception cref="OperationCanceledException">The edit was cancelled.</exception>
    public bool TryFitRefinedSmoothSelection(ReadOnlySpan<FormFaceRefinement> splits, ReadOnlySpan<FormCageLevel> levels,
        ReadOnlySpan<int> vertices, int previewLevels, bool surface, Plane3d mirror,
        ReadOnlySpan<int> partners, out ImmutableArray<FormCageLevel> edited,
        ImmutableArray<double> weights = default, FormCageSmoothing mode = FormCageSmoothing.Smooth,
        double strength = .5, int iterations = 1,
        ReadOnlySpan<int> fixedBoundary = default, ReadOnlySpan<int> frozen = default,
        ReadOnlySpan<int> deletedFaces = default, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default, CancellationToken cancellationToken = default) =>
        TrySmoothLevelFit(splits, levels, vertices, previewLevels, surface, out edited, weights, mode,
            strength, iterations, partners, mirror, fixedBoundary, frozen, deletedFaces, creases,
            cornerSharpness, cancellationToken);

    private bool TrySmoothLevelFit(ReadOnlySpan<FormFaceRefinement> splits, ReadOnlySpan<FormCageLevel> levels,
        ReadOnlySpan<int> vertices, int previewLevels, bool surface, out ImmutableArray<FormCageLevel> edited,
        ImmutableArray<double> weights, FormCageSmoothing mode, double strength, int iterations,
        ReadOnlySpan<int> mirrorPartners, Plane3d? mirror, ReadOnlySpan<int> fixedBoundary, ReadOnlySpan<int> frozen,
        ReadOnlySpan<int> deletedFaces, ReadOnlySpan<SubdivisionCrease> creases, ReadOnlySpan<double> cornerSharpness,
        CancellationToken cancellationToken)
    {
        edited = [];
        cancellationToken.ThrowIfCancellationRequested();
        if (previewLevels is < 0 or > 4 || !weights.IsDefault && weights.Length != vertices.Length ||
            !TryBuildLevelLayout(splits, out var layout, deletedFaces, levels, creases, cornerSharpness, cancellationToken))
            return false;

        var birth = layout.ControlLevels;
        if (vertices.Length > birth.Length || mirrorPartners.Length > birth.Length || fixedBoundary.Length > birth.Length)
            return false;
        var selected = new double[birth.Length];
        Array.Fill(selected, -1d);
        if (vertices.IsEmpty)
        {
            foreach (var cycle in layout.Skin.Faces)
                foreach (var index in cycle)
                    if (birth[index] >= 0)
                        selected[index] = 1;
        }
        else
        {
            for (var i = 0; i < vertices.Length; i++)
            {
                var index = vertices[i];
                var weight = weights.IsDefault ? 1 : weights[i];
                if ((uint)index >= (uint)birth.Length || birth[index] < 0 || selected[index] >= 0 ||
                    weight is not (>= 0 and <= 1))
                    return false;
                selected[index] = weight;
            }
        }

        // Merge before dropping fixed controls. A zero-weight pick still
        // participates in pair expansion and the smoothing kernel's sharp runs.
        for (var i = 0; i < mirrorPartners.Length; i++)
        {
            var partner = mirrorPartners[i];
            if ((uint)partner >= (uint)mirrorPartners.Length || mirrorPartners[partner] != i)
                return false;
            if (i < partner)
                selected[i] = selected[partner] = Math.Max(selected[i], selected[partner]);
        }
        foreach (var index in fixedBoundary)
        {
            if ((uint)index >= (uint)selected.Length)
                return false;
            selected[index] = -1;
        }

        // Keep the empty levels: crease decay depends on the distance from
        // each level to the evaluator, even for a selection on the base alone.
        var groups = new List<FormControlWeight>?[layout.Levels.Length];
        for (var id = 0; id < selected.Length; id++)
            if (selected[id] >= 0 && birth[id] >= 0)
                (groups[birth[id]] ??= []).Add(new(id, selected[id]));
        var moving = new FormCageSmoothSelection[groups.Length];
        for (var i = 0; i < moving.Length; i++)
            moving[i] = new(layout.Levels[i], groups[i] is { } group ? [.. group] : []);

        cancellationToken.ThrowIfCancellationRequested();
        if (!TryResponseValues(layout.Evaluator, previewLevels, surface, out var displayed) ||
            !TrySmoothRefinedControls(displayed, layout.Skin, moving, mode, strength, iterations, out var targets) ||
            targets.Length is 0 or > 256)
            return false;

        if (levels.IsEmpty)
            levels = new FormCageLevel[layout.Levels.Length];
        if (mirror is not { } plane)
            return TryFitRefinedPoints(levels, birth.AsSpan(), targets, previewLevels, surface, out edited, frozen,
                creases, cornerSharpness, cancellationToken);

        // set_hierarchical receives the edits after without_frozen. In contrast
        // to the base surface route it projects only the requested stations.
        if (mirrorPartners.Length != birth.Length || frozen.Length > birth.Length)
            return false;
        var held = new HashSet<int>();
        foreach (var id in frozen)
            if ((uint)id >= (uint)birth.Length || !held.Add(id))
                return false;
        foreach (var id in held)
            if (!held.Contains(mirrorPartners[id]))
                return false;
        var active = Array.FindAll(targets, move => !held.Contains(move.Index));
        if (active.Length == 0 || !TryMirrorSmoothTargets(active, plane, mirrorPartners, out var projected) ||
            !TryFitRefinedPoints(levels, birth.AsSpan(), projected, previewLevels, surface, out var candidate,
                frozen, creases, cornerSharpness, cancellationToken) ||
            !TryReplayLevels(candidate.Length - 1, candidate.AsSpan(), out var updated,
                creases, cornerSharpness, cancellationToken) ||
            !KeepsSmoothReflection(layout, updated, plane, mirrorPartners, cancellationToken))
            return false;

        cancellationToken.ThrowIfCancellationRequested();
        edited = candidate;
        return true;
    }

    // Only offsets have changed. Validate the new evaluator against the same
    // complete ID map before releasing any authored details to the caller.
    private static bool KeepsSmoothReflection(FormLevelLayout layout, CatmullClarkRefinement updated,
        Plane3d mirror, ReadOnlySpan<int> partners, CancellationToken cancellationToken)
    {
        var controls = updated.Controls;
        if (partners.Length != controls.Length || !mirror.Normal.TryGetLengthAndDirection(out _, out var normal))
            return false;

        const double tolerance = 2e-6;
        static (long, long, long) Cell(Point3d p) => ((long)Math.Floor(p.X / tolerance),
            (long)Math.Floor(p.Y / tolerance), (long)Math.Floor(p.Z / tolerance));

        var bins = new Dictionary<(long, long, long), List<int>>();
        for (var i = 0; i < controls.Length; i++)
        {
            if (layout.ControlLevels[i] != layout.ControlLevels[partners[i]] ||
                updated.CornerSharpness[i] != updated.CornerSharpness[partners[i]])
                return false;
            var key = Cell(controls[i]);
            if (!bins.TryGetValue(key, out var bucket))
                bins.Add(key, bucket = []);
            if (bucket.Count >= 32)
                return false;
            foreach (var id in bucket)
                if (controls[id] == controls[i])
                    return false;
            bucket.Add(i);
        }

        // Recheck the nearest image with the same bounded neighbourhood and
        // lowest-ID tie rule as symmetry.rs::rederive. Reject a partner swap.
        var offset = normal.Dot(mirror.Origin.OffsetFrom(default));
        for (var i = 0; i < controls.Length; i++)
        {
            if (i % 256 == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var point = controls[i];
            var image = point.Along(normal, 2 * (offset - normal.Dot(point.OffsetFrom(default))));
            var best = partners[i];
            var distance = Math.Sqrt(image.OffsetFrom(controls[best]).LengthSquared);
            if (!(distance <= tolerance))
                return false;
            var (x, y, z) = Cell(image);
            for (var u = x - 1; u <= x + 1; u++)
            for (var v = y - 1; v <= y + 1; v++)
            for (var w = z - 1; w <= z + 1; w++)
                if (bins.TryGetValue((u, v, w), out var bucket))
                    foreach (var id in bucket)
                    {
                        var gap = Math.Sqrt(image.OffsetFrom(controls[id]).LengthSquared);
                        if (gap < distance || gap == distance && id < best)
                            return false;
                    }
        }

        var edges = new Dictionary<(int, int), double>();
        foreach (var (edge, sharpness) in updated.Creases)
            edges.Add(edge.Key, sharpness);
        foreach (var ((a, b), value) in edges)
            if (edges.GetValueOrDefault(new CageEdge(partners[a], partners[b]).Key) != value)
                return false;

        var faces = new HashSet<CageQuad>();
        foreach (var face in updated.Faces)
            faces.Add(Cycle(face[0], face[1], face[2], face[3]));
        foreach (var face in updated.Faces)
        {
            var a = partners[face[0]];
            var b = partners[face[1]];
            var c = partners[face[2]];
            var d = partners[face[3]];
            if (!(a == face[0] && b == face[1] && c == face[2] && d == face[3]) &&
                !faces.Contains(Cycle(d, c, b, a)))
                return false;
        }

        // Logical charts can have more than four controls along a junction.
        // Their identity is the set of visible IDs, independent of winding.
        var visible = new SortedSet<int[]>(Comparer<int[]>.Create((x, y) => x.AsSpan().SequenceCompareTo(y)));
        foreach (var face in layout.Skin.Faces)
        {
            var cycle = face.ToArray();
            Array.Sort(cycle);
            visible.Add(cycle);
        }
        foreach (var cycle in visible)
        {
            var image = new int[cycle.Length];
            for (var i = 0; i < image.Length; i++)
                image[i] = partners[cycle[i]];
            Array.Sort(image);
            if (!visible.Contains(image))
                return false;
        }
        return true;

        static CageQuad Cycle(int a, int b, int c, int d)
        {
            var first = Math.Min(Math.Min(a, b), Math.Min(c, d));
            if (first == a)
                return new(a, b, c, d);
            if (first == b)
                return new(b, c, d, a);
            return first == c ? new(c, d, a, b) : new(d, a, b, c);
        }
    }
}
