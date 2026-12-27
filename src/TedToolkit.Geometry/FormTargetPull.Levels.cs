// SPDX-FileCopyrightText: Copyright (c) 2026 The SolidCore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype/pull.rs::{place,pull}, forms_prototype.rs::set_hierarchical
// and engine/src/schema/forms_prototype.rs::PullNotMeasured.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Whether Form placement has a whole-surface offset measurement.</summary>
public enum FormPullVerdict
{
    /// <summary>The edit was placed without evaluating clearance.</summary>
    NotMeasured,
}

/// <summary>Why a Form placement omitted a clearance measurement.</summary>
public enum FormPullReason
{
    /// <summary>The Form uses a construction outside the base cage clearance model.</summary>
    FormKind,
}

/// <summary>A successful placement for which the limit-surface offset was not measured.</summary>
/// <param name="Offset">The requested, signed offset in millimetres.</param>
public readonly record struct FormPullNotMeasured(double Offset)
{
    /// <summary>Gets the explicit unmeasured verdict.</summary>
    public FormPullVerdict Verdict => FormPullVerdict.NotMeasured;

    /// <summary>Gets whether the requested separation was proved over the edited limit surface.</summary>
    public bool Reached => false;

    /// <summary>Gets the construction restriction that prevented measurement.</summary>
    public FormPullReason Reason => FormPullReason.FormKind;
}

/// <summary>A refined cage after placing reachable landings, including the replacement detail rows.</summary>
/// <param name="Levels">The new hierarchy levels in the same order as the input. Keep the original root and splits.</param>
/// <param name="Layout">Updated logical charts and evaluator, including held controls.</param>
/// <param name="Positions">Installed evaluator controls or displayed limit points in leader order.</param>
/// <param name="Clearance">The explicit hierarchy verdict and the original signed offset.</param>
public sealed record FormLevelPullFit(ImmutableArray<FormCageLevel> Levels, FormLevelLayout Layout,
    ImmutableArray<FormControlMove> Positions, FormPullNotMeasured Clearance);

public static partial class FormTargetPull
{
    /// <summary>Fits landed points at their original editing levels, holding frozen evaluator controls in place.</summary>
    /// <param name="body">Target solid or sheet in the same model frame as the authored cage.</param>
    /// <param name="root">Original base cage before applying any detail.</param>
    /// <param name="splits">Rectangular local splits in authoring order.</param>
    /// <param name="levels">Base and finer edits before this pull, or empty for an unedited hierarchy.</param>
    /// <param name="landed">Distinct successful landings in pick order. Supply one leader per orbit and omit frozen points.</param>
    /// <param name="offset">Requested signed offset in mm, from −1,000 to 1,000. Sheets require nonnegative offsets.</param>
    /// <param name="previewLevels">Additional preview subdivisions over the evaluator, zero through four.</param>
    /// <param name="surface">Whether landings address preview limit points instead of evaluator controls.</param>
    /// <param name="fit">Replacement levels, evaluated leader positions and clearance status, or null on refusal.</param>
    /// <param name="frozen">Distinct visible controls held in evaluator space. Freeze whole symmetry orbits.</param>
    /// <param name="symmetry">Optional circular binding of the current uniform evaluator.</param>
    /// <param name="creases">Base sharp edges before authored overrides.</param>
    /// <param name="cornerSharpness">One initial sharpness per root control or empty.</param>
    /// <param name="cancellationToken">Cancels while building the charts and fitting the sparse details.</param>
    /// <returns>True if the selected stations can be fitted within the refinement and response limits.
    /// Success leaves the original edits intact and reports <see cref="FormPullVerdict.NotMeasured"/>.</returns>
    /// <remarks>Use successful, reachable landings after wall, side, orbit and freeze selection.
    /// Both control and surface fits allow at most 256 expanded points including coupled holds, and
    /// four million point-triangle pairs. Every column uses the editing depth of a visible chart control.
    /// A hierarchy returns immediately after placement, without an offset proof or corrective raise.
    /// This operation covers ordinary quad charts in a common frame. It excludes trim walls, extrusions,
    /// surface matching, profile constraints and changes to the whole object's placement.</remarks>
    /// <exception cref="ArgumentException">The target geometry is invalid.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static bool TryFitLevelLandings(Brep body, FormControlCage3d root, ReadOnlySpan<FormFaceRefinement> splits,
        ReadOnlySpan<FormCageLevel> levels, ReadOnlySpan<FormControlMove> landed, double offset, int previewLevels,
        bool surface, [NotNullWhen(true)] out FormLevelPullFit? fit, ReadOnlySpan<int> frozen = default,
        FormCircularSymmetry3d? symmetry = null, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(root);
        fit = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (landed.Length is < 1 or > 256 || previewLevels is < 0 or > 4 || frozen.Length > FormControlCage3d.MaximumControls ||
            !root.TryBuildLevelLayout(splits, out var layout, levels: levels, creases: creases,
                cornerSharpness: cornerSharpness, cancellationToken: cancellationToken))
            return false;

        // A chart can hide points of its uniformly subdivided evaluator.
        // Only exposed controls can own columns, including frozen columns.
        var net = layout.Evaluator;
        var quads = new CageQuad[net.Faces.Length];
        for (var i = 0; i < quads.Length; i++)
        {
            var cycle = net.Faces[i];
            quads[i] = new(cycle[0], cycle[1], cycle[2], cycle[3]);
        }
        var cage = new FormControlCage3d(net.Controls.AsSpan(), quads);
        if (!TryLandingSet(cage, landed, offset, true, symmetry, out var moved))
            return false;
        var held = new HashSet<int>();
        foreach (var id in frozen)
            if ((uint)id >= (uint)layout.ControlLevels.Length || layout.ControlLevels[id] < 0 ||
                moved.Contains(id) || !held.Add(id))
                return false;
        if (symmetry is not null)
            foreach (var id in held)
                if (!held.Contains(symmetry.Partners[id]))
                    return false;
        foreach (var id in moved)
            if (layout.ControlLevels[id] < 0)
                return false;
        if (offset < 0 && PrepareBody(body).IsSheet)
            return false;

        var leaders = landed.ToArray();
        if (!TryPlacePartners(leaders, symmetry, out var targets))
            return false;
        if (levels.IsEmpty)
            levels = new FormCageLevel[layout.Levels.Length];
        if (!root.TryFitRefinedPoints(levels, layout.ControlLevels.AsSpan(), targets, previewLevels, surface, out var edited,
                frozen, creases, cornerSharpness, cancellationToken) ||
            !root.TryBuildLevelLayout(splits, out var installed, levels: edited.AsSpan(), creases: creases,
                cornerSharpness: cornerSharpness, cancellationToken: cancellationToken) ||
            !FormControlCage3d.TryReadLevelLandings(installed.Evaluator, previewLevels, surface, out var positions))
            return false;

        // place stops at the hierarchy branch before constructing the moved-face
        // region. A point can hit its target even though no surface proof ran.
        cancellationToken.ThrowIfCancellationRequested();
        fit = new(edited, installed, FinalLandings(leaders, positions), new(offset));
        return true;
    }
}

public sealed partial class FormControlCage3d
{
    internal static bool TryReadLevelLandings(CatmullClarkRefinement net, int levels, bool surface, out Point3d[] positions) =>
        TryResponseValues(net, levels, surface, out positions);
}
