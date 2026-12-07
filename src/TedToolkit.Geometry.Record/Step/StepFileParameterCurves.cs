// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts file-level parameter curves from solidcore-record/src/step/model.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>A curve in the converted STEP U and V chart of a face support.</summary>
public abstract record StepFileUvCurve
{
    private StepFileUvCurve() { }

    /// <summary>A line whose direction is the displacement per authored curve parameter.</summary>
    public sealed record Line(Coordinate2 Origin, Coordinate2 Direction) : StepFileUvCurve;

    /// <summary>A conic parameterized in radians by center plus the cosine axis and sine axis.</summary>
    /// <remarks>Independent U and V unit scaling can make the two axes nonorthogonal.</remarks>
    public sealed record Conic(Coordinate2 Center, Coordinate2 CosineAxis, Coordinate2 SineAxis) : StepFileUvCurve;

    /// <summary>A spline with its STEP knots and weights. The control points have zero Z.</summary>
    public sealed record Spline(StepSplineCurveRecord Definition) : StepFileUvCurve;
}

/// <summary>A STEP parameter curve indexed by the edge that references it.</summary>
/// <param name="Id">The PCURVE instance.</param>
/// <param name="SurfaceId">The surface instance defining its chart.</param>
/// <param name="Curve">The authored curve in the converted surface chart.</param>
/// <param name="Trim">The outer trim's numeric selectors in their original order, when both are present.</param>
public sealed record StepFileParameterCurve(ulong Id, ulong SurfaceId, StepFileUvCurve Curve, TrimIntervalRecord? Trim);

/// <summary>Usable authored pcurves and their independent diagnostics.</summary>
/// <param name="ByEdge">The parameter curves for each explicit edge, in association order.</param>
/// <param name="FaceSurfaces">The original surface instance of each face with an explicit support.</param>
/// <param name="Diagnostics">Failures scoped to an individual pcurve or edge index entry.</param>
public sealed record StepFileParameterCurveIndex(
    ImmutableSortedDictionary<ulong, ImmutableArray<StepFileParameterCurve>> ByEdge,
    ImmutableSortedDictionary<ulong, ulong> FaceSurfaces, ImmutableArray<StepFileDiagnostic> Diagnostics)
{
    internal static StepFileParameterCurveIndex Empty { get; } = new(
        ImmutableSortedDictionary<ulong, ImmutableArray<StepFileParameterCurve>>.Empty,
        ImmutableSortedDictionary<ulong, ulong>.Empty, []);
}
