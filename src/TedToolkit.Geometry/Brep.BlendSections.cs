// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_solver/edge_section.rs and FilletBrep::calc_join_section_with_solvers.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The profile used to connect a blend's two section contacts.</summary>
public enum BrepBlendSectionKind
{
    /// <summary>A rational circular arc for equal-magnitude offsets.</summary>
    CircularRound,

    /// <summary>A straight segment between the two contacts.</summary>
    StraightChamfer,
}

/// <summary>One section contact in both the original support chart and model space.</summary>
public readonly record struct BrepBlendSectionContact(BrepFaceId Face, Point2d Parameters, Point3d Point);

/// <summary>Two support contacts whose signed offsets meet at the same center.</summary>
public readonly record struct BrepBlendSectionContacts(Point3d OffsetCenter, BrepBlendSectionContact First,
    BrepBlendSectionContact Second);

/// <summary>A blend profile and the contacts solved at one section plane.</summary>
/// <param name="Origin">The point of the selected edge that defines the section plane.</param>
/// <param name="PlaneNormal">The unit edge tangent defining the section plane.</param>
/// <param name="Contacts">The support contacts in the requested face order.</param>
/// <param name="Curve">The profile from the first contact to the second, parameterized over [0, 1].</param>
/// <remarks>The plane constrains the offset center. At a join, a neighboring support's contact can lie off the plane.</remarks>
public sealed record BrepBlendSection(Point3d Origin, Vector3d PlaneNormal, BrepBlendSectionContacts Contacts,
    BSplineCurve Curve);

/// <summary>A shared profile from the first blend and the second blend's contacts on the same center plane.</summary>
/// <remarks>Each blend keeps its own contacts and center for subsequent trimming.</remarks>
public sealed record BrepBlendJoinSection(BrepBlendSection Section, BrepBlendSectionContacts NeighborContacts);

public sealed partial class Brep
{
    /// <summary>Solves a round or chamfer section at the given station of a sharp two-face edge.</summary>
    /// <param name="offsets">The incident faces and model-space offsets measured along their natural chart normals.</param>
    /// <param name="edgeParameter">The spatial parameter inside the modeled edge interval.</param>
    /// <param name="kind">The profile to build from the two contacts.</param>
    /// <param name="section">The solved section, including its support UVs, on success.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for the contact equations.</param>
    /// <returns>True when a regular contact pair and profile can be constructed.</returns>
    /// <remarks>Contacts can extend beyond the current face trims. A circular round requires a common positive radius.
    /// The section uses the edge's in-domain tangent at an endpoint. The source topology is immutable.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID, offset, section kind, parameter, or tolerance is invalid.</exception>
    public bool TryCreateBlendEdgeSection(BrepBlendEdgeOffsets offsets, double edgeParameter, BrepBlendSectionKind kind,
        [NotNullWhen(true)] out BrepBlendSection? section, double tolerance = 1e-9)
    {
        ValidateBlendSectionInputs(offsets, kind, tolerance);
        var edge = GetEdge(offsets.Edge);
        if (!(double.IsFinite(edgeParameter) && edge.Interval.Contains(edgeParameter)))
            throw new ArgumentOutOfRangeException(nameof(edgeParameter));
        section = null;
        try
        {
            var jet = edge.Curve.EvaluateJet(edgeParameter,
                edgeParameter == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (jet.FirstDerivative.Length <= BinormalEffectiveZero || !jet.FirstDerivative.TryNormalizeDirection(out var normal) ||
                !TryReadBlendSectionContacts(offsets, edgeParameter, jet.Position, normal, stepOff: false, tolerance, out var contacts) ||
                !TryCreateBlendSectionProfile(offsets, kind, contacts, tolerance, out var curve))
                return false;
            section = new(jet.Position, normal, contacts, curve);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Solves the contacts of two blends in the section plane determined by the first edge at their joint.</summary>
    /// <param name="vertex">The endpoint shared by the two edges.</param>
    /// <param name="first">The edge and signed support offsets determining the section profile.</param>
    /// <param name="second">The neighboring edge and signed support offsets.</param>
    /// <param name="kind">The profile to build from the first edge's contacts.</param>
    /// <param name="join">The shared section and both contact pairs on success.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for the contact equations.</param>
    /// <returns>True when both contact pairs and the shared profile can be constructed.</returns>
    /// <remarks>Call this after selecting a Join corner. The offsets use the natural chart normals. Contacts are
    /// solved on the selected incident supports and can extend beyond their trims.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID, offset, section kind, or tolerance is invalid.</exception>
    public bool TryCreateBlendJoinSection(BrepVertexId vertex, BrepBlendEdgeOffsets first, BrepBlendEdgeOffsets second,
        BrepBlendSectionKind kind, [NotNullWhen(true)] out BrepBlendJoinSection? join, double tolerance = 1e-9)
    {
        if ((uint)vertex.Index >= (uint)_vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        ValidateBlendSectionInputs(first, kind, tolerance);
        ValidateBlendSectionInputs(second, kind, tolerance);
        join = null;
        var edge = GetEdge(first.Edge);
        if (first.Edge == second.Edge || !TryGetBlendSectionEndpoint(edge, vertex, out var parameter) ||
            !TryGetBlendSectionEndpoint(GetEdge(second.Edge), vertex, out var neighborParameter))
            return false;

        try
        {
            var jet = edge.Curve.EvaluateJet(parameter, parameter == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!TryReadBoundaryTangent(edge, parameter, jet, out var tangent) || !tangent.TryNormalizeDirection(out var normal) ||
                !TryReadBlendSectionContacts(first, parameter, jet.Position, normal, stepOff: true, tolerance, out var contacts) ||
                !TryReadBlendSectionContacts(second, neighborParameter, jet.Position, normal, stepOff: true, tolerance, out var neighbor) ||
                !TryCreateBlendSectionProfile(first, kind, contacts, tolerance, out var profile))
                return false;
            join = new(new(jet.Position, normal, contacts, profile), neighbor);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private void ValidateBlendSectionInputs(BrepBlendEdgeOffsets offsets, BrepBlendSectionKind kind, double tolerance)
    {
        ValidateBlendOffsetInputs(offsets);
        if (kind is not (BrepBlendSectionKind.CircularRound or BrepBlendSectionKind.StraightChamfer))
            throw new ArgumentOutOfRangeException(nameof(kind));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private static bool TryGetBlendSectionEndpoint(BrepEdge edge, BrepVertexId vertex, out double parameter)
    {
        parameter = edge.StartVertex == vertex ? edge.Interval.Min : edge.Interval.Max;
        return (edge.StartVertex == vertex) != (edge.EndVertex == vertex);
    }

    private bool TryReadBlendSectionContacts(BrepBlendEdgeOffsets offsets, double parameter, Point3d origin, Vector3d normal,
        bool stepOff, double tolerance, out BrepBlendSectionContacts contacts)
    {
        contacts = default;
        var radial = GetRadialEdgeUses(offsets.Edge);
        if (radial.Length != 2 || offsets.FirstFace == offsets.SecondFace)
            return false;
        var (first, second) = radial[0].Face == offsets.FirstFace ? (radial[0], radial[1]) : (radial[1], radial[0]);
        if (first.Face != offsets.FirstFace || second.Face != offsets.SecondFace ||
            !TryReadBlendSectionSupport(first, offsets.FirstOffset, parameter, stepOff, out var a) ||
            !TryReadBlendSectionSupport(second, offsets.SecondOffset, parameter, stepOff, out var b) ||
            !ExactRoundBuilder.TrySolveBlendSectionContacts(a, b, origin, normal, tolerance,
                out var center, out var firstPoint, out var secondPoint))
            return false;

        contacts = new(center, new(first.Face, firstPoint.Parameters, firstPoint.Point),
            new(second.Face, secondPoint.Parameters, secondPoint.Point));
        return true;
    }

    private bool TryReadBlendSectionSupport(BrepEdgeUseReference use, double offset, double parameter, bool stepOff,
        out RoundStationSupport support)
    {
        support = default;
        var face = GetFace(use.Face);
        if (face.ProceduralBlend is not null ||
            !TryGetEdgeUseBinormal(use, parameter, new(use.Face, false), out var frame, projectWhenTrimMissing: true))
            return false;

        var seed = frame.SurfaceParameters;
        support = ReadJoinPlane(face) is { } plane ? new(new(plane, offset), seed) : ReadSpineSupport(face, offset, seed);
        if (!stepOff || offset == 0)
            return true;
        var target = frame.Point.Along(frame.Binormal, Math.Abs(offset));
        if (!target.IsFinite || !new SurfaceProjector(support.Support.Surface).TryProject(target, out var drop, hint: seed))
            return false;
        support = support with { Seed = drop.Parameters };
        return true;
    }

    private static bool TryCreateBlendSectionProfile(BrepBlendEdgeOffsets offsets, BrepBlendSectionKind kind,
        BrepBlendSectionContacts contacts, double tolerance, [NotNullWhen(true)] out BSplineCurve? curve)
    {
        curve = null;
        var a = contacts.First.Point;
        var b = contacts.Second.Point;
        if (a == b)
            return false;
        if (kind == BrepBlendSectionKind.StraightChamfer)
        {
            curve = new LineSegment3d(a, b).ToBSplineCurve();
            return true;
        }
        var radius = Math.Abs(offsets.FirstOffset);
        return radius > 0 && radius == Math.Abs(offsets.SecondOffset) &&
            Math.Abs(a.OffsetFrom(contacts.OffsetCenter).Length - radius) <= tolerance &&
            Math.Abs(b.OffsetFrom(contacts.OffsetCenter).Length - radius) <= tolerance &&
            ExactRoundBuilder.TryReadRoundSkinSection(contacts.OffsetCenter, a, b, out curve);
    }
}
