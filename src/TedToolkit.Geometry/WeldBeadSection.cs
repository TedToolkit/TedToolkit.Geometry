// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/procedural_blend/bead.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The reason a weld bead section could not be constructed.</summary>
public enum WeldBeadSectionRefusal
{
    /// <summary>The section was accepted.</summary>
    None,
    /// <summary>The rail dimensions or wedge could not be read.</summary>
    Rails,
    /// <summary>The sagitta is nonfinite.</summary>
    Sagitta,
    /// <summary>The section would reach one of the supporting faces.</summary>
    FaceContact,
}

/// <summary>A weld bead section refusal and any usable fit found for the requested side.</summary>
/// <param name="Reason">The failed check.</param>
/// <param name="OpenLimit">The unsigned sagitta limit that would touch the support.</param>
/// <param name="SuggestedMagnitude">The largest representable sagitta magnitude below the limit.</param>
public readonly record struct WeldBeadSectionFailure(WeldBeadSectionRefusal Reason,
    double? OpenLimit = null, double? SuggestedMagnitude = null);

/// <summary>The transverse section of a weld bead between a pair of support rails.</summary>
public sealed partial class WeldBeadSection
{
    private readonly double _first;
    private readonly double _second;

    private WeldBeadSection(ExactChamfer rails, double first, double second, double sagitta)
    {
        Rails = rails;
        _first = first;
        _second = second;
        Sagitta = sagitta;
        var (sine, cosine) = Math.SinCos(rails.WedgeAngleRadians);
        Chord = Math.Sqrt(Math.Max(0, first * first + second * second - 2 * first * second * cosine));
        ToeAnglesRadians = (Math.Atan2(second * sine, first - second * cosine),
            Math.Atan2(first * sine, second - first * cosine));
    }

    /// <summary>Gets the reference wedge and rail sizes of the section.</summary>
    public ExactChamfer Rails { get; }

    /// <summary>Gets the arc's height above its chord, positive for a convex surface.</summary>
    public double Sagitta { get; }

    /// <summary>Gets the distance between the two rails.</summary>
    public double Chord { get; }

    /// <summary>Gets the angles between the chord and its two support faces in support order.</summary>
    public (double First, double Second) ToeAnglesRadians { get; }

    /// <summary>Gets the convex sagitta at which the arc starts to overhang a toe.</summary>
    public double ConvexOverhangLimit => Chord / 2 * Math.Tan(Math.Max(0,
        Math.PI / 2 - Math.Max(ToeAnglesRadians.First, ToeAnglesRadians.Second)) / 2);

    /// <summary>Creates a transverse section whose arc clears the two supporting faces.</summary>
    /// <param name="rails">The reference wedge and requested rail sizes.</param>
    /// <param name="sagitta">The arc's signed height over the chord. Zero makes a straight section.</param>
    /// <param name="section">The admitted section on success.</param>
    /// <param name="failure">The failed check and any sagitta fit.</param>
    /// <returns>True when the requested section is usable.</returns>
    public static bool TryCreate(ExactChamfer rails, double sagitta, [NotNullWhen(true)] out WeldBeadSection? section,
        out WeldBeadSectionFailure failure)
    {
        section = null;
        failure = new(WeldBeadSectionRefusal.Sagitta);
        if (!double.IsFinite(sagitta))
            return false;
        double first, second;
        try
        {
            (first, second) = rails.GetSetbacks();
        }
        catch (Exception error) when (error is InvalidOperationException or NotSupportedException)
        {
            failure = new(WeldBeadSectionRefusal.Rails);
            return false;
        }
        var candidate = new WeldBeadSection(rails, first, second, sagitta);
        var limit = candidate.GetSagittaLimit(sagitta < 0);
        if (!(Math.Abs(sagitta) < limit))
        {
            failure = new(WeldBeadSectionRefusal.FaceContact, limit, limit > 0 ? double.BitDecrement(limit) : 0);
            return false;
        }
        section = candidate;
        failure = default;
        return true;
    }

    /// <summary>Gets the unsigned, open sagitta limit of the selected curvature side.</summary>
    /// <param name="concave">True for the side that dips inward toward the joint.</param>
    /// <returns>The sagitta magnitude at which the arc would reach a support.</returns>
    public double GetSagittaLimit(bool concave)
    {
        var (first, second) = ToeAnglesRadians;
        var departure = concave ? Math.Min(first, second) : Math.PI - Math.Max(first, second);
        return Chord / 2 * Math.Tan(departure / 2);
    }

    /// <summary>Gets the nominal throat through the weld section.</summary>
    /// <returns>The distance from the joint to the flat chord or to the concave face, in model units.</returns>
    public double GetThroat()
    {
        var height = _first * _second * Math.Sin(Rails.WedgeAngleRadians) / Chord;
        if (Sagitta >= 0 || !WeldBeadGeometry.TryGetArcDimensions(Chord, Sagitta, out var radius, out _))
            return height;
        var root = -Chord / 2 + _first * Math.Cos(ToeAnglesRadians.First);
        var dip = Math.Abs(Sagitta);
        var below = radius - dip;
        var up = height + below;
        var reach = Math.Sqrt(root * root + up * up);
        if (reach > 0 && -below + radius * up / reach < 0)
            return Math.Min(Foot(-Chord / 2), Foot(Chord / 2));
        return (root * root + (height - dip) * (height - dip + 2 * radius)) / (reach + radius);

        double Foot(double position) => double.Hypot(root - position, height);
    }

    /// <summary>Gets the area between the support rails and the bead face in the transverse section.</summary>
    public double GetArea()
    {
        var triangle = .5 * _first * _second * Math.Sin(Rails.WedgeAngleRadians);
        var segment = WeldBeadGeometry.TryGetArcDimensions(Chord, Sagitta, out var radius, out var turn)
            ? .5 * radius * radius * (turn - Math.Sin(turn)) : 0;
        return triangle + Math.Sign(Sagitta) * segment;
    }

    /// <summary>Gets the equal leg size required to achieve the given nominal throat.</summary>
    /// <param name="throat">The requested nominal throat thickness.</param>
    /// <param name="wedgeAngleRadians">The angle between the support faces.</param>
    /// <param name="sagitta">The signed arc height. A concave section adds the dip to the required thickness.</param>
    /// <returns>The two equal leg lengths.</returns>
    public static double GetEqualLegForThroat(double throat, double wedgeAngleRadians, double sagitta) =>
        (throat + (sagitta < 0 ? Math.Abs(sagitta) : 0)) / Math.Cos(wedgeAngleRadians / 2);
}
