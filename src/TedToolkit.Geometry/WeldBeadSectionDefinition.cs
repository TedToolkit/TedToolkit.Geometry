// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts FootBlendDefinition::rebuild and recertify. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Rebuilds a weld section face from its joint, oriented supports and rigid placements.</summary>
public sealed class WeldBeadSectionDefinition : IBrepFaceLabel
{
    private readonly WeldBeadStationEvaluator _evaluator;

    /// <summary>Describes a weld face over one piece of its original joint.</summary>
    /// <param name="leader">The joint curve in the original modeling coordinates.</param>
    /// <param name="first">The first oriented support.</param>
    /// <param name="second">The second oriented support.</param>
    /// <param name="span">The leader's interval for this face.</param>
    /// <param name="firstLeg">The full-sized distance to the first toe.</param>
    /// <param name="secondLeg">The full-sized distance to the second toe.</param>
    /// <param name="sagitta">The full-sized signed height above the chord.</param>
    /// <param name="tolerance">The model-space tolerance used when fitting the sampled face.</param>
    /// <param name="ramp">The shaped-end law when the face covers an end zone.</param>
    /// <param name="placements">Rigid motions applied after rebuilding, in application order.</param>
    /// <exception cref="ArgumentNullException">The leader or a support is null.</exception>
    /// <exception cref="ArgumentException">The end zone has the wrong span, or a supplied placement has invalid axes.</exception>
    public WeldBeadSectionDefinition(ICurve3d leader, WeldBeadFootSolver first, WeldBeadFootSolver second, ParameterInterval span,
        double firstLeg, double secondLeg, double sagitta, double tolerance, WeldBeadEndRamp? ramp = null,
        ImmutableArray<Frame3d> placements = default)
    {
        _evaluator = new(leader, first, second);
        if (ramp is { } end &&
            (end.Shape == WeldBeadEnd.Square || new ParameterInterval(end.TipParameter, end.FullSectionParameter) != span))
            throw new ArgumentException("A shaped ramp must occupy the face's entire span.", nameof(ramp));
        Leader = leader;
        FirstSupport = first;
        SecondSupport = second;
        Span = span;
        FirstLeg = firstLeg;
        SecondLeg = secondLeg;
        Sagitta = sagitta;
        Tolerance = tolerance;
        Ramp = ramp;
        Placements = placements.IsDefault ? [] : placements;
        foreach (var placement in Placements)
            if (!placement.Origin.IsFinite || placement.CheckAxes() != FrameAxisIssues.None)
                throw new ArgumentException("A weld section placement must be rigid.", nameof(placements));
    }

    /// <summary>Gets the original joint curve.</summary>
    public ICurve3d Leader { get; }
    /// <summary>Gets the first oriented support at construction.</summary>
    public WeldBeadFootSolver FirstSupport { get; }
    /// <summary>Gets the second oriented support at construction.</summary>
    public WeldBeadFootSolver SecondSupport { get; }
    /// <summary>Gets the leader's interval for this face.</summary>
    public ParameterInterval Span { get; }
    /// <summary>Gets the full-sized leg on the first support.</summary>
    public double FirstLeg { get; }
    /// <summary>Gets the full-sized leg on the second support.</summary>
    public double SecondLeg { get; }
    /// <summary>Gets the full-sized signed height over the chord.</summary>
    public double Sagitta { get; }
    /// <summary>Gets the requested sample-fit tolerance.</summary>
    public double Tolerance { get; }
    /// <summary>Gets the end law for this face's span, when present.</summary>
    public WeldBeadEndRamp? Ramp { get; }
    /// <summary>Gets the rigid motions taken by the face, in application order.</summary>
    public ImmutableArray<Frame3d> Placements { get; }

    internal WeldBeadSectionDefinition WithPlacement(Frame3d placement) =>
        new(Leader, FirstSupport, SecondSupport, Span, FirstLeg, SecondLeg, Sagitta, Tolerance, Ramp, Placements.Add(placement));

    /// <summary>Rebuilds the face on its original supports, then applies the recorded motions.</summary>
    /// <param name="surface">The reconstructed surface on success.</param>
    /// <param name="failure">The failed station or fitting stage.</param>
    /// <returns>True when the reconstructed sampled surface and placements are representable.</returns>
    public bool TryRebuild([NotNullWhen(true)] out BSplineSurface? surface, out WeldBeadStationFailure failure)
    {
        surface = null;
        if (!_evaluator.TryFitSectionFace(Span, FirstLeg, SecondLeg, Sagitta, Tolerance, out var face, out failure, Ramp))
            return false;
        var form = face.Surface;
        try
        {
            foreach (var placement in Placements)
                form = form.Transform(Transform3d.FromFrame(placement));
        }
        catch (ArithmeticException)
        {
            failure = new(WeldBeadStationRefusal.Fit);
            return false;
        }
        surface = form;
        return true;
    }

    /// <summary>Verifies that a spline face matches the reconstructed section within the allowance for rounding.</summary>
    /// <param name="form">The face to verify, including its choice of spline chart orientation.</param>
    /// <returns>True when the complete spline agrees in at least one orientation.</returns>
    public bool Certifies(BSplineSurface form)
    {
        ArgumentNullException.ThrowIfNull(form);
        return TryRebuild(out var rebuilt, out _) && form.CertifyCornerNet(rebuilt, GetRoundingAllowance());
    }

    /// <summary>Verifies that the entire reconstructed section lies in a specified plane.</summary>
    /// <param name="plane">The candidate planar support.</param>
    /// <returns>True when every rebuilt control is within the permitted distance of the plane.</returns>
    public bool Certifies(PlanarSurface3d plane)
    {
        ArgumentNullException.ThrowIfNull(plane);
        if (!TryRebuild(out var rebuilt, out _) || !plane.AxisU.Cross(plane.AxisV).TryUnitize(out var normal))
            return false;
        var allowance = GetRoundingAllowance();
        if (!(allowance <= Tolerance))
            return false;
        foreach (var control in rebuilt.ControlPoints)
            if (!(Math.Abs(control.OffsetFrom(plane.Origin).Dot(normal)) <= allowance))
                return false;
        return true;
    }

    private double GetRoundingAllowance() =>
        1e-8 + 1e-8 * Leader.Evaluate(Span.Min).MaximumMagnitude + 1e-8 * Math.Max(FirstLeg, SecondLeg);
}
