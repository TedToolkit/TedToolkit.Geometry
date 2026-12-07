// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/procedural_blend/offset.rs::procedural_offset and procedural_collapses.

namespace TedToolkit.Geometry;

public sealed partial class ProceduralBlendSurface3d
{
    /// <summary>Tests whether the constant-radius ball shrinks to the spine at the requested offset.</summary>
    /// <param name="distance">The finite signed distance along the form chart's oriented normal.</param>
    /// <param name="tolerance">The finite positive model-space collapse threshold.</param>
    /// <returns>Whether the moved ball radius is at most the threshold, or null for a section without a constant ball radius.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The ball side cannot be determined in the form's chart.</exception>
    public bool? OffsetCollapses(double distance, double tolerance = Brep.DefaultTolerance)
    {
        RoundOffsetSupports.Validate(distance, tolerance);
        return Definition is CircularRoundSurface3d { RadiusLaw: null } circle
            ? ReadMovedRadius(circle, distance, out _) <= tolerance : null;
    }

    /// <summary>Offsets the procedural definition in the original form chart.</summary>
    /// <param name="distance">The finite signed distance along the form chart's oriented normal.</param>
    /// <param name="tolerance">The finite positive collapse threshold.</param>
    /// <returns>A certified circular round on displaced analytic supports, a normal offset of this definition
    /// where the round identity does not apply, or null when the constant-radius ball collapses.</returns>
    /// <remarks>A rebuilt round retains its leader, contact seeds, and parameter map. Higher-order and radius-law
    /// blends use the procedural basis of the normal offset.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">An offset support collapses.</exception>
    /// <exception cref="ArithmeticException">The new round or its deviation bound cannot be represented.</exception>
    public ISurface3d? CreateOffset(double distance, double tolerance = Brep.DefaultTolerance)
    {
        RoundOffsetSupports.Validate(distance, tolerance);
        if (Definition is not CircularRoundSurface3d { RadiusLaw: null } circle)
            return distance == 0 ? this : new OffsetSurface3d(this, distance);

        var radius = ReadMovedRadius(circle, distance, out var ballSide);
        if (radius <= tolerance)
            return null;
        if (distance == 0)
            return this;
        var firstDistance = -ballSide * Math.Sign(circle.First.SignedOffset) * distance;
        var secondDistance = -ballSide * Math.Sign(circle.Second.SignedOffset) * distance;
        var firstKnown = RoundOffsetSupports.TryMove(circle.First.Surface, firstDistance, tolerance, out var first);
        var secondKnown = RoundOffsetSupports.TryMove(circle.Second.Surface, secondDistance, tolerance, out var second);
        if (firstKnown && first is null || secondKnown && second is null)
            throw new InvalidOperationException("A support of the round collapses at this offset.");
        if (first is null || second is null)
            return new OffsetSurface3d(this, distance);

        var definition = ExactRoundBuilder.CreateCircularRoundSurface(new(first, Math.CopySign(radius, circle.First.SignedOffset)),
            new(second, Math.CopySign(radius, circle.Second.SignedOffset)), circle.Leader, circle.FirstSeed, circle.SecondSeed,
            tolerance: circle.Tolerance);
        var start = ParameterMap.ToDefinition(Domain.Min.X, Domain.Min.Y);
        var end = ParameterMap.ToDefinition(Domain.Max.X, Domain.Max.Y);
        var along = new ParameterInterval(start.X, end.X);
        var across = new ParameterInterval(start.Y, end.Y);
        if (!definition.TryCreateSplineForm(along, FormDeviationBound, out var fitted))
            throw new ArithmeticException("The offset definition could not produce a certified spline form.");
        var form = fitted.NurbsForm;
        if (across.Min < 0)
            form = form.ExtendToParameter(across.Min, SurfaceParameterAxis.V);
        if (across.Max > 1)
            form = form.ExtendToParameter(across.Max, SurfaceParameterAxis.V);
        form = form.Extract(new(along, across));
        if (ParameterMap.Scale.X < 0)
            form = form.ReverseU();
        if (ParameterMap.Scale.Y < 0)
            form = form.ReverseV();
        if (ParameterMap.SwapAxes)
            form = form.SwapUV();
        form = form.Reparameterize(Domain);
        return CreateCertified(definition, form, fitted.FormDeviationBound, ParameterMap, HasSectionContinuation);
    }

    private double ReadMovedRadius(CircularRoundSurface3d circle, double distance, out int side)
    {
        var radius = Math.Abs(circle.First.SignedOffset);
        var uv = Domain.Midpoint;
        var location = ParameterMap.ToDefinition(uv.X, uv.Y);
        var (point, du, dv) = EvaluateWithDerivatives(uv.X, uv.Y);
        if (!ExactRoundBuilder.TryFindCertificateContacts(circle, location.X, SplineKnotSide.Right, out var first, out _) ||
            !TryUnitNormal(du, dv, out var normal))
            throw new ArithmeticException("The round has no regular ball contact and surface normal at its midpoint.");
        var (foot, su, sv) = circle.First.Surface.EvaluateWithDerivatives(first.X, first.Y);
        if (!TryUnitNormal(su, sv, out var supportNormal))
            throw new ArithmeticException("The round's support has no regular normal at the contact.");
        var radial = point.OffsetFrom(foot).Subtract(supportNormal.Scale(circle.First.SignedOffset));
        var orientation = radial.Dot(normal);
        if (!(Math.Abs(orientation) > radius * .5 && double.IsFinite(orientation)))
            throw new ArithmeticException("The round's normal does not determine a ball side.");
        side = Math.Sign(orientation);
        var moved = radius + side * distance;
        return double.IsFinite(moved) ? moved : throw new ArithmeticException("The offset radius exceeds double precision.");

        static bool TryUnitNormal(Vector3d u, Vector3d v, out Vector3d normal)
        {
            normal = default;
            return u.TryNormalizeDirection(out var a) && v.TryNormalizeDirection(out var b) && a.Cross(b).TryNormalizeDirection(out normal);
        }
    }
}
