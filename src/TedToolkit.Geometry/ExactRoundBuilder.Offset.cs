// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/procedural_blend/offset.rs::exact_offset.

namespace TedToolkit.Geometry;

/// <summary>The displaced exact round form and its re-certified definition.</summary>
public sealed record ExactRoundSurfaceOffset(BSplineSurface Form, ExactRoundFaceLabel Definition);

public static partial class ExactRoundBuilder
{
    /// <summary>Creates an untrimmed exact offset surface in the round's authored chart.</summary>
    /// <param name="definition">The exact constant-radius round definition.</param>
    /// <param name="form">The round's spline form in its authored chart.</param>
    /// <param name="distance">The finite signed offset along the form's U-by-V normal.</param>
    /// <param name="tolerance">The finite positive radius collapse threshold.</param>
    /// <returns>The offset surface, or <see langword="null"/> when the round collapses.</returns>
    /// <remarks>A certified plane-cylinder conic round uses an exact normal-offset evaluator.</remarks>
    /// <exception cref="ArgumentNullException">The form or its definition is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The round or its supports have no supported exact offset in their authored charts.</exception>
    /// <exception cref="InvalidOperationException">A support of a spline-form offset collapses.</exception>
    /// <exception cref="ArithmeticException">The round could not be certified or its offset could not be represented.</exception>
    public static ISurface3d? CreateExactRoundOffsetSurface(ExactRoundFaceLabel definition, BSplineSurface form,
        double distance, double tolerance = Brep.DefaultTolerance)
    {
        if (definition is not { Class: ExactRoundClass.Conic, NetKind: ExactRoundNetKind.BSpline } ||
            (definition.First.Kind, definition.Second.Kind) is not
                ((BlendSupportKind.Plane, BlendSupportKind.Cylinder) or (BlendSupportKind.Cylinder, BlendSupportKind.Plane)))
            return CreateExactRoundOffset(definition, form, distance, tolerance)?.Form;

        var (movedRadius, _) = ReadExactRoundOffsetRadius(definition, form, distance, tolerance);
        if (movedRadius <= tolerance)
            return null;

        return distance == 0 ? form : new OffsetSurface3d(form, distance);
    }

    /// <summary>Offsets an exact round on the displaced supports while retaining its spine and form chart.</summary>
    /// <param name="definition">The exact constant-radius round definition.</param>
    /// <param name="form">The round's spline form in its authored chart.</param>
    /// <param name="distance">The finite signed offset along the form's U-by-V normal.</param>
    /// <param name="tolerance">The finite positive radius collapse threshold.</param>
    /// <returns>The re-certified form and definition, or null where the offset collapses.</returns>
    /// <exception cref="ArgumentNullException">The form or its definition is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The round or its supports have no supported exact offset in their authored charts.</exception>
    /// <exception cref="InvalidOperationException">One of the round's supports collapses.</exception>
    /// <exception cref="ArithmeticException">The offset could not be represented or re-certified.</exception>
    public static ExactRoundSurfaceOffset? CreateExactRoundOffset(ExactRoundFaceLabel definition, BSplineSurface form,
        double distance, double tolerance = Brep.DefaultTolerance)
    {
        var (movedRadius, side) = ReadExactRoundOffsetRadius(definition, form, distance, tolerance);
        if (movedRadius <= tolerance)
            return null;
        if (distance == 0)
            return new(form, definition);

        if (!RoundOffsetSupports.TryMoveSpline(form, distance, tolerance, out var moved))
            throw new NotSupportedException("The exact round has no supported chart-preserving offset.");
        if (moved is null)
            return null;
        var updated = definition with { Radius = movedRadius, First = MoveContact(definition.First), Second = MoveContact(definition.Second) };
        if (!CertifyExactRoundForm(updated, moved))
            throw new ArithmeticException("The displaced form could not be certified against the offset round's supports.");
        return new(moved, updated);

        ExactRoundContact MoveContact(ExactRoundContact contact)
        {
            var supportSide = Math.Sign(contact.CenterOffset);
            if (!RoundOffsetSupports.TryMove(contact.Form, -side * supportSide * distance, tolerance, out var offset))
                throw new NotSupportedException("An exact round support has no supported chart-preserving offset.");
            if (offset is null)
                throw new InvalidOperationException("A support of the round collapses at this offset.");
            return contact with { Form = offset, CenterOffset = supportSide * movedRadius };
        }
    }

    private static (double MovedRadius, int Side) ReadExactRoundOffsetRadius(ExactRoundFaceLabel definition, BSplineSurface form,
        double distance, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(definition);
        ArgumentNullException.ThrowIfNull(form);
        RoundOffsetSupports.Validate(distance, tolerance);
        if (definition.Class == ExactRoundClass.Chord)
            throw new NotSupportedException("A chord chamfer has no ball radius.");
        if (!CertifyExactRoundForm(definition, form))
            throw new ArithmeticException("The supplied form could not be certified as the exact round.");
        var radius = definition.Radius;
        var uv = form.ActiveSurfaceBounds.Midpoint;
        if (!form.TryEvaluateCurvature(uv.X, uv.Y, out var curvature))
            throw new ArithmeticException("The exact round has no regular curvature at its midpoint.");
        var a = radius * curvature.MaximumPrincipalCurvature;
        var b = radius * curvature.MinimumPrincipalCurvature;
        var away = Math.Min(Math.Abs(a + 1), Math.Abs(b + 1));
        var toward = Math.Min(Math.Abs(a - 1), Math.Abs(b - 1));
        if (!(Math.Min(away, toward) < .5) || away == toward)
            throw new ArithmeticException("The exact round's curvatures do not determine a ball side.");
        var side = away < toward ? 1 : -1;
        var movedRadius = radius + side * distance;
        if (!double.IsFinite(movedRadius))
            throw new ArithmeticException("The offset radius exceeds double precision.");
        return (movedRadius, side);
    }
}
