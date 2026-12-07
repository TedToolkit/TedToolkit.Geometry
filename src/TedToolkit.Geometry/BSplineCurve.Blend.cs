// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve/blend.rs.

namespace TedToolkit.Geometry;

/// <summary>Geometric contact between a blend and a source curve endpoint.</summary>
public enum CurveBlendContact
{
    /// <summary>Match the endpoint position (G0).</summary>
    Position,
    /// <summary>Also match the tangent direction (G1).</summary>
    Tangent,
    /// <summary>Also match curvature and the principal normal (G2).</summary>
    Curvature,
}

/// <summary>Specifies which end of a curve a blend meets and how it meets it.</summary>
/// <param name="End">The source curve endpoint.</param>
/// <param name="Contact">The minimum geometric continuity at the join.</param>
/// <param name="ShapeFactor">The distance to the first interior control point as a fraction of the endpoint chord.
/// It must be finite and positive for tangent or curvature contact.</param>
public readonly record struct CurveBlendEnd(CurveEnd End, CurveBlendContact Contact, double ShapeFactor = .3);

public sealed partial class BSplineCurve
{
    /// <summary>Creates a single Bézier blend meeting two curve endpoints at the specified contacts.</summary>
    /// <param name="first">The source curve at parameter zero of the blend.</param>
    /// <param name="firstEnd">The source endpoint and its contact requirements.</param>
    /// <param name="last">The source curve at parameter one of the blend.</param>
    /// <param name="lastEnd">The source endpoint and its contact requirements.</param>
    /// <param name="cancellationToken">Cancels evaluation and construction.</param>
    /// <returns>The blend and the measured continuity at both ends. The degree is one plus the sum of the two contact orders.</returns>
    /// <exception cref="ArgumentNullException">A source curve is null.</exception>
    /// <exception cref="ArgumentException">An end condition or source jet is invalid, a requested tangent vanishes,
    /// or the endpoints are within the model tolerance.</exception>
    /// <exception cref="ArithmeticException">The control polygon is nonfinite or the constructed join falls short of a requested contact.</exception>
    /// <exception cref="OperationCanceledException">The operation is cancelled.</exception>
    public static (BSplineCurve Curve, CurveContinuity StartContinuity, CurveContinuity EndContinuity) CreateBlend(
        ICurve3d first, CurveBlendEnd firstEnd, ICurve3d last, CurveBlendEnd lastEnd, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var a = GetBlendJet(first, firstEnd, nameof(first), nameof(firstEnd));
        var b = GetBlendJet(last, lastEnd, nameof(last), nameof(lastEnd));
        var chord = b.Position.OffsetFrom(a.Position).Length;
        if (!(chord > Brep.DefaultTolerance && double.IsFinite(chord)))
            throw new ArgumentException("The blend needs distinct endpoints at a finite distance.");

        var degree = 1 + (int)firstEnd.Contact + (int)lastEnd.Contact;
        Span<Point3d> controls = stackalloc Point3d[degree + 1];
        var startCount = 1 + (int)firstEnd.Contact;
        SetBlendControls(controls[..startCount], degree, a, firstEnd, chord, nameof(firstEnd));
        SetBlendControls(controls[startCount..], degree, b, lastEnd, chord, nameof(lastEnd));
        controls[startCount..].Reverse();
        foreach (var control in controls)
            if (!control.IsFinite)
                throw new ArithmeticException("A blend control exceeds the finite coordinate range.");

        Span<double> knots = stackalloc double[2 * controls.Length];
        knots[..controls.Length].Clear();
        knots[controls.Length..].Fill(1);
        var curve = new BSplineCurve(degree, controls, knots);
        cancellationToken.ThrowIfCancellationRequested();
        return (curve,
            MeasureBlendContact(a, curve.EvaluateJet(0, SplineKnotSide.Right), firstEnd.Contact),
            MeasureBlendContact(b, ReverseBlendJet(curve.EvaluateJet(1, SplineKnotSide.Left)), lastEnd.Contact));
    }

    private static CurveDerivatives3d GetBlendJet(ICurve3d source, CurveBlendEnd end, string sourceName, string endName)
    {
        ArgumentNullException.ThrowIfNull(source, sourceName);
        if (end.End is not (CurveEnd.Start or CurveEnd.End) ||
            end.Contact is < CurveBlendContact.Position or > CurveBlendContact.Curvature ||
            end.Contact != CurveBlendContact.Position && !(end.ShapeFactor > 0 && double.IsFinite(end.ShapeFactor)))
            throw new ArgumentException("The blend end conditions are invalid.", endName);
        var atStart = end.End == CurveEnd.Start;
        var parameter = atStart ? source.DomainStart : source.DomainEnd;
        if (!double.IsFinite(parameter))
            throw new ArgumentException("A blend endpoint must have a finite parameter.", sourceName);
        var jet = source.EvaluateJet(parameter, atStart ? SplineKnotSide.Right : SplineKnotSide.Left) with { ThirdDerivative = null };
        if (!(jet.Position.IsFinite && jet.FirstDerivative.IsFinite && jet.SecondDerivative.IsFinite))
            throw new ArgumentException("A blend source must have a finite second-order endpoint evaluation.", sourceName);
        return atStart ? ReverseBlendJet(jet) : jet;
    }

    private static CurveDerivatives3d ReverseBlendJet(CurveDerivatives3d jet) =>
        jet with { FirstDerivative = jet.FirstDerivative.Scale(-1), ThirdDerivative = null };

    private static void SetBlendControls(Span<Point3d> controls, double degree, CurveDerivatives3d jet, CurveBlendEnd end,
        double chord, string endName)
    {
        controls[0] = jet.Position;
        if (end.Contact == CurveBlendContact.Position)
            return;
        var speed = jet.FirstDerivative.Length;
        if (!(speed > Line3d.EffectiveZero))
            throw new ArgumentException("Tangent and curvature contact require a nonstationary endpoint.", endName);
        var h = end.ShapeFactor * chord;
        var offset = jet.FirstDerivative.Scale(h / speed);
        controls[1] = jet.Position.Along(offset, 1);
        if (end.Contact != CurveBlendContact.Curvature)
            return;
        var lambda = degree * h / speed;
        var correction = jet.SecondDerivative == default ? default : jet.SecondDerivative.Scale(lambda * lambda / (degree * (degree - 1)));
        controls[2] = controls[1].Along(offset.Add(correction), 1);
    }

    private static CurveContinuity MeasureBlendContact(CurveDerivatives3d source, CurveDerivatives3d blend, CurveBlendContact contact)
    {
        var required = (CurveContinuityOrder)(1 + (int)contact);
        if (!CurveContinuity.TryCompare(source, blend with { ThirdDerivative = null }, out var continuity) || continuity.Geometric < required)
            throw new ArithmeticException("The measured blend continuity falls short of the requested contact.");
        return continuity;
    }
}
