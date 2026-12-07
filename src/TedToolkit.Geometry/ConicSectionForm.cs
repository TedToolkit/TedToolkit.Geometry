// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts analytic_of_continued_nurb in topology/proto_topology/p2/imprint_ends.rs
// and max_analytic_domain in curve/ellipse/p2.rs.

namespace TedToolkit.Geometry;

internal readonly record struct ConicSectionForm(Frame3d Frame, double XRadius, double YRadius, ParameterInterval Angles,
    bool IsReversed = false)
{
    private const double AngularZero = 1e-12 * (Math.PI / 180);

    internal static ConicSectionForm? FromSpline(ICurve3d label, BSplineCurve form)
    {
        var (frame, x, y) = label switch
        {
            Circle3d circle => (circle.Frame, circle.Radius, circle.Radius),
            Ellipse3d ellipse => (ellipse.Frame, ellipse.XRadius, ellipse.YRadius),
            _ => throw new ArgumentException("An analytic conic label is required.", nameof(label)),
        };
        var reversed = !HomogeneousBSplineCurve.TryMeasureConicSweep(form, frame, x, y, out var sweep);
        if (reversed && !HomogeneousBSplineCurve.TryMeasureConicSweep(form.Reverse(), frame, x, y, out sweep))
            return null;
        var point = form.Evaluate(reversed ? form.DomainEnd : form.DomainStart,
            reversed ? SplineKnotSide.Left : SplineKnotSide.Right);
        var direction = frame.ToLocal(point.OffsetFrom(frame.Origin));
        var start = Math.Atan2(direction.Y / y, direction.X / x);
        return new(frame, x, y, new(start, start + Math.Min(sweep, Math.Tau)), reversed);
    }

    internal BSplineCurve? Continue(BSplineCurve source, bool atEnd, double parameter, out ConicSectionForm conic)
    {
        conic = this;
        if (!(atEnd ? parameter > source.DomainEnd : parameter < source.DomainStart))
            return null;
        var extended = source.ExtendToParameter(parameter);
        var end = extended.Evaluate(parameter, atEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
        var local = Frame.ToLocal(end.OffsetFrom(Frame.Origin));
        var angle = Math.Atan2(local.Y / YRadius, local.X / XRadius);
        var atMaximum = atEnd != IsReversed;
        var oldAngle = atMaximum ? Angles.Max : Angles.Min;
        var delta = Math.IEEERemainder(angle - oldAngle, Math.Tau);
        if (!(atMaximum ? delta > 0 : delta < 0))
            return null;

        var moved = atMaximum ? new ParameterInterval(Angles.Min, oldAngle + delta) : new(oldAngle + delta, Angles.Max);
        var maximum = ReadMaximumDomain();
        if (!(moved.Length <= Math.Tau && moved.Min >= maximum.Min && moved.Max <= maximum.Max) || !Matches(extended))
            return null;
        conic = this with { Angles = moved };
        return extended;
    }

    internal ICurve3d? ReadLabel(BSplineCurve form)
    {
        if (!Matches(form))
            return null;
        var frame = Frame;
        // A Record conic label is oriented with its spline. Keep the original frame in the imprint definition.
        if (IsReversed && !Frame3d.TryReadOrthonormalAxes(Frame.Origin, Frame.XAxis, Frame.YAxis.Scale(-1), out frame))
            return null;
        return XRadius == YRadius ? new Circle3d(frame, XRadius) : new Ellipse3d(frame, XRadius, YRadius);
    }

    private bool Matches(BSplineCurve form) =>
        HomogeneousBSplineCurve.MatchesConic(IsReversed ? form.Reverse() : form, Frame, XRadius, YRadius);

    private ParameterInterval ReadMaximumDomain()
    {
        if (Angles.Length > Math.Tau - AngularZero)
            return Angles;
        if (Angles.Min > -AngularZero)
            return new(0, Math.Tau);
        if (Angles.Max < AngularZero)
            return new(-Math.Tau, 0);
        return new(Angles.Min, Angles.Min + Math.Tau);
    }
}
