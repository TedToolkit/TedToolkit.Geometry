// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// The single FILLET_X_FILLET edge of SolidCore #2349's closed turn shares two
// independent UV clocks on the same round form. This prepares the edge for later sewing.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record PreparedClosedRimMitre(BrepEdgeId Rim, BrepFaceId Wall, BrepFaceId Cap,
        BrepEdgeId Seam, double SeamParameter, Point3d SeamPoint, ProceduralBlendSurface3d Form,
        ParameterInterval FirstBox, ParameterInterval SecondBox, UprightSectionMitre Mitre, double ProofBudget);

    internal static bool TryPrepareClosedRimMitre(Brep stock, BrepEdgeRound selection, double tolerance,
        [NotNullWhen(true)] out PreparedClosedRimMitre? prepared, CancellationToken cancellationToken = default)
    {
        prepared = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance) && selection.Radius > 32 * tolerance &&
            double.IsFinite(selection.Radius)))
            return false;
        try
        {
            if (!TryReadClosedRimMitreSites(stock, selection, tolerance, cancellationToken, out var sites) ||
                !stock.TryTraceClosedRimAsOpen(selection.Edge, selection.Radius, sites.Budget / 16,
                    out var spine, cancellationToken) || spine.IsClosed ||
                !spine.TryCreateCircularRoundSurface(out var round) ||
                !round.Domain.U.HasSameBounds(sites.HeldU) || round.Domain.V != new ParameterInterval(0, 1) ||
                !ReferenceEquals(round.Leader, stock.GetEdge(selection.Edge).Curve))
                return false;

            var capIsFirst = spine.FirstFace == sites.Cap;
            if ((capIsFirst ? spine.SecondFace : spine.FirstFace) != sites.Wall ||
                (capIsFirst ? spine.FirstFace : spine.SecondFace) != sites.Cap ||
                !HasInwardClosedRimBranch(round, sites, capIsFirst) ||
                !round.TryCreateSplineForm(sites.Budget / 8, out var form) || !form.HasVerifiedSplineForm ||
                !form.Domain.U.HasSameBounds(sites.HeldU))
                return false;
            var first = new UprightSectionMitreSide(form, sites.FirstBox, sites.HeldU.Min, capIsFirst);
            var second = new UprightSectionMitreSide(form, sites.SecondBox, sites.HeldU.Max, capIsFirst);
            if (!TryFitUprightSectionMitre(first, second, sites.SeamPoint, sites.Budget, out var mitre, cancellationToken) ||
                !ValidateClosedRimMitre(mitre, sites, capIsFirst))
                return false;

            prepared = new(selection.Edge, sites.Wall, sites.Cap, sites.Seam, sites.SeamParameter,
                sites.SeamPoint, form, sites.FirstBox, sites.SecondBox, mitre, sites.Budget);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private readonly record struct ClosedRimMitreSites(BrepFaceId Wall, BrepFaceId Cap, BrepEdgeId Seam,
        double SeamParameter, Point3d SeamPoint, ParameterInterval HeldU, ParameterInterval FirstBox,
        ParameterInterval SecondBox, int Lateral, double SymmetryLevel, bool FirstLegPositive, double Budget);

    private static bool TryReadClosedRimMitreSites(Brep stock, BrepEdgeRound selection, double tolerance,
        CancellationToken token, out ClosedRimMitreSites result)
    {
        result = default;
        var rim = stock.GetEdge(selection.Edge);
        if (rim.StartVertex is not { } tip || rim.EndVertex != tip ||
            rim.Curve is not BSplineCurve { Degree: 3, Weights.IsEmpty: true, ControlPoints: [var p0, var p1, var p2, var p3] } ||
            p0 != p3 || rim.Interval.Min != rim.Curve.DomainStart || rim.Interval.Max != rim.Curve.DomainEnd ||
            stock.GetRadialEdgeUses(selection.Edge) is not [var a, var b] || a.Face == b.Face)
            return false;
        var (wall, cap) = stock.GetFace(a.Face).Plane is null ? (a.Face, b.Face) : (b.Face, a.Face);
        var capFace = stock.GetFace(cap);
        var wallFace = stock.GetFace(wall);
        if (wallFace.Loops is not [var wallLoop] ||
            stock.GetLoop(wallLoop).Edges is not [_, _, _, _] ||
            !stock.TryReadRadialFaceSides(wall, cap, out _, out var capSide, requireMaterial: true) ||
            !Brep.TryReadClosedRimCapAxis(capFace, p0, tolerance, out var axis, out var normal))
            return false;
        var into = capSide.IsReversed ? normal.Scale(-1) : normal;

        BrepEdgeId? seamId = null;
        foreach (var occurrence in stock.GetLoop(wallLoop).Edges)
        {
            if (occurrence.Edge == selection.Edge ||
                stock.GetRadialEdgeUses(occurrence.Edge) is not [var left, var right] ||
                left.Face != wall || right.Face != wall || left.IsUpper == right.IsUpper)
                continue;
            if (seamId is { } prior && prior != occurrence.Edge)
                return false;
            seamId = occurrence.Edge;
        }
        if (seamId is not { } seam)
            return false;

        var held = stock.GetEdge(seam);
        if (held.StartVertex is not { } start || held.EndVertex is not { } end || start == end ||
            (start != tip && end != tip) || !IsAffineClosedRimSeam(held))
            return false;
        var from = stock.GetVertex(start).Point;
        var to = stock.GetVertex(end).Point;
        var tipPoint = stock.GetVertex(tip).Point;
        var other = start == tip ? to : from;
        if (tipPoint != p0 || !other.OffsetFrom(tipPoint).TryGetLengthAndDirection(out var depth, out var direction) ||
            direction != into || !(depth > selection.Radius && double.IsFinite(depth)) ||
            held.Curve.Evaluate(held.Interval.Min) != from || held.Curve.Evaluate(held.Interval.Max, SplineKnotSide.Left) != to)
            return false;

        var budget = Math.Min(tolerance, stock.Tolerance);
        foreach (var zone in new[] { held.Tolerance, capFace.Tolerance, wallFace.Tolerance })
            if (zone > 0)
                budget = Math.Min(budget, zone);
        if (!(budget > 0 && double.IsFinite(budget)) ||
            !stock.TryBoundEdgeTrimGap(seam, budget / 8, out _, token) ||
            !TryFindClosedRimBoxes(p0, p1, p2, axis, selection.Radius, budget, rim.Interval,
                out var firstBox, out var secondBox, out var lateral))
            return false;

        var fraction = selection.Radius / depth;
        var parameter = held.Interval.Evaluate(start == tip ? fraction : 1 - fraction);
        if (!(parameter > held.Interval.Min && parameter < held.Interval.Max))
            return false;
        var point = held.Curve.Evaluate(parameter);
        if (point.OffsetFrom(tipPoint.Along(into, selection.Radius)).Length > budget / 64)
            return false;
        var symmetryLevel = ClosedRimComponent(tipPoint, lateral);
        result = new(wall, cap, seam, parameter, point, rim.Interval, firstBox, secondBox, lateral,
            symmetryLevel, ClosedRimComponent(p1, lateral) > symmetryLevel, budget);
        return true;
    }

    private static bool HasInwardClosedRimBranch(CircularRoundSurface3d round, ClosedRimMitreSites sites, bool capIsFirst)
    {
        var v = capIsFirst ? 0 : 1;
        var startCap = round.Evaluate(sites.HeldU.Min, v, SplineKnotSide.Right);
        var finishCap = round.Evaluate(sites.HeldU.Max, v, SplineKnotSide.Left);
        var turn = sites.FirstLegPositive ? 1 : -1;
        var first = ((Interval)ClosedRimComponent(startCap, sites.Lateral) - sites.SymmetryLevel) * turn;
        var second = ((Interval)ClosedRimComponent(finishCap, sites.Lateral) - sites.SymmetryLevel) * -turn;
        // The cap rail has crossed the symmetry plane at both one-sided ends.
        // At the far end of either search box the guide clears even the full radial offset.
        return first.High < -sites.Budget && second.High < -sites.Budget;
    }

    private static bool IsAffineClosedRimSeam(BrepEdge edge) =>
        edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length) &&
        (edge.Curve is Line3d or LineSegment3d ||
            edge.Curve is BSplineCurve { Degree: 1, Weights.IsEmpty: true, ControlPoints.Length: 2 } curve &&
            curve.Knots.SequenceEqual([edge.Interval.Min, edge.Interval.Min, edge.Interval.Max, edge.Interval.Max]));

    private static bool TryFindClosedRimBoxes(Point3d tip, Point3d first, Point3d second, int axis,
        double radius, double budget, ParameterInterval domain, out ParameterInterval low,
        out ParameterInterval high, out int lateral)
    {
        low = high = default;
        lateral = -1;
        if (ClosedRimComponent(first, axis) != ClosedRimComponent(tip, axis) ||
            ClosedRimComponent(second, axis) != ClosedRimComponent(tip, axis))
            return false;
        var sideA = (axis + 1) % 3;
        var sideB = (axis + 2) % 3;
        if (ClosedRimComponent(first, sideA) == ClosedRimComponent(second, sideA))
            (sideA, sideB) = (sideB, sideA);
        var run = ClosedRimComponent(first, sideB);
        var center = ClosedRimComponent(tip, sideA);
        var leg = ClosedRimComponent(first, sideA);
        var opposite = ClosedRimComponent(second, sideA);
        if (run != ClosedRimComponent(second, sideB) || run == ClosedRimComponent(tip, sideB) ||
            leg == center || !ExactReflectedPair(leg, opposite, center))
            return false;

        var displacement = (Interval)leg - center;
        var halfspan = displacement.Low > 0 ? displacement.Low : -displacement.High;
        // The lateral coordinate g(t) = 3 b t(1-t)(1-2t) is strictly increasing through t=1/6.
        // The fitted round only needs the first and last leg where the outer box is beyond
        // the maximum |radius| displacement of the lateral coordinate.
        for (var i = 1; i <= 128; i *= 2)
        {
            var width = i / 1024d;
            var firstSide = domain.Evaluate(width);
            var lastSide = domain.Evaluate(1 - width);
            if (!(domain.Min < firstSide && firstSide < lastSide && lastSide < domain.Max))
                continue;
            var length = (Interval)domain.Max - domain.Min;
            var a = ((Interval)firstSide - domain.Min) / length;
            var b = ((Interval)domain.Max - lastSide) / length;
            if (!(a.Low > 0 && b.Low > 0 && a.High < 1d / 6 && b.High < 1d / 6))
                continue;
            var required = (Interval)radius + budget;
            if (!((Offset(a).Low > required.High) && Offset(b).Low > required.High))
                continue;
            low = new(domain.Min, firstSide);
            high = new(lastSide, domain.Max);
            lateral = sideA;
            return true;
        }
        return false;

        Interval Offset(Interval t) => (Interval)3 * halfspan * t * (1 - t) * (1 - 2 * t);

        static bool ExactReflectedPair(double a, double b, double pivot)
        {
            var first = Sum(a, b);
            var second = Sum(pivot, pivot);
            return double.IsFinite(first.High) && first == second;
        }

        static (double High, double Low) Sum(double a, double b)
        {
            var high = a + b;
            var carried = high - a;
            return (high, (a - (high - carried)) + (b - carried));
        }
    }

    private static bool ValidateClosedRimMitre(UprightSectionMitre mitre, ClosedRimMitreSites sites, bool capIsFirst)
    {
        if (!(mitre.FirstLift >= 0 && mitre.FirstLift <= sites.Budget &&
            mitre.SecondLift >= 0 && mitre.SecondLift <= sites.Budget) ||
            !mitre.Curve.Knots.SequenceEqual(mitre.FirstTrim.Knots) ||
            !mitre.Curve.Knots.SequenceEqual(mitre.SecondTrim.Knots) ||
            mitre.Curve.DomainStart != 0 || mitre.Curve.DomainEnd != 1 ||
            mitre.Curve.Evaluate(1, SplineKnotSide.Left) != sites.SeamPoint ||
            !InwardRange(mitre.FirstTrim, sites.FirstBox, sites.HeldU.Min) ||
            !InwardRange(mitre.SecondTrim, sites.SecondBox, sites.HeldU.Max))
            return false;
        foreach (var point in mitre.Curve.ControlPoints)
            if (Math.Abs(ClosedRimComponent(point, sites.Lateral) - sites.SymmetryLevel) > sites.Budget / 8)
                return false;
        return true;

        bool InwardRange(BSplineCurve2d trim, ParameterInterval box, double atWall)
        {
            var start = trim.ControlPoints[0];
            var finish = trim.ControlPoints[^1];
            if (finish.X != atWall || start.X <= box.Min || start.X >= box.Max ||
                start.Y != (capIsFirst ? 0 : 1) || finish.Y != (capIsFirst ? 1 : 0))
                return false;
            foreach (var control in trim.ControlPoints)
                if (!box.Contains(control.X) || control.Y < 0 || control.Y > 1)
                    return false;
            return true;
        }
    }

    private static double ClosedRimComponent(Point3d point, int axis) =>
        axis == 0 ? point.X : axis == 1 ? point.Y : point.Z;
}
