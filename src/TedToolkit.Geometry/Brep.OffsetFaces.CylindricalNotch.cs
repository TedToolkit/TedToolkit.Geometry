// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Supports the planar face move in solidcore-ops/src/blend.rs::offset_face_at
// for a cylindrical wall closed by a lower disk and two intersecting upper planes.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryOffsetCylindricalNotch(BrepFaceId selected, double distance, double tolerance,
        CancellationToken cancellationToken)
    {
        if (_faces.Length != 4 || _vertices.Length != 4 || _edges.Length != 6 ||
            !(distance > tolerance && Tolerance > 0) ||
            _faces.Any(face => face.Loops.Length != 1 || face.MassAttribute is not null ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || face.ScrewSweepDefinition is not null) ||
            _vertices.Any(vertex => vertex.MassAttribute is not null) ||
            _edges.Any(edge => edge.MassAttribute is not null || edge.StartVertex is null || edge.EndVertex is null))
            return null;

        try
        {
            return ReadAndMoveCylindricalNotch(selected, distance, tolerance, cancellationToken);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private Brep? ReadAndMoveCylindricalNotch(BrepFaceId selected, double distance, double tolerance,
        CancellationToken cancellationToken)
    {
        var wall = -1;
        var cap = -1;
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (_faces[i].SurfaceLabel is CylinderFaceLabel)
            {
                if (wall >= 0)
                    return null;
                wall = i;
            }
            if (GetLoop(_faces[i].Loops[0]).TrimCount == 1)
            {
                if (cap >= 0)
                    return null;
                cap = i;
            }
        }
        if (wall < 0 || cap < 0 || wall == cap || selected.Index == wall || selected.Index == cap ||
            _faces[wall].SurfaceLabel is not CylinderFaceLabel { Radius: > 0 } cylinder ||
            !(double.IsFinite(cylinder.Radius) && cylinder.Radius > 16 * tolerance) ||
            cylinder.Frame.CheckAxes() != FrameAxisIssues.None ||
            !_faces[wall].Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
            return null;

        // The cap is an entire circular rim on the cylinder and points against its axis.
        var sides = ReadOutwardSides();
        if (sides[wall] is null || sides[cap] is not { } reverseCap ||
            !TryGetPrismPlane(_faces[cap], out var capPlane, out var capError) || capError > tolerance / 8 ||
            GetLoop(_faces[cap].Loops[0]).GetTrim(0).Edge is not { } rim)
            return null;
        var axis = cylinder.Frame.ZAxis;
        var capNormal = reverseCap ? capPlane.ZAxis.Scale(-1) : capPlane.ZAxis;
        if (!(axis.Dot(capNormal) < 0 && axis.Cross(capNormal).Length <= 1e-12))
            return null;
        var rimUses = GetRadialEdgeUses(rim);
        if (!SameNotchPair(rimUses, cap, wall))
            return null;
        var rimEdge = GetEdge(rim);
        if (rimEdge.StartVertex != rimEdge.EndVertex || rimEdge.Curve is not BSplineCurve rimSpline)
            return null;
        var capAxisShift = capPlane.Origin.OffsetFrom(cylinder.Frame.Origin).Dot(capNormal) / axis.Dot(capNormal);
        var center = cylinder.Frame.Origin.Along(axis, capAxisShift);
        var circleStart = rimSpline.Evaluate(rimEdge.Interval.Min);
        var radialError = Math.Abs(circleStart.OffsetFrom(center).Length - cylinder.Radius);
        if (!Frame3d.TryCreateFromStep(center, axis, circleStart.OffsetFrom(center), out var frame) ||
            !(radialError <= tolerance / 8) ||
            ConicSectionForm.FromSpline(new Circle3d(frame, cylinder.Radius), rimSpline.Extract(rimEdge.Interval)) is not { } ring ||
            ring.Angles.Length < Math.Tau - 1e-9)
            return null;

        var stationary = Enumerable.Range(0, _faces.Length).Single(index => index != wall && index != cap && index != selected.Index);
        if (!ReadNotchPlane(selected.Index, out var first) || !ReadNotchPlane(stationary, out var second))
            return null;

        var seamCount = 0;
        var firstArcCount = 0;
        var secondArcCount = 0;
        BrepEdgeId? joint = null;
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            BrepEdgeId id = new(i);
            if (id == rim)
                continue;
            var uses = GetRadialEdgeUses(id);
            var edge = _edges[i];
            if (SameNotchPair(uses, selected.Index, stationary))
            {
                if (joint.HasValue || !TryGetStraightWedge(id, out var wedge) || !wedge.IsConcave)
                    return null;
                joint = id;
            }
            else if (SameNotchPair(uses, wall, wall))
            {
                var near = edge.StartVertex == rimEdge.StartVertex ? edge.StartVertex : edge.EndVertex;
                if (++seamCount != 1 || near != rimEdge.StartVertex || !IsAffineBooleanEdge(edge.Curve) ||
                    !GetVertex(edge.EndVertex!.Value).Point.OffsetFrom(GetVertex(edge.StartVertex!.Value).Point)
                        .TryNormalizeDirection(out var direction) || direction.Cross(axis).Length > 1e-12)
                    return null;
            }
            else if (SameNotchPair(uses, wall, selected.Index))
            {
                if (!NotchArcInPositiveSide(edge, second, tolerance))
                    return null;
                firstArcCount++;
            }
            else if (SameNotchPair(uses, wall, stationary))
            {
                if (!NotchArcInPositiveSide(edge, first, tolerance))
                    return null;
                secondArcCount++;
            }
            else
                return null;
        }
        if (joint is null || seamCount != 1 || firstArcCount == 0 || secondArcCount == 0 ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;

        var movedPlane = first.Translate(first.ZAxis.Scale(distance));
        var result = BrepPrimitives.CreateCylindricalNotchCell(frame, cylinder.Radius, movedPlane, second, Tolerance, tolerance,
            cancellationToken);
        return result is { IsManifoldSolid: true } && result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid
            ? result : null;

        bool ReadNotchPlane(int index, out Frame3d plane)
        {
            plane = default;
            if (sides[index] is not { } reversed ||
                !TryGetPrismPlane(_faces[index], out var support, out var error) || error > tolerance / 8)
                return false;
            var normal = reversed ? support.ZAxis.Scale(-1) : support.ZAxis;
            // Only upper graph cuts are reconstructed; near-vertical supports need another topology class.
            if (!(normal.Dot(axis) > .125))
                return false;
            return Frame3d.TryCreateFromStep(support.Origin, normal, cylinder.Frame.XAxis, out plane) ||
                Frame3d.TryCreateFromStep(support.Origin, normal, cylinder.Frame.YAxis, out plane);
        }
    }

    private static bool SameNotchPair(ReadOnlySpan<BrepEdgeUseReference> uses, int first, int second) =>
        uses.Length == 2 &&
        (uses[0].Face.Index == first && uses[1].Face.Index == second ||
         uses[0].Face.Index == second && uses[1].Face.Index == first);

    private static bool NotchArcInPositiveSide(BrepEdge edge, Frame3d plane, double tolerance)
    {
        if (edge.Curve is not BSplineCurve { Degree: 2 } spline || IsAffineBooleanEdge(spline))
            return false;
        var bounded = spline.Extract(edge.Interval);
        if (bounded.Weights.IsEmpty)
            return false;
        // In a positive rational basis the whole modeled arc is a convex combination
        // of these control points, so it stays above the opposite cut.
        foreach (var weight in bounded.Weights)
            if (!(weight > 0))
                return false;
        foreach (var point in bounded.ControlPoints)
            if (!(point.OffsetFrom(plane.Origin).Dot(plane.ZAxis) >= -tolerance / 8))
                return false;
        return true;
    }
}
