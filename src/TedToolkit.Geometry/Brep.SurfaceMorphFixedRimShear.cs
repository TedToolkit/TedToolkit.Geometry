// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the fixed-rim dome translation for a closed box in SolidCore's deform/brep.rs.

using System.Diagnostics.CodeAnalysis;
using FixedRimShear = TedToolkit.Geometry.SurfaceMorphMap.FixedRimShear;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryMorphFixedRimShear(SurfaceMorphMap map, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? body)
    {
        body = null;
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (6, 12, 8, 6) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return false;
        try
        {
            if (!map.TryReadFixedRimShear(out var shear) || !TryReadShearBox(shear, token) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return false;
            var faces = (BrepFace[])_faces.Clone();
            var moved = 0;
            var error = 0d;
            for (var i = 0; i < faces.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var face = faces[i];
                var plane = face.Plane!;
                var axisU = FixedRimShear.ReadAxis(plane.AxisU);
                var axisV = FixedRimShear.ReadAxis(plane.AxisV);
                if (axisU == shear.HeightAxis || axisV == shear.HeightAxis)
                    continue;
                if (!TryPlaceShearGraph(face, shear, axisU, out var graph) ||
                    !map.TryBoundFixedRimShear(shear, face.Surface, graph, out var faceError) ||
                    !(faceError <= tolerance / 4))
                    return false;
                faces[i] = new BrepFace(graph, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute,
                    face.ModeledDomain).WithTolerance(face.Tolerance);
                error = Math.Max(error, faceError);
                moved++;
            }
            if (moved != 2)
                return false;

            // Height is added along the same Cartesian line at both caps. Projection is the
            // identity and the cap separation is unchanged, so the shear is injective.
            var candidate = new Brep(_vertices, _edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
            var allowance = ((Interval)tolerance).TightSubtract(error).Low;
            if (!(allowance > 0) || !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !candidate.TryGetVolumeEnclosureCore(out var volume, signOnly: true, token) || volume.Sign != BrepVolumeSign.Positive)
                return false;
            for (var i = 0; i < _edges.Length; i++)
                if (!candidate.TryBoundEdgeTrimGap(new(i), allowance, out _, token))
                    return false;
            body = candidate;
            return true;
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadShearBox(FixedRimShear shear, CancellationToken token)
    {
        var box = Bounds3d.Empty;
        var vertices = new HashSet<Point3d>();
        foreach (var vertex in _vertices)
        {
            if (!vertex.Point.IsFinite || !vertices.Add(vertex.Point))
                return false;
            box = box.Include(vertex.Point);
        }
        var low = box.Min;
        var high = box.Max;
        if (!(low.X < high.X && low.Y < high.Y && low.Z < high.Z) ||
            !MatchesFootprint(shear.AxisU) || !MatchesFootprint(shear.AxisV))
            return false;
        foreach (var point in vertices)
            for (var axis = 0; axis < 3; axis++)
                if (FixedRimShear.Coordinate(point, axis) != FixedRimShear.Coordinate(low, axis) &&
                    FixedRimShear.Coordinate(point, axis) != FixedRimShear.Coordinate(high, axis))
                    return false;

        foreach (var edge in _edges)
        {
            token.ThrowIfCancellationRequested();
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { Degree: 1 } line ||
                !line.Weights.IsEmpty || line.ControlPoints.Length != 2 ||
                line.ControlPoints[0] != GetVertex(start).Point || line.ControlPoints[1] != GetVertex(end).Point ||
                !IsCartesianEdge(line.ControlPoints[0], line.ControlPoints[1]))
                return false;
        }

        var panels = 0;
        var loopIds = new HashSet<BrepLoopId>();
        foreach (var face in _faces)
        {
            token.ThrowIfCancellationRequested();
            if (face.Plane is not { } plane || face.Loops is not [var loopId] || !loopIds.Add(loopId) ||
                face.SurfaceLabel is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || face.ScrewSweepDefinition is not null || face.NativeScrewProvenance is not null ||
                face.Surface is not { DegreeU: 1, DegreeV: 1 } surface || surface.ControlPoints.Length != 4 || !surface.Weights.IsEmpty)
                return false;
            var uAxis = FixedRimShear.ReadAxis(plane.AxisU);
            var vAxis = FixedRimShear.ReadAxis(plane.AxisV);
            if (uAxis < 0 || vAxis < 0 || uAxis == vAxis)
                return false;
            var stationAxis = 3 - uAxis - vAxis;
            var station = FixedRimShear.Coordinate(plane.Origin, stationAxis);
            var side = station == FixedRimShear.Coordinate(low, stationAxis) ? 0 :
                station == FixedRimShear.Coordinate(high, stationAxis) ? 1 : -1;
            if (side < 0)
                return false;
            var panel = 1 << (2 * stationAxis + side);
            if ((panels & panel) != 0)
                return false;
            panels |= panel;
            var domain = surface.ActiveSurfaceBounds;
            var corners = surface.ControlPoints;
            if (!corners.SequenceEqual([plane.Evaluate(domain.U.Min, domain.V.Min), plane.Evaluate(domain.U.Min, domain.V.Max),
                    plane.Evaluate(domain.U.Max, domain.V.Min), plane.Evaluate(domain.U.Max, domain.V.Max)]) ||
                !vertices.Contains(corners[0]) || !vertices.Contains(corners[1]) || !vertices.Contains(corners[2]) ||
                !vertices.Contains(corners[3]) || !HasCompleteShearRim(GetLoop(loopId), surface, domain))
                return false;
        }
        return panels == 63;

        bool MatchesFootprint(int axis)
        {
            var a = FixedRimShear.Coordinate(shear.Target.ControlPoints[0], axis);
            var b = FixedRimShear.Coordinate(shear.Target.ControlPoints[^1], axis);
            return FixedRimShear.Coordinate(low, axis) == Math.Min(a, b) &&
                FixedRimShear.Coordinate(high, axis) == Math.Max(a, b);
        }

        static bool IsCartesianEdge(Point3d a, Point3d b) =>
            (a.X != b.X ? 1 : 0) + (a.Y != b.Y ? 1 : 0) + (a.Z != b.Z ? 1 : 0) == 1;
    }

    private bool HasCompleteShearRim(BrepLoop loop, BSplineSurface surface, Bounds2d domain)
    {
        if (loop.TrimCount != 4 || loop.Vertex is not null)
            return false;
        var sides = 0;
        for (var i = 0; i < 4; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id || !TryReadSheetMorphTrim(trim.ParameterCurve, out var a, out var b) ||
                !domain.Contains(a) || !domain.Contains(b))
                return false;
            var edge = GetEdge(id);
            if (!edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                surface.Evaluate(a.X, a.Y) != GetVertex(edge.StartVertex!.Value).Point ||
                surface.Evaluate(b.X, b.Y) != GetVertex(edge.EndVertex!.Value).Point)
                return false;
            var alongU = a.Y == b.Y;
            var first = alongU ? a.X : a.Y;
            var last = alongU ? b.X : b.Y;
            var fixedCoordinate = alongU ? a.Y : a.X;
            var varyingRange = alongU ? domain.U : domain.V;
            var fixedRange = alongU ? domain.V : domain.U;
            if ((!alongU && a.X != b.X) || !varyingRange.HasSameBounds(Math.Min(first, last), Math.Max(first, last)) ||
                (fixedCoordinate != fixedRange.Min && fixedCoordinate != fixedRange.Max))
                return false;
            var side = (alongU ? 1 : 4) * (fixedCoordinate == fixedRange.Min ? 1 : 2);
            if ((sides & side) != 0)
                return false;
            sides |= side;
        }
        return sides == 15;
    }

    private static bool TryPlaceShearGraph(BrepFace face, FixedRimShear shear, int axisU, [NotNullWhen(true)] out BSplineSurface? graph)
    {
        graph = null;
        var plane = face.Plane!;
        var swap = axisU != shear.AxisU;
        var target = swap ? shear.Target.SwapUV() : shear.Target;
        if (plane.AxisU.Dot(swap ? shear.Plane.AxisV : shear.Plane.AxisU) < 0)
            target = target.ReverseU();
        if (plane.AxisV.Dot(swap ? shear.Plane.AxisU : shear.Plane.AxisV) < 0)
            target = target.ReverseV();
        target = target.Reparameterize(face.Surface.ActiveSurfaceBounds);
        var station = FixedRimShear.Coordinate(plane.Origin, shear.HeightAxis);
        var controls = target.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            var point = controls[i];
            var (height, low) = FloatingPointExpansion.AddWithResidual(FixedRimShear.Coordinate(point, shear.HeightAxis), -shear.Datum);
            var (elevation, high) = FloatingPointExpansion.AddWithResidual(station, height);
            if (!(low == 0 && high == 0 && double.IsFinite(elevation)))
                return false;
            controls[i] = FixedRimShear.SetCoordinate(point, shear.HeightAxis, elevation);
        }
        var original = face.Surface.ControlPoints;
        var stride = target.ControlPointCountV;
        if (controls[0] != original[0] || controls[stride - 1] != original[1] || controls[^stride] != original[2] ||
            controls[^1] != original[3])
            return false;
        graph = new BSplineSurface(target.DegreeU, target.DegreeV, controls, target.KnotsU, target.KnotsV);
        return true;
    }
}
