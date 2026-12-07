// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sweep_meeting_turns in solidcore/src/sweep/screw.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private static bool IsScrewSectionInHalfPlane(BSplineCurve[] curves, Point3d origin, Vector3d axis, Vector3d radial, double reach)
    {
        var plane = axis.Cross(radial);
        var tolerance = 1e-9 * (1 + reach);
        foreach (var curve in curves)
        foreach (var point in curve.ControlPoints)
        {
            var delta = point.OffsetFrom(origin);
            if (delta.Dot(radial) < -tolerance || Math.Abs(delta.Dot(plane)) > tolerance)
                return false;
        }
        return true;
    }

    private static Brep CreateMeetingScrewTurns(BSplineCurve[] source, ScrewOverlapArrangement overlap, Point3d origin,
        Vector3d axis, double pitch, double turns, double radius, double tolerance)
    {
        var whole = (int)Math.Floor(turns);
        var partial = (turns - whole) * Math.Tau;
        var roundoff = 4 * (Math.BitIncrement(1d) - 1) * (turns * Math.Tau);
        var arcs = overlap.Arcs.Select(arc => source[arc.Curve].Extract(arc.Parameters)).ToArray();
        var cylinders = Array.ConvertAll(arcs, curve => ReadScrewTurnCylinder(curve, origin, axis, tolerance));
        var onAxis = Array.ConvertAll(arcs, curve => IsScrewArcOnAxis(curve, origin, axis));
        var splits = new List<double> { 0, Math.Tau };
        if (partial > roundoff && partial < Math.Tau - roundoff)
            splits.Add(partial);
        if (cylinders.Any(cylinder => cylinder is not null) && Math.Abs(Math.PI - partial) * radius > Brep.DefaultTolerance)
            splits.Add(Math.PI);
        splits.Sort();

        var slabs = new ScrewTurnSlab[splits.Count - 1];
        var templateSpans = 0;
        var totalSpans = 0;
        for (var i = 0; i < slabs.Length; i++)
        {
            var domain = new ParameterInterval(splits[i], splits[i + 1]);
            if (!(domain.Length * radius > Brep.DefaultTolerance))
                throw new ArgumentException("A partial screw turn ends within the topology tolerance of a turn boundary.");
            var definitions = Array.ConvertAll(arcs, arc => new ScrewSweepSurface3d(arc, origin, axis, pitch, domain));
            var previousSpans = templateSpans;
            var forms = ScrewSweepSurface3d.BuildScrewBand(definitions, tolerance, ref templateSpans);
            var inPartial = partial > roundoff && domain.Max <= partial + roundoff;
            totalSpans += (templateSpans - previousSpans) * (whole + (inPartial ? 1 : 0));
            if (totalSpans > ScrewSweepSurface3d.MaximumSpanCount)
                throw new ArithmeticException("The meeting screw turns exceed the supported number of spans.");
            var walls = new Brep?[arcs.Length];
            for (var j = 0; j < walls.Length; j++)
            {
                if (onAxis[j])
                    continue;
                var form = forms[j].NurbsForm;
                var cylinder = cylinders[j];
                var label = cylinder is not null && form.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ? cylinder : null;
                var face = new BrepFace(form, [new(0)], false, surfaceLabel: label);
                if (label is null)
                    face = face.WithScrewSweepDefinition(new(forms[j]));
                walls[j] = CreateRectangleSheet(face, useIsocurves: true);
            }
            slabs[i] = new(inPartial, walls);
        }

        var pieces = new List<Brep>();
        var checkedCounts = new HashSet<(int Earlier, int Later)>();
        for (var turn = 0; turn <= whole; turn++)
        {
            var shift = axis.Scale(turn * pitch);
            foreach (var slab in slabs)
            {
                if (turn == whole && !slab.InPartial)
                    continue;
                var later = whole - turn - (slab.InPartial ? 0 : 1);
                if (checkedCounts.Add((turn, later)))
                    overlap.EnsureClosed(turn, later);
                for (var arc = 0; arc < arcs.Length; arc++)
                    if (slab.Walls[arc] is { } wall && overlap.IsExposed(arc, turn, later))
                        pieces.Add(turn == 0 ? wall : wall.Translate(shift));
            }
        }

        pieces.Add(CreateCap(start: true, 0, 0));
        pieces.Add(CreateCap(start: false, whole, partial));
        var sewn = BrepStitcher.StitchAdvanced(pieces.ToArray(), Brep.DefaultTolerance, new(SplitEdgesAtVertices: false));
        var body = BrepStitcher.OrientTrimmedSurfaces(sewn.Body, unifyOnly: false, modelTolerance: Brep.DefaultTolerance).Body;
        if (!body.IsManifoldSolid)
            throw new ArithmeticException("The exposed screw walls and caps did not form a manifold solid.");
        return body.MatchSewnTrimIntervals(0, default, makePortable: true);

        Brep CreateCap(bool start, int turn, double angle)
        {
            var definition = new ScrewSweepSurface3d(arcs[0], origin, axis, pitch, new(0, Math.Tau));
            var placement = definition.GetPlacement(angle);
            var curves = overlap.ReadCap(start, whole).Select(entry =>
            {
                var shifted = axis.Scale((turn + entry.Copy) * pitch);
                return (ICurve3d)MapProfile(arcs[entry.Arc], point => placement.Transform(point).Along(shifted, 1));
            }).ToArray();
            return CreatePlanarFaces(curves, Brep.DefaultTolerance);
        }
    }

    private static bool IsScrewArcOnAxis(BSplineCurve curve, Point3d origin, Vector3d axis)
    {
        foreach (var point in curve.ControlPoints)
            if (point.OffsetFrom(origin).Cross(axis).Length > Brep.DefaultTolerance)
                return false;
        return true;
    }

    private static CylinderFaceLabel? ReadScrewTurnCylinder(BSplineCurve curve, Point3d origin, Vector3d axis, double tolerance)
    {
        if (!curve.TryReadOffsetLine(1e-3 * tolerance, out _))
            return null;
        var delta = curve.ControlPoints[0].OffsetFrom(origin);
        var radial = delta.Subtract(axis.Scale(delta.Dot(axis)));
        var length = radial.Length;
        if (!(length >= 1e-6))
            return null;
        foreach (var point in curve.ControlPoints)
        {
            var other = point.OffsetFrom(origin);
            if (other.Subtract(axis.Scale(other.Dot(axis))).Subtract(radial).Length > 1e-3 * tolerance)
                return null;
        }
        return Frame3d.TryCreateFromStep(origin, axis, radial, out var frame) ? new(frame, length) : null;
    }

    private sealed record ScrewTurnSlab(bool InPartial, Brep?[] Walls);
}
