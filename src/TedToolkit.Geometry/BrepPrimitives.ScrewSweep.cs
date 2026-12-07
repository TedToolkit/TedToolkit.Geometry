// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's sweep/screw.rs, including the shared walls and terminal caps. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Sweeps a closed planar profile about an axis with axial advance and caps both ends.</summary>
    /// <param name="curves">The profile curves in the starting plane.</param>
    /// <param name="axisOrigin">A point on the screw axis.</param>
    /// <param name="axisDirection">The screw axis direction, which will be normalized.</param>
    /// <param name="pitch">The signed advance per turn.</param>
    /// <param name="turns">A positive number of right-handed turns, from 0.001 to 200.</param>
    /// <param name="radialOffsets">Optional (turn, offset) stations in ascending order. Offsets move the profile away from the axis before rotation.</param>
    /// <param name="tolerance">The permitted model-space deviation of the walls, from 0.000001 to 1000.</param>
    /// <returns>A capped manifold boundary representation.</returns>
    /// <exception cref="ArgumentException">The axis, profile, or offset law is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The pitch, turn count, or tolerance is outside its range.</exception>
    /// <exception cref="ArithmeticException">A finite manifold construction fitting the tolerance could not be built.</exception>
    public static Brep CreateScrewSweep(ReadOnlySpan<ICurve3d> curves, Point3d axisOrigin, Vector3d axisDirection,
        double pitch, double turns, ReadOnlySpan<(double Turn, double Offset)> radialOffsets = default, double tolerance = 1e-5)
    {
        const double maxCoordinate = 1e9;
        if (!(axisOrigin.OffsetFrom(default).MaximumMagnitude <= maxCoordinate) ||
            !axisDirection.TryGetLengthAndDirection(out var axisLength, out var axis) ||
            !(axisLength > 1e-12 && double.IsFinite(axisLength)))
            throw new ArgumentException("Supply an in-range point and a nonzero finite screw axis.");
        if (!(Math.Abs(pitch) > 1e-6 && Math.Abs(pitch) < maxCoordinate))
            throw new ArgumentOutOfRangeException(nameof(pitch));
        if (!(turns >= 0.001 && turns <= 200))
            throw new ArgumentOutOfRangeException(nameof(turns));
        if (!(tolerance >= 1e-6 && tolerance <= 1000))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (curves.IsEmpty)
            throw new ArgumentException("Supply a closed planar screw profile.", nameof(curves));
        if (radialOffsets.Length > 1024)
            throw new ArgumentException("An offset law supports at most 1024 stations.", nameof(radialOffsets));

        var splines = new BSplineCurve[curves.Length];
        var farthest = default(Vector3d);
        var reach = 0d;
        for (var i = 0; i < splines.Length; i++)
        {
            var curve = ReadSweepSpline(curves[i], Brep.DefaultTolerance, nameof(curves));
            splines[i] = curve;
            foreach (var point in curve.ControlPoints)
            {
                if (!(point.OffsetFrom(default).MaximumMagnitude <= maxCoordinate))
                    throw new ArgumentException("A screw profile control point exceeds the coordinate range.", nameof(curves));
                var radial = Radial(point);
                var length = radial.Length;
                if (length > reach)
                {
                    farthest = radial;
                    reach = length;
                }
            }
        }
        if (!(reach > 1e-6))
            throw new ArgumentException("The profile lies on the screw axis.", nameof(curves));
        var radialDirection = farthest.Divide(reach);
        var law = radialOffsets.IsEmpty ? null : ReadScrewLaw(radialOffsets, radialDirection, splines,
            axisOrigin, axis, turns, reach);
        var profile = PrepareSweepProfile(splines, Brep.DefaultTolerance, _ => axis.Cross(radialDirection));
        if (profile.CapFrame is not { } capFrame)
            throw new ArgumentException("Screw sweep requires closed planar profile regions.", nameof(curves));

        if (turns >= 1 && IsScrewSectionInHalfPlane(splines, axisOrigin, axis, radialDirection, reach) &&
            ScrewOverlapArrangement.Create(splines, axisOrigin, axis, radialDirection, pitch, turns, Brep.DefaultTolerance) is { } overlap)
        {
            if (law is not null)
                throw new ArgumentException("A radial offset law is unsupported when the screw turns meet.", nameof(radialOffsets));
            return CreateMeetingScrewTurns(splines, overlap, axisOrigin, axis, pitch, turns, reach, tolerance);
        }

        var cylinders = new bool[profile.Edges.Length];
        for (var i = 0; i < cylinders.Length; i++)
        {
            var section = profile.Edges[i].Curve;
            if (!section.TryReadOffsetLine(1e-3 * tolerance, out _))
                continue;
            var start = Radial(section.ControlPoints[0]);
            var end = Radial(section.ControlPoints[^1]);
            var projected = end.Subtract(start);
            var near = projected.TryNormalizeDirection(out var along)
                ? start.Add(along.Scale(Math.Clamp(-start.Dot(along), 0, projected.Length))).Length
                : start.Length;
            cylinders[i] = near >= 1e-6 && Math.Max(start.Length, end.Length) - near <= 1e-3 * tolerance;
        }

        var total = Math.Tau * turns;
        var breaks = GetScrewBandBreaks(total, cylinders.Contains(true), law);
        var boundary = new SolidBoundary();
        var spanCount = 0;
        CurveSweepStation? previous = null;
        for (var i = 1; i < breaks.Length; i++)
        {
            var domain = new ParameterInterval(breaks[i - 1], breaks[i]);
            var definitions = Array.ConvertAll(profile.Edges, edge =>
                new ScrewSweepSurface3d(edge.Curve, axisOrigin, axis, pitch, domain, law));
            var sweeps = ScrewSweepSurface3d.BuildScrewBand(definitions, tolerance, ref spanCount);
            var forms = Array.ConvertAll(sweeps, sweep => sweep.NurbsForm);
            if (previous is null)
            {
                previous = AddCurveSweepStation(boundary, profile, ReadSections(forms, atStart: true), Brep.DefaultTolerance);
                AddCap(previous, definitions[0].GetPlacement(domain.Min), reverse: false);
            }
            var following = AddCurveSweepStation(boundary, profile, ReadSections(forms, atStart: false), Brep.DefaultTolerance);
            var labels = new IBrepFaceLabel?[forms.Length];
            if (law is null || law.Evaluate(domain.Min).Offset == law.Evaluate(domain.Max).Offset)
            {
                for (var j = 0; j < forms.Length; j++)
                {
                    if (!cylinders[j])
                        continue;
                    var radial = Radial(forms[j].Evaluate(domain.Min, forms[j].DomainV.Start));
                    var radius = radial.Length;
                    if (!(radius > 0) || !Frame3d.TryCreateFromStep(axisOrigin, axis, radial, out var frame))
                        continue;
                    if (forms[j].LiesOnAnalyticSupport(new CylinderSurface3d(frame, radius)))
                        labels[j] = new CylinderFaceLabel(frame, radius);
                }
            }
            var retained = new BrepSweepSurface3d?[sweeps.Length];
            for (var j = 0; j < retained.Length; j++)
            {
                if (labels[j] is null)
                    retained[j] = new(sweeps[j]);
            }
            AddCurveSweepBand(boundary, profile, forms, previous, following, labels, retained);
            if (i + 1 == breaks.Length)
                AddCap(following, definitions[0].GetPlacement(domain.Max), reverse: true);
            previous = following;
        }

        var body = boundary.BuildSweep();
        if (!body.IsManifoldSolid)
            throw new ArithmeticException("The screw sweep did not produce a manifold solid.");
        return body;

        Vector3d Radial(Point3d point)
        {
            var arm = point.OffsetFrom(axisOrigin);
            return arm.Subtract(axis.Scale(arm.Dot(axis)));
        }

        void AddCap(CurveSweepStation station, Transform3d placement, bool reverse)
        {
            var frame = MakeFrame(placement.Transform(capFrame.Origin), placement.Transform(capFrame.XAxis),
                placement.Transform(capFrame.YAxis));
            AddProfileCaps(boundary, profile, frame, Array.ConvertAll(station.Edges, edge => edge!.Value), reverse);
        }
    }

    private static RadialSweepLaw ReadScrewLaw(ReadOnlySpan<(double Turn, double Offset)> offsets,
        Vector3d radial, BSplineCurve[] curves, Point3d origin, Vector3d axis, double turns, double reach)
    {
        var nearest = reach;
        var planeTolerance = 1e-9 * (1 + reach);
        foreach (var curve in curves)
        foreach (var point in curve.ControlPoints)
        {
            var arm = point.OffsetFrom(origin);
            var projected = arm.Subtract(axis.Scale(arm.Dot(axis)));
            var along = projected.Dot(radial);
            if (!(projected.Subtract(radial.Scale(along)).Length <= planeTolerance && along >= -planeTolerance))
                throw new ArgumentException("Radial offsets require a profile in one half-plane bounded by the screw axis.", nameof(curves));
            nearest = Math.Min(nearest, along);
        }

        var stations = new (double Angle, double Offset)[offsets.Length];
        for (var i = 0; i < stations.Length; i++)
        {
            var (turn, offset) = offsets[i];
            if (!(turn >= 0 && turn <= turns && Math.Abs(offset) < 1e9 && nearest + offset > 1e-6))
                throw new ArgumentException("An offset station is outside the sweep range or reaches the screw axis.", nameof(offsets));
            stations[i] = (turn * Math.Tau, offset);
        }
        return new(radial, stations);
    }

    private static double[] GetScrewBandBreaks(double total, bool hasCylinder, RadialSweepLaw? law)
    {
        var breaks = new List<double> { 0, total };
        if (law is not null)
        {
            foreach (var angle in law.Angles)
            {
                if (angle > 0 && angle < total)
                    breaks.Add(angle);
            }
        }
        for (var half = Math.PI; hasCylinder && half < total - Math.Tau / 16; half += Math.PI)
        {
            if (!breaks.Exists(angle => Math.Abs(angle - half) < Math.Tau / 16))
                breaks.Add(half);
        }
        breaks.Sort();
        return [.. breaks];
    }
}
