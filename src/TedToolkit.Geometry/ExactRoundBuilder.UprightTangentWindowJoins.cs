// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the tangent control of the SolidCore #23151 window rim.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct WindowTangentStation(double FirstU, double SecondU, BSplineCurve Section);

    private static bool TryReadUprightTangentStation(Brep stock, WindowSpine first, WindowSpine second,
        WindowRuling ruling, Vector3d inward, double radius, double tolerance, out WindowTangentStation station)
    {
        station = default;
        var corner = stock.GetVertex(ruling.Corner).Point;
        if (!TryReadTerminalRay(first.Source, ruling.Corner, corner, out var firstU, out var firstRay) ||
            !TryReadTerminalRay(second.Source, ruling.Corner, corner, out var secondU, out var secondRay))
            return false;

        // The Boolean carrier can contain arithmetic noise normal to its cap plane.
        // Classify here at the unit-direction roundoff scale, then certify both complete arc lifts.
        var roundoff = CertifiedGeometry.Gamma(64);
        if (!firstRay.TryNormalizeDirection(out var tangent) || !secondRay.TryNormalizeDirection(out var other) ||
            tangent.Dot(other) >= 0 || tangent.Cross(other).Length > roundoff ||
            Math.Abs(tangent.Dot(inward)) > roundoff || Math.Abs(other.Dot(inward)) > roundoff ||
            !inward.Cross(tangent).TryNormalizeDirection(out var transverse) ||
            !TryReadWallNormal(first.Source, firstU, out var normalA) ||
            !TryReadWallNormal(second.Source, secondU, out var normalB))
            return false;

        if (transverse.Dot(normalA) < 0)
            transverse = transverse.Scale(-1);
        if (transverse.Dot(normalA) <= 0 || transverse.Dot(normalB) <= 0 ||
            transverse.Cross(normalA).Length > 1e-10 || transverse.Cross(normalB).Length > 1e-10 ||
            ruling.Point.OffsetFrom(corner.Along(inward, radius)).Length > tolerance / 64)
            return false;

        // The original sharp corner is the intersection of the quarter arc's endpoint tangents.
        // Keep the held wall point exactly as stored on the source ruling. The resulting
        // rounded representation is certified against both round forms before joining.
        var flat = corner.Along(transverse, radius);
        var section = new BSplineCurve(2, [flat, corner, ruling.Point], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
        station = new(firstU, secondU, section);
        return true;

        bool TryReadWallNormal(WindowGuide guide, double u, out Vector3d normal)
        {
            normal = default;
            if (stock.GetRadialEdgeUses(guide.Id) is not [var a, var b] ||
                !stock.TryReadRadialFaceSides(guide.Front.Face, guide.Wall, out _, out var material, requireMaterial: true))
                return false;
            var wall = a.Face == guide.Wall ? a : b;
            if (wall.Face != guide.Wall || !stock.TryGetEdgeUseFaceFrame(wall, u, material, out var frame))
                return false;
            normal = frame.Normal.Direction;
            return true;
        }
    }

    private static bool TryReadTerminalRay(WindowGuide guide, BrepVertexId corner, Point3d position,
        out double u, out Vector3d ray)
    {
        u = 0;
        ray = default;
        if (guide.Edge.Curve is not BSplineCurve { IsClamped: true } curve || curve.ControlPoints.Length < 2 ||
            !guide.Edge.Interval.HasSameBounds(curve.DomainStart, curve.DomainEnd))
            return false;

        var start = guide.Start == corner;
        if (!start && guide.End != corner)
            return false;
        var controls = curve.ControlPoints;
        if (controls[start ? 0 : controls.Length - 1] != position)
            return false;

        // Positive endpoint weights scale the Cartesian terminal control ray without changing its direction.
        ray = controls[start ? 1 : controls.Length - 2].OffsetFrom(position);
        u = start ? guide.Edge.Interval.Min : guide.Edge.Interval.Max;
        return ray != default && ray.IsFinite;
    }

    private static bool TryBuildUprightTangentJoin(UprightWindowBand first, UprightWindowBand second,
        WindowRuling ruling, WindowTangentStation station, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out UprightWindowJoin? join)
    {
        join = null;
        if (!TryReadTrim(first, station.FirstU, out var trimA, out var liftA) ||
            !TryReadTrim(second, station.SecondU, out var trimB, out var liftB))
            return false;
        join = new(ruling.Corner, ruling.Edge, ruling.Parameter, ruling.Point,
            new(station.Section, trimA, trimB, liftA, liftB));
        return true;

        bool TryReadTrim(UprightWindowBand band, double u, [NotNullWhen(true)] out BSplineCurve2d? trim,
            out double lift)
        {
            trim = null;
            lift = 0;
            var clock = new ParameterInterval(0, 1);
            var form = band.Form;
            if (!form.HasVerifiedSplineForm || !form.Domain.U.HasSameBounds(band.OriginalU) || form.Domain.V != clock ||
                u != band.OriginalU.Min && u != band.OriginalU.Max)
                return false;

            var section = form.NurbsForm.CreateIsoCurveAtU(u, clock);
            if (!band.PlaneIsFirst)
                section = section.Reverse();
            if (!TryCertifyRoundIsocurve(station.Section, section, clock, form, tolerance, cancellationToken, out lift))
                return false;

            var flat = band.PlaneIsFirst ? 0d : 1d;
            trim = new(1, [new(u, flat), new(u, 1 - flat)], [0, 0, 1, 1]);
            return true;
        }
    }
}
