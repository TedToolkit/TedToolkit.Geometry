// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// The held cylinder chart qualification selects the ported query/contact.rs boundary search.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal static bool HasNativeCoaxialCylinderContactPair(Brep first, Brep second)
    {
        if (ReferenceEquals(first, second) ||
            !first._faces.Any(face => face.SurfaceLabel is CylinderFaceLabel) ||
            !second._faces.Any(face => face.SurfaceLabel is CylinderFaceLabel) ||
            !first.IsManifoldSolid || !second.IsManifoldSolid)
            return false;

        var firstWalls = ReadNativeContactCylinderWalls(first);
        var secondWalls = ReadNativeContactCylinderWalls(second);
        foreach (var a in firstWalls)
        foreach (var b in secondWalls)
        {
            if (a.Outward == b.Outward)
                continue;
            var bore = a.Outward ? b : a;
            var peg = a.Outward ? a : b;
            if (!(peg.Radius < bore.Radius) ||
                peg.Axis != bore.Axis && peg.Axis != bore.Axis.Scale(-1) ||
                peg.Origin.OffsetFrom(bore.Origin).Cross(bore.Axis) != default)
                continue;

            var boreHeights = HeightsOn(bore, bore.Origin, bore.Axis);
            var pegHeights = HeightsOn(peg, bore.Origin, bore.Axis);
            if (boreHeights.TryIntersect(pegHeights, out var common) && common.Length > 0)
                return true;
        }
        return false;

        static ParameterInterval HeightsOn(NativeContactCylinderWall wall, Point3d origin, Vector3d axis) =>
            new(wall.Start.OffsetFrom(origin).Dot(axis), wall.End.OffsetFrom(origin).Dot(axis));
    }

    private readonly record struct NativeContactCylinderWall(Point3d Origin, Vector3d Axis, double Radius,
        Point3d Start, Point3d End, bool Outward);

    private static List<NativeContactCylinderWall> ReadNativeContactCylinderWalls(Brep body)
    {
        var walls = new List<NativeContactCylinderWall>();
        var material = ReadMaterialSides(body);
        for (var i = 0; i < body._faces.Length; i++)
        {
            var face = body._faces[i];
            if (face.SurfaceLabel is not CylinderFaceLabel { Radius: > 0 and < double.PositiveInfinity } cylinder ||
                !cylinder.Frame.IsValid() || material[i] is not { } side ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || face.ScrewSweepDefinition is not null)
                continue;

            try
            {
                var natural = face.NurbsForm.ActiveSurfaceBounds;
                var domain = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
                var reach = Math.Max(DefaultTolerance, Math.Max(body.Tolerance, face.Tolerance));
                if (domain.U != natural.U || !IsNaturalCylinderSectionChart(face.NurbsForm, cylinder, reach) ||
                    CertifiedFaceTrims.TryCreate(body, face)?.CoversRectangle(domain) != true)
                    continue;

                var u = domain.U.Midpoint;
                var v = domain.V.Midpoint;
                var (point, du, dv) = face.NurbsForm.EvaluateWithDerivatives(u, v);
                var axis = cylinder.Frame.ZAxis;
                var offset = point.OffsetFrom(cylinder.Frame.Origin);
                var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
                var sideOfSupport = du.Cross(dv).Dot(radial);
                if (!double.IsFinite(sideOfSupport) || sideOfSupport == 0)
                    continue;
                var start = face.NurbsForm.Evaluate(u, domain.V.Min);
                var end = face.NurbsForm.Evaluate(u, domain.V.Max);
                walls.Add(new(cylinder.Frame.Origin, axis, cylinder.Radius, start, end,
                    (sideOfSupport > 0) == side.IsReversed));
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                // An unproved wall stays on the existing general contact path.
            }
        }
        return walls;
    }
}
