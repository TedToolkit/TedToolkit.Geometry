// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts planar_sides in solidcore-ops/src/sweep.rs and the line triangle case of curve/path.rs::point_off_plane_of.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static Brep? TryLoftPlanarSides(ImmutableArray<ICurve3d>[] sections, int degree, bool capEnds,
        double modelTolerance, CancellationToken cancellationToken)
    {
        const double faceTolerance = 1e-6;
        if (sections.Length != 2 || degree is < 1 or > 3 || sections[0].Length is < 3 or > 8192 ||
            sections[0].Length != sections[1].Length || !(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            return null;

        var bottom = new Point3d[sections[0].Length];
        var top = new Point3d[sections[1].Length];
        for (var i = 0; i < bottom.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (sections[0][i] is not LineSegment3d first || sections[1][i] is not LineSegment3d second)
                return null;
            bottom[i] = first.Start;
            top[i] = second.Start;
        }
        if (SweepPathQueries.CompareClosedLoop(sections[0].AsSpan(), faceTolerance) != ToleranceVerdict.Yes ||
            SweepPathQueries.CompareClosedLoop(sections[1].AsSpan(), faceTolerance) != ToleranceVerdict.Yes)
            return null;

        for (var i = 0; i < bottom.Length; i++)
        {
            var next = (i + 1) % bottom.Length;
            if (!IsPlanarLoftSide(bottom[i], bottom[next], top[next], top[i]))
                return null;
        }

        Brep body;
        try
        {
            var faces = new List<Brep>(bottom.Length + (capEnds ? 2 : 0));
            if (capEnds)
            {
                faces.Add(BuildFace(bottom));
                faces.Add(BuildFace(top));
            }
            for (var i = 0; i < bottom.Length; i++)
            {
                var next = (i + 1) % bottom.Length;
                faces.Add(BuildFace([bottom[i], bottom[next], top[next], top[i]]));
            }
            body = BrepStitcher.StitchAndOrient(faces.ToArray(), modelTolerance, cancellationToken);
        }
        catch (Exception failure) when (failure is ArgumentException or ArithmeticException or InvalidOperationException)
        {
            // The native planar builder falls back to the interpolated skin when face construction or stitching fails.
            return null;
        }
        // The native closed-result contract accepts a completed face-use split at zero volume.
        if (capEnds && !body.Faces.IsEmpty && !body.IsManifoldSolid &&
            body.SplitClosedRegion(new(new(0), body.Faces[0].FirstSideIsReversed),
                findExterior: false, cancellationToken) is { } split)
            body = split.Body;
        if (body.Faces.IsEmpty || capEnds && !body.IsManifoldSolid)
            throw new InvalidOperationException("The sewn planar loft does not have the requested topology.");
        return body;

        Brep BuildFace(ReadOnlySpan<Point3d> points)
        {
            var boundary = new ICurve3d[points.Length];
            for (var i = 0; i < points.Length; i++)
                boundary[i] = new LineSegment3d(points[i], points[(i + 1) % points.Length]);
            return BrepPrimitives.CreatePlanarFaces(boundary, faceTolerance, cancellationToken);
        }
    }

    private static bool IsPlanarLoftSide(Point3d first, Point3d second, Point3d third, Point3d fourth)
    {
        const double ratio = 1e-9;
        if (CertifiedGeometry.Distance(second, first).Above(ratio) != ToleranceVerdict.Yes ||
            CertifiedGeometry.Distance(third, second).Above(ratio) != ToleranceVerdict.Yes ||
            CertifiedGeometry.Distance(first, third).Above(ratio) != ToleranceVerdict.Yes ||
            CertifiedGeometry.Distance(fourth, third).Above(ratio) != ToleranceVerdict.Yes)
            return false;

        var a = second.OffsetFrom(first);
        var b = third.OffsetFrom(first);
        if (!CertifiedGeometry.TryGetUnitDirection(a.Cross(b), out var sampledNormal) ||
            !CertifiedGeometry.TryGetUnitDirection(sampledNormal, out var normal))
            return false;

        var size = Math.Max(a.Length, b.Length) * (1 - CertifiedGeometry.Gamma(6));
        var aHeight = OffPlane(a, normal);
        var bHeight = OffPlane(b, normal);
        var delta = Math.Max(aHeight.Value + aHeight.ErrorBound, bHeight.Value + bHeight.ErrorBound) *
            (1 + CertifiedGeometry.Gamma(2));
        var up = size * (1 + 2 * CertifiedGeometry.Gamma(6));
        var floor = (ratio * Math.Max(1, up) + delta) * (1 + CertifiedGeometry.Gamma(4));
        var height = OffPlane(fourth.OffsetFrom(first), normal);
        var difference = new BoundedScalar(height.Value - floor,
            height.ErrorBound + CertifiedGeometry.Gamma(1) * (height.Value + floor));
        return difference.Above(0) == ToleranceVerdict.No;

        static BoundedScalar OffPlane(Vector3d offset, Vector3d normal) => new(Math.Abs(offset.Dot(normal)),
            (2 * CertifiedGeometry.Gamma(1) + 2 * CertifiedGeometry.UnitComponentError + 2 * CertifiedGeometry.Gamma(3)) *
            offset.Length * (1 + CertifiedGeometry.Gamma(5)));
    }
}
