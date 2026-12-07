// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the meridian offset in solidcore-ops/src/offset/tests.rs::a_napkin_ring_grows_by_its_rims_ring_tori.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? TryOffsetRoundedSphericalBore(double distance, double tolerance, CancellationToken cancellationToken)
    {
        if (_faces.Length != 2 || _loops.Length != 2 || _edges.Length != 4 || _vertices.Length != 2 ||
            _regions.Length != 2 || _shells.Length != 2 ||
            Array.Exists(_faces, face => face.DraftedSurface is not null) ||
            Array.Exists(_edges, edge => edge.MassAttribute.HasValue) ||
            Array.Exists(_vertices, vertex => vertex.MassAttribute.HasValue))
            return null;

        var sphereId = new BrepFaceId(_faces[0].SurfaceLabel is SphereFaceLabel ? 0 : 1);
        var boreId = new BrepFaceId(1 - sphereId.Index);
        var sphereFace = GetFace(sphereId);
        var boreFace = GetFace(boreId);
        if (sphereFace.SurfaceLabel is not SphereFaceLabel sphere || boreFace.SurfaceLabel is not CylinderFaceLabel bore ||
            !(tolerance < bore.Radius && bore.Radius < sphere.Radius && double.IsFinite(sphere.Radius)))
            return null;

        var center = sphere.Frame.Origin;
        var axis = bore.Frame.ZAxis;
        var resolution = CertifiedGeometry.Gamma(512) * Math.Max(1, Math.Max(sphere.Radius, center.MaximumMagnitude));
        if (!(resolution < tolerance / 16) || center.OffsetFrom(bore.Frame.Origin).Cross(axis).Length > resolution ||
            !Frame3d.TryCreateFromStep(center, axis, _vertices[0].Point.OffsetFrom(center), out var frame))
            return null;

        var height = CircularLineIntersection.HalfChordLength(sphere.Radius, bore.Radius);
        if (!(height > tolerance))
            return null;
        var lower = frame.ToWorld(new Point3d(bore.Radius, 0, -height));
        var upper = frame.ToWorld(new Point3d(bore.Radius, 0, height));
        if (!(Near(_vertices[0].Point, lower) && Near(_vertices[1].Point, upper)) &&
            !(Near(_vertices[1].Point, lower) && Near(_vertices[0].Point, upper)))
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        var forms = BrepPrimitives.CreateSphericalBoreReferenceBands(sphere.Radius, bore.Radius, height);
        var placement = Transform3d.FromFrame(frame);
        if (ReadRoundedBoreBand(sphereId, forms.Sphere.Transform(placement), resolution) is not { } outer ||
            ReadRoundedBoreBand(boreId, forms.Bore.Transform(placement), resolution) is not { } inner ||
            outer.Start != inner.End || outer.End != inner.Start || outer.Seam == inner.Seam)
            return null;

        if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new ArgumentException("The rounded offset requires an outward spherical bore.");
        if (!(distance > Math.Max(tolerance, 1e-12)))
            throw new ArithmeticException("The round radius is below the modeling resolution.");
        if (!(bore.Radius - distance > tolerance + resolution))
            throw new NotSupportedException("The rounded offset brings the spherical bore to the axis.");
        if (!(sphere.Radius + distance > sphere.Radius && bore.Radius - distance < bore.Radius &&
              double.IsFinite(sphere.Radius + distance)))
            throw new ArithmeticException("The rounded bore offset exceeds the available coordinate precision.");

        cancellationToken.ThrowIfCancellationRequested();
        var rounded = BrepPrimitives.CreateRoundedSphericalBore(sphere.Radius, bore.Radius, height, distance, tolerance);
        rounded._faces[0] = rounded._faces[0].WithMassAttribute(sphereFace.MassAttribute).WithTolerance(sphereFace.Tolerance);
        rounded._faces[2] = rounded._faces[2].WithMassAttribute(boreFace.MassAttribute).WithTolerance(boreFace.Tolerance);
        rounded = rounded.Transform(placement, preserveTolerances: true);
        if (!rounded.HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new InvalidOperationException("The displaced spherical bore and rim rounds do not enclose one outward solid.");
        return rounded;

        bool Near(Point3d first, Point3d second) => first.OffsetFrom(second).Length <= resolution;
    }

    private (BrepEdgeId Start, BrepEdgeId End, BrepEdgeId Seam)? ReadRoundedBoreBand(BrepFaceId id,
        BSplineSurface expected, double resolution)
    {
        var face = GetFace(id);
        if (TryReadOffsetSplineSides(face) is not { } sides)
            return null;
        var surface = face.NurbsForm;
        var reversed = ReadOutwardFaceUse(id).IsReversed;
        var reference = reversed ? expected.ReverseV() : expected;
        if (!MatchesCanonicalBoreBand(surface, reference, resolution))
            return null;

        var lower = sides.Single(side => side.Side == SurfaceBoundarySides.MinimumV).Trim.Edge;
        var upper = sides.Single(side => side.Side == SurfaceBoundarySides.MaximumV).Trim.Edge;
        var firstSeam = sides.Single(side => side.Side == SurfaceBoundarySides.MinimumU).Trim.Edge;
        var lastSeam = sides.Single(side => side.Side == SurfaceBoundarySides.MaximumU).Trim.Edge;
        if (lower is not { } low || upper is not { } high || firstSeam is not { } seam || seam != lastSeam ||
            low == high || low == seam || high == seam || !IsShellBandSeam(id, seam) ||
            GetEdge(low).StartVertex is not { } lowVertex || GetEdge(low).EndVertex != lowVertex ||
            GetEdge(high).StartVertex is not { } highVertex || GetEdge(high).EndVertex != highVertex || lowVertex == highVertex)
            return null;

        // Verify the modeled rims and both sides of the seam against the axes of the proved band.
        foreach (var side in sides)
        {
            var edge = GetEdge(side.Trim.Edge!.Value);
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spatial)
                return null;
            var section = side.FixedU ? surface.CreateIsoCurveAtU(side.Start.X) : surface.CreateIsoCurveAtV(side.Start.Y);
            var increasing = side.FixedU ? side.Start.Y < side.End.Y : side.Start.X < side.End.X;
            if (!(increasing ? section : section.Reverse()).FitsAlignedCurve(spatial, resolution))
                return null;
        }
        return reversed ? (high, low, seam) : (low, high, seam);
    }

    private static bool MatchesCanonicalBoreBand(BSplineSurface actual, BSplineSurface reference, double resolution)
    {
        // With the same positive rational basis the surface difference is a convex combination of control differences.
        if (actual.DegreeU != reference.DegreeU || actual.DegreeV != reference.DegreeV ||
            !actual.KnotsU.SequenceEqual(reference.KnotsU) || !actual.KnotsV.SequenceEqual(reference.KnotsV) ||
            !actual.Weights.SequenceEqual(reference.Weights))
            return false;
        var controls = actual.ControlPoints;
        for (var i = 0; i < controls.Length; i++)
            if (!(controls[i].OffsetFrom(reference.ControlPoints[i]).Length <= resolution))
                return false;
        return true;
    }
}

public static partial class BrepPrimitives
{
    internal static (BSplineSurface Sphere, BSplineSurface Bore) CreateSphericalBoreReferenceBands(double radius, double bore, double height)
    {
        var latitude = Math.Atan2(height, bore);
        return (RevolveBoreMeridian(BoreMeridianArc(default, radius, -latitude, latitude)),
            RevolveBoreMeridian(new LineSegment3d(new(bore, 0, height), new(bore, 0, -height)).ToBSplineCurve()));
    }

    internal static Brep CreateRoundedSphericalBore(double radius, double bore, double height, double distance, double tolerance)
    {
        var latitude = Math.Atan2(height, bore);
        var wide = radius + distance;
        var narrow = bore - distance;
        var outerHeight = height + distance * (height / radius);
        var outerRim = bore + distance * (bore / radius);
        var sphere = RevolveBoreMeridian(BoreMeridianArc(default, wide, -latitude, latitude));
        var upper = RevolveBoreMeridian(BoreMeridianArc(new(bore, 0, height), distance, latitude, Math.PI));
        var wall = RevolveBoreMeridian(new LineSegment3d(new(narrow, 0, height), new(narrow, 0, -height)).ToBSplineCurve());
        var lower = RevolveBoreMeridian(BoreMeridianArc(new(bore, 0, -height), distance, Math.PI, Math.Tau - latitude));

        var boundary = new SolidBoundary(tolerance);
        var sphereBottom = AddRim(sphere, 0, outerRim, -outerHeight);
        var sphereTop = AddRim(sphere, 1, outerRim, outerHeight);
        var boreTop = AddRim(wall, 0, narrow, height);
        var boreBottom = AddRim(wall, 1, narrow, -height);
        AddBand(sphere, sphereBottom, sphereTop, new SphereFaceLabel(Frame3d.Identity, wide));
        AddBand(upper, sphereTop, boreTop, new TorusFaceLabel(Frame3d.Identity.Translate(new(0, 0, height)), bore, distance, latitude));
        AddBand(wall, boreTop, boreBottom, new CylinderFaceLabel(Frame3d.Identity, narrow));
        AddBand(lower, boreBottom, sphereBottom, new TorusFaceLabel(Frame3d.Identity.Translate(new(0, 0, -height)), bore, distance, Math.PI));
        return boundary.Build();

        BrepEdgeId AddRim(BSplineSurface surface, double station, double rimRadius, double level) =>
            boundary.AddRim(surface.CreateIsoCurveAtV(station), closed: true,
                new Circle3d(Frame3d.Identity.Translate(new(0, 0, level)), rimRadius));

        void AddBand(BSplineSurface surface, BrepEdgeId from, BrepEdgeId to, IBrepFaceLabel label)
        {
            var start = boundary.Start(from);
            var end = boundary.Start(to);
            var seam = boundary.AddSplineEdge(surface.CreateIsoCurveAtU(0), start, end);
            AddSweptFace(boundary, surface, new(start, start, from, null), new(end, end, to, null), seam, seam, label: label);
        }
    }

    private static BSplineCurve BoreMeridianArc(Point3d center, double radius, double from, double to)
    {
        var frame = MakeFrame(center, new(1, 0, 0), new(0, 0, 1));
        return new CircularArc3d(new Circle3d(frame, radius), from, to).ToBSplineCurve();
    }

    private static BSplineSurface RevolveBoreMeridian(BSplineCurve profile) =>
        BSplineSurface.CreateRevolutionSector(profile, Frame3d.Identity, new(0, 360));
}
