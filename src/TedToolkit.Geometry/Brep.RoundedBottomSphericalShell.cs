// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent dome and rounded bottom shell regression in solidcore-ops/src/offset/tests.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellRoundedBottomCapsule(ReadOnlySpan<BrepFaceId> openings, double wall, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (_faces.Length != 4 || _edges.Length != 6 || _vertices.Length != 4 ||
            _faces.Any(face => face.DraftedSurface is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null) ||
            _edges.Any(edge => edge.MassAttribute.HasValue) || _vertices.Any(vertex => vertex.MassAttribute.HasValue))
            return null;

        var dome = openings[0];
        var bottom = openings[1];
        if (GetFace(bottom).SurfaceLabel is SphereFaceLabel)
            (dome, bottom) = (bottom, dome);
        var cap = GetFace(dome);
        var sole = GetFace(bottom);
        if (cap.SurfaceLabel is not SphereFaceLabel sphere || sole.MassAttribute.HasValue || sole.Loops.Length != 1 ||
            GetLoop(sole.Loops[0]) is not { TrimCount: 1 } soleLoop || soleLoop.GetTrim(0).Edge is not { } bottomRim ||
            ReadAxialCapPlane(sole, tolerance, allowCapRoundoff: true) is not { } plane ||
            !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        var domeRims = GetFaceEdgeIds(dome).Where(edge => !IsShellBandSeam(dome, edge)).ToArray();
        if (domeRims.Length != 1 ||
            ReadSphericalOpeningCrossing(dome, cap, domeRims[0], wall) is not { CapSide: > 0, FarRim: null } crossing ||
            !HoldsOpeningWallCrossing(dome, domeRims[0], crossing.Reach, cancellationToken))
            return null;
        var flank = GetFace(crossing.Wall);
        if (ReadSeamCylinder(flank) is not { } cylinder || ReadPeriodicBand(flank, domeRims[0]) is not { } stockBand ||
            Across(crossing.Wall, stockBand.FarRim.Edge) is not { } round || Across(bottom, bottomRim) != round ||
            round == dome || round == bottom || ReadRoundTorus(GetFace(round)) is not { } torus)
            return null;

        var axis = cylinder.Frame.ZAxis;
        var center = sphere.Frame.Origin;
        var radius = sphere.Radius;
        var fit = Math.Min(tolerance, Tolerance) / 16;
        if (!(crossing.Roundoff < fit) || Math.Abs(cylinder.Radius - radius) > fit ||
            crossing.Circle.Center.OffsetFrom(center).Length > fit || normal.Cross(axis).Length > 1e-12 ||
            (ReadOutwardFaceUse(bottom).IsReversed ? -normal.Dot(axis) : normal.Dot(axis)) >= 0 ||
            sphere.Frame.ZAxis.Dot(axis) <= 0 || sphere.Frame.ZAxis.Cross(axis).Length > 1e-12 ||
            ReadCircle(bottomRim) is not { } foot || ReadCircle(stockBand.FarRim.Edge) is not { } shoulder)
            return null;

        var fillet = torus.MinorRadius;
        var baseRadius = radius - fillet;
        var height = center.OffsetFrom(foot.Center).Dot(axis);
        if (!(baseRadius > fillet + tolerance && fillet > tolerance && height - fillet > tolerance) ||
            Math.Abs(torus.MajorRadius - baseRadius) > fit || Math.Abs(foot.Radius - baseRadius) > fit ||
            Math.Abs(shoulder.Radius - radius) > fit || torus.Frame.ZAxis.Cross(axis).Length > 1e-12 ||
            torus.Frame.Origin.OffsetFrom(foot.Center.Along(axis, fillet)).Length > fit ||
            shoulder.Center.OffsetFrom(torus.Frame.Origin).Length > fit ||
            center.OffsetFrom(foot.Center.Along(axis, height)).Length > fit ||
            Math.Abs(foot.Center.OffsetFrom(plane.Origin).Dot(normal)) > fit)
            return null;

        var profile = stockBand.Surface;
        var contactRow = stockBand.ContactRow;
        for (var i = 0; i < profile.ControlPoints.Length; i += 2)
        {
            if (!profile.Weights.IsEmpty && profile.Weights[i] != profile.Weights[i + 1] ||
                profile.ControlPoints[i + contactRow].Along(axis, fillet - height)
                    .OffsetFrom(profile.ControlPoints[i + 1 - contactRow]).Length > fit)
                return null;
        }

        var equator = GetEdge(domeRims[0]);
        var seam = equator.Curve.Evaluate(equator.Interval.Min).OffsetFrom(center);
        if (!Frame3d.TryCreateFromStep(foot.Center, axis, seam, out var frame))
            return null;

        var placement = Transform3d.FromFrame(frame);
        var referenceRound = BrepPrimitives.CreateCapsuleBottomRoundForm(baseRadius, fillet, fillet).Transform(placement);
        var referenceDome = SurfaceOfRevolution3d.CreateSphere(sphere.Frame, radius)
            .WithStepDomain(new(0, 0, 360, 90)).ToBSplineSurface();
        if (!MatchesBand(dome, referenceDome, domeRims[0], null, center.Along(axis, radius), out var domeSeam) ||
            !MatchesBand(round, referenceRound, bottomRim, stockBand.FarRim.Edge, null, out var roundSeam))
            return null;
        if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new ArgumentException("Shelling requires a valid outward solid.");
        if (!(fillet - wall > tolerance && radius - wall > tolerance))
            throw new NotSupportedException("The rounded bottom must retain a regular inward round.");

        cancellationToken.ThrowIfCancellationRequested();
        var (shell, faces, rims, seams) = BrepPrimitives.CreateRoundedBottomCapsuleShell(radius, baseRadius, height, fillet, wall, tolerance);
        CarryFace(faces[0], round);
        CarryFace(faces[1], crossing.Wall);
        CarryFace(faces[2], dome);
        CarryFace(faces[3], crossing.Wall);
        CarryFace(faces[4], round);
        lineage?.ReadRoundedBottomCapsule(shell, faces, rims, seams, (round, crossing.Wall, dome),
            (bottomRim, stockBand.FarRim.Edge, domeRims[0]), (roundSeam, stockBand.Seam, domeSeam));
        return shell.Transform(placement, preserveTolerances: true);

        void CarryFace(BrepFaceId target, BrepFaceId source)
        {
            var original = GetFace(source);
            shell._faces[target.Index] = shell._faces[target.Index].WithMassAttribute(original.MassAttribute).WithTolerance(original.Tolerance);
        }

        BrepFaceId? Across(BrepFaceId face, BrepEdgeId edge)
        {
            var uses = GetRadialEdgeUses(edge);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face)
                return null;
            return uses[0].Face == face ? uses[1].Face : uses[1].Face == face ? uses[0].Face : null;
        }

        Circle3d? ReadCircle(BrepEdgeId id)
        {
            var edge = GetEdge(id);
            return edge.StartVertex is not null && edge.StartVertex == edge.EndVertex &&
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is { } curve &&
                curve.TryReadOffsetCircle(fit, out var circle, out var sweep) && sweep == Math.Tau &&
                circle.Frame.ZAxis.Cross(axis).Length <= 1e-12 ? circle : null;
        }

        bool MatchesBand(BrepFaceId faceId, BSplineSurface expected, BrepEdgeId lower, BrepEdgeId? upper, Point3d? pole,
            out BrepEdgeId seamId)
        {
            seamId = default;
            var face = GetFace(faceId);
            if (TryReadOffsetSplineSides(face) is not { } sides)
                return false;
            var actual = face.NurbsForm;
            // The inserted round can store the tube before the orbital direction.
            if (actual.ControlPointCountU != expected.ControlPointCountU &&
                actual.ControlPointCountU == expected.ControlPointCountV &&
                actual.ControlPointCountV == expected.ControlPointCountU)
                expected = expected.SwapUV();
            if (!FitsNet(actual, expected) && !FitsNet(actual, expected.ReverseV()) &&
                !FitsNet(actual, expected.ReverseU()) && !FitsNet(actual, expected.ReverseU().ReverseV()))
                return false;

            var edges = GetFaceEdgeIds(faceId);
            if (edges.Length != (upper.HasValue ? 3 : 2) || !edges.Contains(lower) ||
                upper is { } far && !edges.Contains(far))
                return false;
            var meridian = edges.Single(edge => edge != lower && edge != upper);
            if (!IsShellBandSeam(faceId, meridian))
                return false;
            foreach (var side in sides)
            {
                var section = side.FixedU ? actual.CreateIsoCurveAtU(side.Start.X) : actual.CreateIsoCurveAtV(side.Start.Y);
                if (side.Trim.Edge is { } id)
                {
                    var edge = GetEdge(id);
                    var increasing = side.FixedU ? side.Start.Y < side.End.Y : side.Start.X < side.End.X;
                    if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spatial ||
                        !(increasing ? section : section.Reverse()).FitsAlignedCurve(spatial, fit))
                        return false;
                }
                else if (pole is not { } point || side.Trim.SingularVertex is not { } vertex || GetVertex(vertex).Point.OffsetFrom(point).Length > fit)
                    return false;
            }
            seamId = meridian;
            return true;
        }

        bool FitsNet(BSplineSurface actual, BSplineSurface reference)
        {
            if (actual.DegreeU != reference.DegreeU || actual.DegreeV != reference.DegreeV ||
                actual.ControlPointCountU != reference.ControlPointCountU || actual.ControlPointCountV != reference.ControlPointCountV ||
                actual.Weights.Length != reference.Weights.Length)
                return false;
            var aligned = reference.Reparameterize(actual.ActiveSurfaceBounds);
            if (!actual.KnotsU.SequenceEqual(aligned.KnotsU) || !actual.KnotsV.SequenceEqual(aligned.KnotsV))
                return false;

            var displacement = 0d;
            var weightGap = 0d;
            var reach = 0d;
            for (var i = 0; i < actual.ControlPoints.Length; i++)
            {
                displacement = Math.Max(displacement, actual.ControlPoints[i].OffsetFrom(aligned.ControlPoints[i]).Length);
                weightGap = Math.Max(weightGap, Math.Abs(actual.Weights[i] / aligned.Weights[i] - 1));
                reach = Math.Max(reach, aligned.ControlPoints[i].OffsetFrom(center).Length);
            }
            // Normalization of the positive rational coefficients adds a bounded weight term.
            return weightGap < 1 && displacement + 2 * reach * weightGap / (1 - weightGap) <= fit;
        }
    }
}

public static partial class BrepPrimitives
{
    internal static BSplineSurface CreateCapsuleBottomRoundForm(double baseRadius, double fillet, double level) =>
        RevolveBoreMeridian(CapsuleMeridianArc(new(baseRadius, 0, level), fillet, -Math.PI / 2, 0,
            new(baseRadius, 0, level - fillet), new(baseRadius + fillet, 0, level)));

    internal static (Brep Body, BrepFaceId[] Faces, BrepEdgeId[] Rims, BrepEdgeId[] Seams) CreateRoundedBottomCapsuleShell(
        double radius, double baseRadius, double height, double fillet,
        double wall, double tolerance)
    {
        var innerRadius = radius - wall;
        var innerFillet = fillet - wall;
        var crossing = ReadCircularOpeningTransverse(radius, wall);
        var crown = height + crossing;
        if (!(innerRadius < radius && innerFillet < fillet && crown > height && double.IsFinite(crown)))
            throw new ArithmeticException("The inset or continued dome is below coordinate resolution.");
        var tube = Frame3d.Identity.Translate(new(0, 0, fillet));
        var dome = Frame3d.Identity.Translate(new(0, 0, height));
        var innerTube = MakeFrame(tube.Origin, new(1, 0, 0), new(0, -1, 0));
        // The directed meridian runs up the outside and down the inset. Its last
        // segment is the cylindrical bridge from the inset round to the original bottom rim.
        Point3d[] sections =
        [
            new(baseRadius, 0, 0), new(radius, 0, fillet), new(radius, 0, height),
            new(innerRadius, 0, crown), new(innerRadius, 0, fillet), new(baseRadius, 0, wall),
        ];
        BSplineCurve[] profiles =
        [
            CapsuleMeridianArc(new(baseRadius, 0, fillet), fillet, -Math.PI / 2, 0, sections[0], sections[1]),
            new LineSegment3d(sections[1], sections[2]).ToBSplineCurve(),
            CapsuleMeridianArc(dome.Origin, radius, 0, Math.Atan2(crossing, innerRadius), sections[2], sections[3]),
            new LineSegment3d(sections[3], sections[4]).ToBSplineCurve(),
            CapsuleMeridianArc(new(baseRadius, 0, fillet), innerFillet, -Math.PI / 2, 0, sections[5], sections[4]).Reverse(),
            new LineSegment3d(sections[5], sections[0]).ToBSplineCurve(),
        ];
        IBrepFaceLabel[] labels =
        [
            new TorusFaceLabel(tube, baseRadius, fillet, -Math.PI / 2), new CylinderFaceLabel(tube, radius),
            new SphereFaceLabel(dome, radius), new CylinderFaceLabel(tube, innerRadius),
            new TorusFaceLabel(innerTube, baseRadius, innerFillet, 0), new CylinderFaceLabel(Frame3d.Identity, baseRadius),
        ];
        var boundary = new SolidBoundary(tolerance);
        var bands = Array.ConvertAll(profiles, RevolveBoreMeridian);
        var faces = new BrepFaceId[bands.Length];
        var rims = new BrepEdgeId[bands.Length];
        var seams = new BrepEdgeId[bands.Length];
        for (var i = 0; i < bands.Length; i++)
        {
            var site = sections[i];
            var circle = new Circle3d(Frame3d.Identity.Translate(new(0, 0, site.Z)), site.X);
            rims[i] = boundary.AddRim(bands[i].CreateIsoCurveAtV(0), closed: true, circle);
        }
        for (var i = 0; i < bands.Length; i++)
        {
            var first = rims[i];
            var last = rims[(i + 1) % rims.Length];
            var start = boundary.Start(first);
            var end = boundary.Start(last);
            var seam = boundary.AddSplineEdge(bands[i].CreateIsoCurveAtU(0), start, end);
            seams[i] = seam;
            faces[i] = new(boundary.FaceCount);
            AddSweptFace(boundary, bands[i], new(start, start, first, null), new(end, end, last, null), seam, seam, label: labels[i]);
        }
        return (boundary.Build(), faces, rims, seams);
    }

    private static BSplineCurve CapsuleMeridianArc(Point3d center, double radius, double from, double to, Point3d start, Point3d end)
    {
        var arc = BoreMeridianArc(center, radius, from, to);
        var controls = arc.ControlPoints.ToArray();
        controls[0] = start;
        controls[^1] = end;
        return new(arc.Degree, controls, arc.Knots, arc.Weights);
    }
}
