// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the split-dome case of offset/offset_executive/reach/opening.rs and offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellSplitSphericalOpening(ReadOnlySpan<BrepFaceId> openings, double wall, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (_faces.Length != 4 || _edges.Length != 6 || _vertices.Length != 4 ||
            _edges.Any(edge => edge.MassAttribute.HasValue) || _vertices.Any(vertex => vertex.MassAttribute.HasValue))
            return null;

        var band = openings[0];
        var cap = openings[1];
        var bandEdges = GetFaceEdgeIds(band);
        var capEdges = GetFaceEdgeIds(cap);
        if (bandEdges.Length == 2 && capEdges.Length == 3)
        {
            (band, cap) = (cap, band);
            (bandEdges, capEdges) = (capEdges, bandEdges);
        }
        if (bandEdges.Length != 3 || capEdges.Length != 2 ||
            GetFace(band).SurfaceLabel is not SphereFaceLabel sphere || GetFace(cap).SurfaceLabel is not SphereFaceLabel upper)
            return null;

        var junction = bandEdges.Intersect(capEdges).ToArray();
        var entries = bandEdges.Where(edge => !capEdges.Contains(edge) && !IsShellBandSeam(band, edge)).ToArray();
        if (junction.Length != 1 || entries.Length != 1 || !IsShellBandSeam(cap, capEdges.Single(edge => edge != junction[0])) ||
            ReadSphericalOpeningCrossing(band, GetFace(band), entries[0], wall) is not { CapSide: > 0 } crossing ||
            crossing.FarRim != junction[0] || Across(band, junction[0]) != cap ||
            ReadSeamCylinder(GetFace(crossing.Wall)) is not { } cylinder ||
            ReadPeriodicBand(GetFace(crossing.Wall), entries[0]) is not { } stockBand)
            return null;

        var radius = sphere.Radius;
        var center = sphere.Frame.Origin;
        var axis = cylinder.Frame.ZAxis;
        var fit = Math.Min(tolerance, Tolerance) / 16;
        if (!(crossing.Roundoff < fit) || Math.Abs(cylinder.Radius - radius) > fit ||
            crossing.Circle.Center.OffsetFrom(center).Length > fit || upper.Frame.Origin.OffsetFrom(center).Length > fit ||
            Math.Abs(upper.Radius - radius) > fit || !SameAxis(sphere.Frame.ZAxis) || !SameAxis(upper.Frame.ZAxis) ||
            ReadCircle(junction[0]) is not { } latitude)
            return null;

        var level = latitude.Center.OffsetFrom(center).Dot(axis);
        var fraction = level / radius;
        // The continued inset meets the sphere beyond the band adjacent to the cylinder.
        // The absent strip is bridged at the original equator.
        if (!(level > fit && crossing.AxialTravel - level > fit && radius - crossing.AxialTravel > fit) ||
            latitude.Center.OffsetFrom(center.Along(axis, level)).Length > fit ||
            Math.Abs(latitude.Radius - radius * Math.Sqrt((1 - fraction) * (1 + fraction))) > fit ||
            HoldsOpeningWallCrossing(band, entries[0], crossing.Reach, cancellationToken))
            return null;

        var splitAngle = Math.Asin(fraction) * (180 / Math.PI);
        if (!MatchesPatch(GetFace(band), sphere, 0, splitAngle) || !MatchesPatch(GetFace(cap), upper, splitAngle, 90))
            return null;

        var bottomEdge = stockBand.FarRim.Edge;
        if (Across(crossing.Wall, bottomEdge) is not { } bottom || bottom == band || bottom == cap ||
            ReadCircle(bottomEdge) is not { } rim || Math.Abs(radius - rim.Radius) > fit ||
            GetFace(bottom) is not { Loops.Length: 1 } sole || GetLoop(sole.Loops[0]).TrimCount != 1 ||
            ReadAxialCapPlane(sole, tolerance, allowCapRoundoff: true) is not { } plane ||
            !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal) ||
            normal.Cross(axis).Length > 1e-12 || Math.Abs(rim.Center.OffsetFrom(plane.Origin).Dot(normal)) > fit)
            return null;

        var height = center.OffsetFrom(rim.Center).Dot(axis);
        var profile = stockBand.Surface;
        var contactRow = stockBand.ContactRow;
        if (!(height > fit) || rim.Center.OffsetFrom(center.Along(axis, -height)).Length > fit)
            return null;
        for (var i = 0; i < profile.ControlPoints.Length; i += 2)
        {
            if (!profile.Weights.IsEmpty && profile.Weights[i] != profile.Weights[i + 1] ||
                profile.ControlPoints[i + contactRow].Along(axis, -height).OffsetFrom(profile.ControlPoints[i + 1 - contactRow]).Length > fit)
                return null;
        }

        var entry = GetEdge(entries[0]);
        var seam = entry.Curve.Evaluate(entry.Interval.Min).OffsetFrom(center);
        if (!Frame3d.TryCreateFromStep(rim.Center, axis, seam, out var frame))
            return null;
        if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new ArgumentException("Shelling requires a valid outward solid.");
        if (!(height - wall > tolerance))
            throw new InvalidOperationException("The inward wall consumes the room below the spherical opening.");
        var stock = BrepPrimitives.CreateCylinder(Frame3d.Identity, radius, height).WithTolerance(tolerance);
        var stockHistory = lineage is null ? null : new ShellLineage(outerOffset: false);
        var shell = stock.ShellCore(-wall, [new(2)], tolerance, cancellationToken, stockHistory);
        if (stockHistory is not null)
            lineage!.ReadSplitSphericalOpening(stock, shell, stockHistory, (crossing.Wall, bottom), (entries[0], bottomEdge, stockBand.Seam));
        var originalWall = GetFace(crossing.Wall);
        for (var i = 0; i < shell._faces.Length; i++)
        {
            var face = shell._faces[i];
            if (face.Loops.Length != 1)
                continue;
            var original = ReadAxialCapPlane(face, tolerance, allowCapRoundoff: false) is null ? originalWall : sole;
            shell._faces[i] = face.WithMassAttribute(original.MassAttribute).WithTolerance(original.Tolerance);
        }
        return shell.Transform(Transform3d.FromFrame(frame), preserveTolerances: true);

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

        bool SameAxis(Vector3d direction) => direction.Dot(axis) > 0 && direction.Cross(axis).Length <= 1e-12;

        bool MatchesPatch(BrepFace face, SphereFaceLabel label, double lower, double upperAngle)
        {
            if (TryReadOffsetSplineSides(face) is not { } sides)
                return false;
            var actual = face.NurbsForm;
            var expected = SurfaceOfRevolution3d.CreateSphere(label.Frame, label.Radius)
                .WithStepDomain(new(0, lower, 360, upperAngle)).ToBSplineSurface().Reparameterize(actual.ActiveSurfaceBounds);
            if (actual.DegreeU != expected.DegreeU || actual.DegreeV != expected.DegreeV ||
                !actual.KnotsU.SequenceEqual(expected.KnotsU) || !actual.KnotsV.SequenceEqual(expected.KnotsV) ||
                actual.Weights.Length != expected.Weights.Length)
                return false;

            var controlGap = 0d;
            var weightGap = 0d;
            var reach = 0d;
            for (var i = 0; i < actual.ControlPoints.Length; i++)
            {
                controlGap = Math.Max(controlGap, actual.ControlPoints[i].OffsetFrom(expected.ControlPoints[i]).Length);
                weightGap = Math.Max(weightGap, Math.Abs(actual.Weights[i] / expected.Weights[i] - 1));
                reach = Math.Max(reach, expected.ControlPoints[i].OffsetFrom(label.Frame.Origin).Length);
            }
            // Control differences bound the positional term. Relative weight differences
            // perturb the normalized positive coefficients by at most 2 * weightGap / (1 - weightGap).
            if (!(weightGap < 1 && controlGap + 2 * reach * weightGap / (1 - weightGap) <= fit))
                return false;

            foreach (var side in sides)
            {
                var section = side.FixedU ? actual.CreateIsoCurveAtU(side.Start.X) : actual.CreateIsoCurveAtV(side.Start.Y);
                if (side.Trim.Edge is { } edgeId)
                {
                    var edge = GetEdge(edgeId);
                    var increasing = side.FixedU ? side.Start.Y < side.End.Y : side.Start.X < side.End.X;
                    if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spatial ||
                        !(increasing ? section : section.Reverse()).FitsAlignedCurve(spatial, fit))
                        return false;
                }
                else if (upperAngle != 90 || side.Trim.SingularVertex is not { } pole ||
                    GetVertex(pole).Point.OffsetFrom(label.Frame.Origin.Along(axis, label.Radius)).Length > fit)
                    return false;
            }
            return true;
        }
    }
}
