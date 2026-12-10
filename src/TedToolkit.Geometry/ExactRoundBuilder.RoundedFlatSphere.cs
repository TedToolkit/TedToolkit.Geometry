// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spherical flat and its two followed round faces in SolidCore #22811.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryReadRoundedFlatSphere(Brep body, BrepFaceId cap, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out SphereFaceLabel? sphere, out double round, out BrepVertex pole)
    {
        sphere = null;
        round = 0;
        pole = default;
        if ((body.Faces.Length, body.Loops.Length, body.Edges.Length, body.Vertices.Length, body.Shells.Length) != (4, 4, 7, 5, 2) ||
            body.GetFace(cap).SurfaceLabel is not null)
            return false;
        var bands = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => body.GetFace(id).SurfaceLabel is TorusFaceLabel).ToArray();
        if (bands is not [var first, var second] || body.GetFace(first).SurfaceLabel is not TorusFaceLabel a ||
            body.GetFace(second).SurfaceLabel is not TorusFaceLabel b || a != b ||
            !HasBoundedHemisphereChainGeometry(body, first, second) ||
            body.Faces.ToArray().Any(face => face.NativeScrewProvenance is not null))
            return false;
        foreach (var edge in body.Edges)
        {
            if (edge.RayTraversalIsReversed || edge.IsNativeBareLine is not null || edge.CurveLabel is not (null or Circle3d))
                return false;
            if (edge.CurveLabel is Circle3d circle && !MatchesRoundedFlatCircle(edge, circle))
                return false;
        }

        cancellationToken.ThrowIfCancellationRequested();
        if (!TryReadHemisphereChain(body, first, second, tolerance, out var section, requireEquatorialCap: false) ||
            section.Cap != cap || body.GetFace(section.Dome).SurfaceLabel is not SphereFaceLabel label ||
            label.Frame.CheckAxes() != FrameAxisIssues.None || !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return false;

        // Chain recognition fits the unoriented supports. Confirm the original spherical frame and
        // both authored round radii before reusing them in the displacement.
        var reach = tolerance / 8;
        var axis = label.Frame.ZAxis;
        var height = -section.Level;
        var centerHeight = height - a.MinorRadius;
        var offsetRadius = label.Radius - a.MinorRadius;
        var spineRadius = CircularLineIntersection.HalfChordLength(offsetRadius, centerHeight);
        if (!(a.MinorRadius > tolerance && offsetRadius > tolerance && spineRadius > tolerance) ||
            Math.Abs(label.Radius - section.Radius) > reach || section.Frame.Origin.OffsetFrom(label.Frame.Origin).Length > reach ||
            section.Frame.ZAxis.Dot(axis) >= 0 || section.Frame.ZAxis.Cross(axis).Length * label.Radius > reach ||
            section.Frame.XAxis.Dot(label.Frame.XAxis) <= 0 || section.Frame.XAxis.Cross(label.Frame.XAxis).Length * label.Radius > reach ||
            Math.Abs(a.MajorRadius - spineRadius) > reach || Math.Abs(section.CapCircle.Radius - spineRadius) > reach ||
            a.Frame.Origin.OffsetFrom(label.Frame.Origin.Along(axis, centerHeight)).Length > reach ||
            a.Frame.ZAxis.Cross(axis).Length * label.Radius > reach)
            return false;

        sphere = label;
        round = a.MinorRadius;
        pole = body.GetVertex(section.Pole);
        return true;
    }

    internal static bool MatchesRoundedFlatCircle(BrepEdge edge, Circle3d label) =>
        BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is { } curve &&
        HomogeneousBSplineCurve.MatchesConic(curve, label.Frame, label.Radius, label.Radius);

    internal static bool TryBuildRoundedFlatSphere(SphereFaceLabel sphere, double height, double round, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var frame = sphere.Frame;
        var axis = frame.ZAxis;
        var diskCenter = frame.Origin.Along(axis, height);
        var plane = new PlanarSurface3d(diskCenter, frame.XAxis, frame.YAxis);
        var footprint = CircularLineIntersection.HalfChordLength(sphere.Radius, height);
        if (!(footprint > tolerance) || !TryCreateCircularRound(new(new SphereSurface3d(frame, sphere.Radius), -round),
                new(plane, -round), diskCenter.Along(frame.XAxis, footprint), Math.Tau, out var ring, tolerance))
            return false;
        var contact = ring.FirstRail.Circle.Center.OffsetFrom(frame.Origin).Dot(axis);
        if (!(Math.Abs(contact) < sphere.Radius - tolerance && contact < height - tolerance))
            return false;

        // Start with the exact spherical contact latitude. Its meridian already ends at the new
        // contact, so the closed round can use the same assembly as the split-rim insertion.
        var sharp = BrepPrimitives.CreateSphericalLowerCapCell(frame, sphere.Radius, contact, tolerance);
        BrepFaceId dome = new(0), cap = new(1);
        var rim = sharp.GetFaceEdgeIds(cap).Single();
        var seamId = sharp.GetFaceEdgeIds(dome).Single(id => id != rim);
        var seam = sharp.GetEdge(seamId);
        var edge = sharp.GetEdge(rim);
        var vertex = new BrepVertexId(sharp.Vertices.Length);
        var middle = edge.Interval.Midpoint;
        var (split, pieces) = sharp.ApplyBoundarySplits([.. sharp.Vertices, new(edge.Curve.Evaluate(middle))],
            new() { [rim] = [(middle, vertex)] }, cancellationToken, preserveMatchedTrimParameters: true);
        var faces = split.Faces.ToArray();
        var loops = split.Loops.ToArray();
        var oldCap = faces[cap.Index];
        faces[cap.Index] = new BrepFace(plane, oldCap.Surface.ActiveSurfaceBounds, oldCap.Loops.ToArray(), oldCap.FirstSideIsReversed);
        var oldDome = faces[dome.Index];
        faces[dome.Index] = new BrepFace(oldDome.NurbsForm, oldDome.Loops.ToArray(), oldDome.FirstSideIsReversed,
            modeledDomain: oldDome.Surface.ActiveSurfaceBounds, surfaceLabel: sphere);
        if (!NormalizeTrimClocks(dome, rational: false) || !NormalizeTrimClocks(cap, rational: true))
            return false;
        var guides = pieces[rim];
        var edges = split.Edges.ToArray();
        foreach (var id in guides)
            edges[id.Index] = edges[id.Index] with { Tolerance = tolerance };
        if (seam.StartVertex is not { } pole || seam.EndVertex is not { } at ||
            edge.CurveLabel is not Circle3d contactCircle)
            return false;
        var firstId = edges[guides[0].Index].StartVertex == at ? guides[0] : guides[1];
        var secondId = firstId == guides[0] ? guides[1] : guides[0];
        var bounds = oldDome.Surface.ActiveSurfaceBounds;
        var ringBounds = ring.Surface.ActiveSurfaceBounds;
        var firstPart = Extract(firstId, ringBounds.U.Min, ringBounds.U.Midpoint);
        var lastPart = Extract(secondId, ringBounds.U.Midpoint, ringBounds.U.Max);

        // Independent sphere and torus nets can round the common meridian endpoint differently.
        // Cover just that measured junction without changing either rational carrier.
        var ringAnchor = firstPart.CreateIsoCurveAtU(firstPart.ActiveSurfaceBounds.U.Min).ControlPoints[0];
        var meridianEnd = seam.Curve.Evaluate(seam.Interval.Max, SplineKnotSide.Left);
        var worldScale = Math.Max(frame.Origin.OffsetFrom(default).MaximumMagnitude, sphere.Radius);
        var roundoff = Math.Min(tolerance / 8, CertifiedGeometry.Gamma(256) * worldScale);
        if (!CurveGapQueries.TryBoundPointDistance(ringAnchor, meridianEnd, out var gap) || !(gap <= roundoff))
            return false;
        var vertices = split.Vertices.ToArray();
        if (gap > 0)
            vertices[at.Index] = vertices[at.Index] with { Tolerance = Math.Max(vertices[at.Index].Tolerance, Math.BitIncrement(2 * gap)) };
        var sphereAtContact = new Brep(vertices, edges, loops, faces, split.Shells.ToArray(), split.Regions.ToArray(), tolerance: tolerance);
        if (edges[firstId.Index].EndVertex is not { } opposite ||
            sphereAtContact.GetRadialEdgeUses(seamId) is not [var sa, var sb] ||
            loops[oldDome.Loops[0].Index].GetTrim(sa.TrimIndex).ParameterCurve is not BSplineCurve2d seamA ||
            loops[oldDome.Loops[0].Index].GetTrim(sb.TrimIndex).ParameterCurve is not BSplineCurve2d seamB ||
            !ReadGuide(firstId, contactCircle, out var first) || !ReadGuide(secondId, contactCircle, out var second))
            return false;
        return TryAssembleFlatSphereRim(sphereAtContact, dome, cap, bounds, bounds.V.Max, pole, at, opposite, seamId, seam,
            sa.TrimIndex, sb.TrimIndex, seamA, seamB, first, second, firstPart, lastPart, ring, diskCenter, tolerance,
            cancellationToken, out rounded, junctionRoundoff: roundoff);

        BSplineSurface Extract(BrepEdgeId id, double min, double max) => ring.Surface
            .Extract(new Bounds2d(new ParameterInterval(min, max), ringBounds.V))
            .Reparameterize(new Bounds2d(edges[id.Index].Interval, ringBounds.V));

        bool ReadGuide(BrepEdgeId id, Circle3d circle, [NotNullWhen(true)] out FlatSphereGuide? guide)
        {
            guide = null;
            if (sphereAtContact.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face)
                return false;
            if (a.Face == cap)
                (a, b) = (b, a);
            if (a.Face != dome || b.Face != cap ||
                loops[oldDome.Loops[0].Index].GetTrim(a.TrimIndex).ParameterCurve is not BSplineCurve2d latitude ||
                loops[oldCap.Loops[0].Index].GetTrim(b.TrimIndex).ParameterCurve is not HomogeneousBSplineCurve2d disk)
                return false;
            guide = new(id, a.TrimIndex, b.TrimIndex, latitude, disk, circle);
            return true;
        }

        bool NormalizeTrimClocks(BrepFaceId id, bool rational)
        {
            var loopId = faces[id.Index].Loops[0];
            var loop = loops[loopId.Index];
            var trims = new BrepTrim[loop.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = loop.GetTrim(i);
                trims[i] = trim;
                if (trim.Edge is not { } edgeId)
                    continue;
                var clock = split.GetEdge(edgeId).Interval;
                if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, clock) is not { } guide ||
                    guide.DomainStart != clock.Min || guide.DomainEnd != clock.Max)
                    return false;
                if (!rational)
                {
                    if (!guide.Weights.IsEmpty)
                        return false;
                    trims[i] = trim with { ParameterCurve = BSplineCurve2d.FromPolynomialFit(guide) };
                    continue;
                }
                var controls = new HomogeneousPoint2d[guide.ControlPoints.Length];
                for (var j = 0; j < controls.Length; j++)
                {
                    var point = guide.ControlPoints[j];
                    var weight = guide.Weights.IsEmpty ? 1 : guide.Weights[j];
                    controls[j] = new(new(point.X * weight, point.Y * weight), weight);
                }
                trims[i] = trim with { ParameterCurve = new HomogeneousBSplineCurve2d(guide.Degree, controls, guide.Knots) };
            }
            loops[loopId.Index] = new BrepLoop(trims);
            return true;
        }
    }
}
