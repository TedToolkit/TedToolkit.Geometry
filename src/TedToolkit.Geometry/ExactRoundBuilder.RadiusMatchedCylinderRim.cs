// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the on-axis revolved fillet section in blend/fillet_solver/p2.rs (WR-422 and WR-592).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundRadiusMatchedCylinderRim(Brep body, BrepEdgeId selected, double radius, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (body is not { Faces.Length: 3, Loops.Length: 3, Edges.Length: 3, Vertices.Length: 2, Shells.Length: 2 } ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var reach = Math.Min(tolerance / 8, 1e-9);
            if (!TryReadConsumedCylinder(body, selected, reach, out var wall, out var lower, out var upper) ||
                radius != wall.Label.Radius || !(radius > 32 * reach))
                return false;

            var atUpperEnd = upper.Rim == selected;
            var cap = atUpperEnd ? upper : lower;
            var frame = wall.Label.Frame;
            var outward = atUpperEnd ? frame.ZAxis : frame.ZAxis.Scale(-1);
            if (cap.Face.MassAttribute is not null || cap.Trim.IsReversed == atUpperEnd ||
                !HasOutwardSphericalEndCap(body, cap, outward) ||
                !IsRadiusMatchedCapAt(lower.Face, frame, wall.Domain.V.Min, reach) ||
                !IsRadiusMatchedCapAt(upper.Face, frame, wall.Domain.V.Max, reach) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                body.GetCertifiedVolumeSign() != BrepVolumeSign.Positive)
                return false;

            var poleStation = atUpperEnd ? wall.Domain.V.Max : wall.Domain.V.Min;
            var inwardRadius = atUpperEnd ? -radius : radius;
            var equatorStation = ((RoundedInterval)poleStation).TightAdd(inwardRadius);
            if (!(equatorStation.TightSubtract(wall.Domain.V.Min).Low > 32 * reach) ||
                !(((RoundedInterval)wall.Domain.V.Max).TightSubtract(equatorStation).Low > 32 * reach))
                return false;
            var equator = poleStation + inwardRadius;
            var centerFrame = frame.Translate(frame.ZAxis.Scale(equator));
            var pole = frame.Origin.Along(frame.ZAxis, poleStation);
            var rail = wall.Face.Surface.CreateIsoCurveAtV(equator);
            if (rail.Weights.Length != rail.ControlPoints.Length ||
                !body.GetEdge(selected).Interval.HasSameBounds(rail.DomainStart, rail.DomainEnd) ||
                !HomogeneousBSplineCurve.MatchesConic(rail, centerFrame, radius, radius))
                return false;

            // Revolve a rational quarter meridian on the held azimuth clock. Its equator
            // uses the wall's actual isocurve, and the opposite row collapses to one point.
            var controls = new Point3d[3 * rail.ControlPoints.Length];
            var weights = new double[controls.Length];
            // V increases upwards at both ends, so the lower pole precedes its equator
            // while U and the equator's original spatial clock keep their direction.
            var equatorRow = atUpperEnd ? 0 : 2;
            var poleRow = 2 - equatorRow;
            for (var i = 0; i < rail.ControlPoints.Length; i++)
            {
                controls[3 * i + equatorRow] = rail.ControlPoints[i];
                controls[3 * i + 1] = rail.ControlPoints[i].Along(outward, radius);
                controls[3 * i + poleRow] = pole;
                weights[3 * i] = weights[3 * i + 2] = rail.Weights[i];
                weights[3 * i + 1] = rail.Weights[i] * Math.Sqrt(.5);
            }
            var dome = new BSplineSurface(rail.Degree, 2, controls, rail.Knots, [0, 0, 0, 1, 1, 1], weights);
            if (!dome.LiesOnAnalyticSupport(new SphereSurface3d(centerFrame, radius)))
                return false;

            var seam = body.GetEdge(wall.Seam);
            var rising = seam.StartVertex == lower.Vertex;
            var fraction = (equator - wall.Domain.V.Min) / wall.Domain.V.Length;
            var cut = seam.Interval.Evaluate(rising ? fraction : 1 - fraction);
            if (!(cut > seam.Interval.Min && cut < seam.Interval.Max) ||
                !ConsumedWallPointsAgree(seam.Curve.Evaluate(cut), rail.ControlPoints[0], reach))
                return false;
            var keepBeforeCut = atUpperEnd == rising;
            var seamClock = keepBeforeCut ? new ParameterInterval(seam.Interval.Min, cut) : new(cut, seam.Interval.Max);
            var keptWallV = atUpperEnd ? new ParameterInterval(wall.Domain.V.Min, equator) : new(equator, wall.Domain.V.Max);
            if (BrepCurveGeometry.ReadExactAffineSpline(seam.Curve, seamClock) is not { Degree: 1, ControlPoints.Length: 2 } retainedSeam)
                return false;
            retainedSeam = retainedSeam.Reparameterize(seamClock);
            if (seam.IsNativeBareLine is true)
            {
                if (seam.NativeLineBasis is not { } basis || seamClock == new ParameterInterval(0, 1))
                    return false;
                var direction = basis.End.OffsetFrom(basis.Start);
                var start = BasisAt(seamClock.Min);
                var end = BasisAt(seamClock.Max);
                if (!start.IsFinite || !end.IsFinite || start == end)
                    return false;
                var native = new LineSegment3d(start, end).ToBSplineCurve().Reparameterize(seamClock);
                // A bare-line marker binds the two basis evaluations at the exact active bounds.
                if (!retainedSeam.TryBoundCorrespondenceGap(seamClock, native, seamClock, out var gap) || gap > reach)
                    return false;
                retainedSeam = native;

                Point3d BasisAt(double t) => new(Math.FusedMultiplyAdd(t, direction.X, basis.Start.X),
                    Math.FusedMultiplyAdd(t, direction.Y, basis.Start.Y), Math.FusedMultiplyAdd(t, direction.Z, basis.Start.Z));
            }

            BrepVertexId poleId = new(body.Vertices.Length);
            BrepEdgeId meridianId = new(body.Edges.Length);
            BrepVertex[] vertices = [.. body.Vertices, new BrepVertex(pole) { Tolerance = body.Tolerance }];
            vertices[cap.Vertex.Index] = vertices[cap.Vertex.Index] with { Point = rail.ControlPoints[0] };
            var meridian = dome.CreateIsoCurveAtU(wall.Domain.U.Min);
            var meridianClock = new ParameterInterval(meridian.DomainStart, meridian.DomainEnd);
            BrepEdge[] edges = [.. body.Edges, new BrepEdge(meridian, meridianClock,
                atUpperEnd ? cap.Vertex : poleId, atUpperEnd ? poleId : cap.Vertex) { Tolerance = body.Tolerance }];
            edges[wall.Seam.Index] = (seam with { Curve = retainedSeam, Interval = seamClock })
                .WithNativeCarrier(seam.IsNativeBareLine, seam.NativeLineBasis);
            edges[selected.Index] = edges[selected.Index] with { Curve = rail, CurveLabel = new Circle3d(centerFrame, radius) };

            var loops = body.Loops.ToArray();
            var oldWall = body.GetLoop(wall.Loop);
            var wallTrims = new BrepTrim[oldWall.TrimCount];
            for (var i = 0; i < wallTrims.Length; i++)
            {
                var trim = oldWall.GetTrim(i);
                if (trim.Edge == selected)
                    trim = trim with { ParameterCurve = BrepPrimitives.RingIsoTrim(new(wall.Domain.U.Min, equator, 0),
                        new(wall.Domain.U.Max, equator, 0), edges[selected.Index].Interval) };
                else if (trim.Edge == wall.Seam)
                {
                    var first = trim.ParameterCurve.Evaluate(seam.Interval.Min);
                    var last = trim.ParameterCurve.Evaluate(seam.Interval.Max, SplineKnotSide.Left);
                    trim = trim with { ParameterCurve = BrepPrimitives.RingIsoTrim(
                        new(first.X, rising ? keptWallV.Min : keptWallV.Max, 0),
                        new(last.X, rising ? keptWallV.Max : keptWallV.Min, 0), seamClock) };
                }
                wallTrims[i] = trim;
            }
            loops[wall.Loop.Index] = new(wallTrims);
            Point3d lowLeft = new(wall.Domain.U.Min, 0, 0), lowRight = new(wall.Domain.U.Max, 0, 0);
            Point3d highLeft = new(wall.Domain.U.Min, 1, 0), highRight = new(wall.Domain.U.Max, 1, 0);
            var leftGuide = BrepPrimitives.RingIsoTrim(lowLeft, highLeft, meridianClock);
            var rightGuide = BrepPrimitives.RingIsoTrim(lowRight, highRight, meridianClock);
            var equatorClock = edges[selected.Index].Interval;
            // Begin at the equator in each case to preserve the selected rim's radial slot.
            BrepTrim[] domeTrims = atUpperEnd
                ?
                [
                    new(selected, null, false, BrepPrimitives.RingIsoTrim(lowLeft, lowRight, equatorClock)),
                    new(meridianId, null, false, rightGuide),
                    new(null, poleId, true, BrepPrimitives.RingIsoTrim(highLeft, highRight, wall.Domain.U)),
                    new(meridianId, null, true, leftGuide),
                ]
                :
                [
                    new(selected, null, true, BrepPrimitives.RingIsoTrim(highLeft, highRight, equatorClock)),
                    new(meridianId, null, true, leftGuide),
                    new(null, poleId, false, BrepPrimitives.RingIsoTrim(lowLeft, lowRight, wall.Domain.U)),
                    new(meridianId, null, false, rightGuide),
                ];
            loops[cap.Loop.Index] = new(domeTrims);

            var faces = body.Faces.ToArray();
            faces[wall.Id.Index] = new BrepFace(wall.Face.NurbsForm, [wall.Loop], wall.Face.FirstSideIsReversed,
                modeledDomain: new Bounds2d(wall.Domain.U, keptWallV), surfaceLabel: wall.Label)
                .WithTolerance(wall.Face.Tolerance);
            faces[cap.Id.Index] = new BrepFace(dome, [cap.Loop], cap.Face.FirstSideIsReversed,
                modeledDomain: dome.ActiveSurfaceBounds, surfaceLabel: new SphereFaceLabel(centerFrame, radius))
                .WithTolerance(cap.Face.Tolerance);

            // Original occurrences keep their slots and senses, including both uses of the old seam.
            var radials = new BrepEdgeUseReference[]?[edges.Length];
            for (var i = 0; i < body.Edges.Length; i++)
                radials[i] = body.GetRadialEdgeUses(new(i)).ToArray();
            var made = new Brep(vertices, edges, loops, faces, body.Shells.ToArray(), body.Regions.ToArray(),
                radials, tolerance: body.Tolerance);
            if (!made.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            var liftRoom = Math.Min(tolerance, body.Tolerance / 8);
            for (var i = 0; i < edges.Length; i++)
                if (!made.TryBoundEdgeTrimGap(new(i), liftRoom, out _, cancellationToken))
                    return false;
            rounded = made;
            roundFace = cap.Id;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool HasOutwardSphericalEndCap(Brep body, ConsumedWallCap cap, Vector3d outward)
    {
        foreach (var shell in body.Shells)
        {
            if (body.GetRegion(shell.Region) is not { IsExterior: false, IsVoid: false })
                continue;
            foreach (var use in shell.Faces)
                if (use.Face == cap.Id)
                    // A material shell use points inward. The new hemisphere has an outward natural normal.
                    return use.IsReversed && body.TryGetFaceNormalAtUv(use with { IsReversed = false },
                        cap.Face.Surface.ActiveSurfaceBounds.Midpoint, out var normal) &&
                        normal.Direction.Dot(outward) > 0;
        }
        return false;
    }

    private static bool IsRadiusMatchedCapAt(BrepFace cap, Frame3d frame, double station, double reach)
    {
        var form = cap.NurbsForm;
        var debit = cap.Plane is { } plane ? Brep.BoundEdgeTrimPlaneForm(plane, form) : 0;
        var room = ((RoundedInterval)reach).TightSubtract(debit).Low;
        if (!(room > 0))
            return false;
        var axis = new RoundedVector3d(frame.ZAxis);
        var origin = new RoundedVector3d(frame.Origin);
        foreach (var control in form.ControlPoints)
            if (!((new RoundedVector3d(control) - origin).Dot(axis).TightSubtract(station).Magnitude <= room))
                return false;
        return true;
    }
}
