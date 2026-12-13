// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exterior disk consumed by a circular chamfer in SolidCore #17198.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryChamferCylinderCapToApex(Brep body, BrepChamferPreparation prepared, double tolerance,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId chamferFace)
    {
        result = null;
        chamferFace = default;
        return ReadCylinderCapChamferStock(body, prepared, tolerance, toApex: true) is { } stock &&
            BuildCylinderApexChamfer(body, stock.Wall, stock.Lower, stock.Upper, stock.Station, stock.Reach, out result, out chamferFace);
    }

    private static CylinderCapChamferStock? ReadCylinderCapChamferStock(Brep body, BrepChamferPreparation prepared,
        double tolerance, bool toApex)
    {
        if (prepared.Definition is not SetbackChamfer { FirstDistance: var size, SecondDistance: var second } ||
            size != second || size != prepared.FirstNormalOffset || size != prepared.SecondNormalOffset ||
            ReadExactUpperCylinderRimStock(body, prepared.Edge, size, tolerance, toApex, splineCapsOnly: false) is not { } stock)
            return null;
        var wall = stock.Wall.Id;
        var upper = stock.Upper.Id;
        return prepared.FirstSupport == upper && prepared.SecondSupport == wall ||
            prepared.FirstSupport == wall && prepared.SecondSupport == upper ? stock : null;
    }

    private static CylinderCapChamferStock? ReadExactUpperCylinderRimStock(Brep body, BrepEdgeId selected,
        double size, double tolerance, bool toApex, bool splineCapsOnly)
    {
        if (!(size > 32 * tolerance) || body is not { Faces.Length: 3, Loops.Length: 3, Edges.Length: 3,
                Vertices.Length: 2, Shells.Length: 2 } || body.GetMaterialCensus() != (1, 0))
            return null;

        var reach = Math.Min(tolerance / 8, 1e-9);
        if (splineCapsOnly && body.Faces.ToArray().Any(face => face.Plane is not null) ||
            !TryReadConsumedCylinder(body, selected, reach, out var wall, out var lower, out var upper,
                allowDiscCapClockRoundoff: true, boundAffineCapRoundoff: true) ||
            upper.Rim != selected || (toApex ? wall.Label.Radius != size : !(wall.Label.Radius > size)) ||
            upper.Face.MassAttribute is not null || upper.Face.NativeScrewProvenance is not null ||
            wall.Face.NativeScrewProvenance is not null || body.GetEdge(wall.Seam).IsNativeBareLine is not null ||
            body.GetEdge(upper.Rim).IsNativeBareLine is not null || !HasExactApexChamferStations(wall, lower, upper) ||
            !body.CheckBrep(BrepValidationLevel.Full).IsValid || !body.CheckOutwardSolid().IsOutward)
            return null;

        var station = FloatingPointExpansion.AddWithResidual(wall.Domain.V.Max, -size);
        var remainingRadius = FloatingPointExpansion.AddWithResidual(wall.Label.Radius, -size);
        if (!(station.Sum > wall.Domain.V.Min + 32 * reach && station.Sum < wall.Domain.V.Max) ||
            (toApex ? station.Residual != 0 : !(remainingRadius.Sum > 32 * reach &&
                Math.Abs(station.Residual) + Math.Abs(remainingRadius.Residual) <= reach / 16)))
            return null;

        return new(wall, lower, upper, station.Sum, remainingRadius.Sum, reach);
    }

    private static bool HasExactApexChamferStations(ConsumedCylinderWall wall, ConsumedWallCap lower, ConsumedWallCap upper)
    {
        var frame = wall.Label.Frame;
        var axis = frame.ZAxis;
        var coordinate = axis switch
        {
            { X: 1 or -1, Y: 0, Z: 0 } => 0,
            { X: 0, Y: 1 or -1, Z: 0 } => 1,
            { X: 0, Y: 0, Z: 1 or -1 } => 2,
            _ => -1,
        };
        return coordinate >= 0 && AtStation(lower.Face, wall.Domain.V.Min) && AtStation(upper.Face, wall.Domain.V.Max);

        bool AtStation(BrepFace cap, double station)
        {
            if (!TryReadConsumedCapOrigin(cap, axis, out var origin))
                return false;
            var difference = FloatingPointExpansion.AddWithResidual(AxialCoordinate(origin), -AxialCoordinate(frame.Origin));
            return difference.Residual == 0 && difference.Sum * (axis.X + axis.Y + axis.Z) == station;
        }

        double AxialCoordinate(Point3d point) => coordinate == 0 ? point.X : coordinate == 1 ? point.Y : point.Z;
    }

    private static bool BuildCylinderApexChamfer(Brep body, ConsumedCylinderWall wall, ConsumedWallCap lower,
        ConsumedWallCap upper, double station, double reach, [NotNullWhen(true)] out Brep? result, out BrepFaceId chamferFace)
    {
        result = null;
        chamferFace = default;
        var v = wall.Domain.V;
        if (!TryClipChamferCylinder(body, wall, lower, upper, station, reach, out var cylinder, out var rail, out var seam,
                out var wallTrims))
            return false;
        var frame = wall.Label.Frame;
        var tip = frame.Origin.Along(frame.ZAxis, v.Max);

        var controls = new Point3d[2 * rail.ControlPoints.Length];
        var weights = new double[controls.Length];
        for (var i = 0; i < rail.ControlPoints.Length; i++)
        {
            controls[2 * i] = rail.ControlPoints[i];
            controls[2 * i + 1] = tip;
            weights[2 * i] = weights[2 * i + 1] = rail.Weights[i];
        }
        var cone = new BSplineSurface(rail.Degree, 1, controls, rail.Knots, [station, station, v.Max, v.Max], weights);
        var coneFrame = frame.Translate(frame.ZAxis.Scale(station));
        var coneLabel = new ConeFaceLabel(coneFrame, wall.Label.Radius, -Math.PI / 4);
        if (!cone.LiesOnAnalyticSupport(new ConeSurface3d(coneFrame, wall.Label.Radius, coneLabel.HalfAngleRadians)))
            return false;

        return TryAssembleSingularCylinderRim(body, wall, upper, cylinder, rail, seam, wallTrims, cone, coneLabel,
            new Circle3d(coneFrame, wall.Label.Radius), tip, reach, wallVertexZone: 0, out result, out chamferFace);
    }

    private static bool TryAssembleSingularCylinderRim(Brep body, ConsumedCylinderWall wall, ConsumedWallCap upper,
        BrepFace cylinder, BSplineCurve rail, BrepEdge seam, BrepTrim[] wallTrims, BSplineSurface band,
        IBrepFaceLabel label, Circle3d railCircle, Point3d tip, double reach, double wallVertexZone,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId trimFace)
    {
        result = null;
        trimFace = default;
        var u = wall.Domain.U;
        var bandClock = band.ActiveSurfaceBounds.V;
        var tipId = new BrepVertexId(body.Vertices.Length);
        var bandSeamId = new BrepEdgeId(body.Edges.Length);
        var bandSeam = new BrepEdge(band.CreateIsoCurveAtU(u.Min), bandClock, upper.Vertex, tipId);
        if (!HasSameConsumedWallRim(rail, band.CreateIsoCurveAtV(bandClock.Min), reach) ||
            !CheckApexChamferSeam(band, u.Max, bandSeam, false, reach))
            return false;

        var vertices = new BrepVertex[body.Vertices.Length + 1];
        body.Vertices.CopyTo(vertices);
        vertices[upper.Vertex.Index] = new(rail.ControlPoints[0]) { Tolerance = wallVertexZone };
        vertices[tipId.Index] = new(tip);
        var edges = new BrepEdge[body.Edges.Length + 1];
        body.Edges.CopyTo(edges);
        var oldRim = edges[upper.Rim.Index];
        edges[upper.Rim.Index] = oldRim with { Curve = rail, CurveLabel = railCircle };
        edges[wall.Seam.Index] = seam;
        edges[bandSeamId.Index] = bandSeam;

        Point3d a = new(u.Min, bandClock.Min, 0), b = new(u.Max, bandClock.Min, 0);
        Point3d c = new(u.Max, bandClock.Max, 0), d = new(u.Min, bandClock.Max, 0);
        var loops = body.Loops.ToArray();
        loops[wall.Loop.Index] = new(wallTrims);
        BrepTrim[] bandTrims =
        [
            new(upper.Rim, null, false, BrepPrimitives.RingIsoTrim(a, b, oldRim.Interval)),
            new(bandSeamId, null, false, BrepPrimitives.RingIsoTrim(b, c, bandClock)),
            new(null, tipId, false, new LineSegment3d(c, d)),
            new(bandSeamId, null, true, BrepPrimitives.RingIsoTrim(a, d, bandClock)),
        ];
        loops[upper.Loop.Index] = new(bandTrims);
        var faces = body.Faces.ToArray();
        faces[wall.Id.Index] = cylinder;
        faces[upper.Id.Index] = new BrepFace(band, [upper.Loop], wall.Face.FirstSideIsReversed,
            modeledDomain: band.ActiveSurfaceBounds, surfaceLabel: label);
        // The replacement uses the same increasing-U, increasing-height orientation as the wall.
        var shells = Array.ConvertAll(body.Shells.ToArray(), shell =>
        {
            var uses = shell.Faces.ToArray();
            var wallSide = uses.Single(use => use.Face == wall.Id);
            uses[Array.FindIndex(uses, use => use.Face == upper.Id)] = new(upper.Id, wallSide.IsReversed);
            return new BrepShell(shell.Region, uses);
        });
        var rebuilt = new Brep(vertices, edges, loops, faces, shells, body.Regions.ToArray(), tolerance: body.Tolerance);
        if (!rebuilt.IsManifoldSolid || rebuilt.GetMaterialCensus() != (1, 0) ||
            !rebuilt.CheckBrep(BrepValidationLevel.Full).IsValid || !rebuilt.CheckOutwardSolid().IsOutward)
            return false;

        result = rebuilt;
        trimFace = upper.Id;
        return true;
    }

    private static bool TryClipChamferCylinder(Brep body, ConsumedCylinderWall wall, ConsumedWallCap lower, ConsumedWallCap upper,
        double station, double reach, out BrepFace cylinder, [NotNullWhen(true)] out BSplineCurve? rail,
        out BrepEdge seam, [NotNullWhen(true)] out BrepTrim[]? wallTrims)
    {
        rail = null;
        seam = default;
        wallTrims = null;
        var u = wall.Domain.U;
        var v = wall.Domain.V;
        var interval = new Bounds2d(u.Min, v.Min, u.Max, station);
        cylinder = new BrepFace(wall.Face.NurbsForm, [wall.Loop], wall.Face.FirstSideIsReversed,
            modeledDomain: interval, surfaceLabel: wall.Label).WithTolerance(wall.Face.Tolerance);
        var heldRim = body.GetEdge(lower.Rim);
        if (!HasSameConsumedWallRim(BrepCurveGeometry.ReadExactAffineSpline(heldRim.Curve, heldRim.Interval),
                cylinder.Surface.CreateIsoCurveAtV(v.Min), reach))
            return false;

        var oldSeam = body.GetEdge(wall.Seam);
        var rising = oldSeam.StartVertex == lower.Vertex;
        var fraction = (station - v.Min) / v.Length;
        var clock = oldSeam.Interval.Evaluate(rising ? fraction : 1 - fraction);
        if (!(clock > oldSeam.Interval.Min && clock < oldSeam.Interval.Max))
            return false;
        seam = oldSeam with { Interval = rising ? new(oldSeam.Interval.Min, clock) : new(clock, oldSeam.Interval.Max) };
        rail = cylinder.Surface.CreateIsoCurveAtV(station);
        if (!CheckApexChamferSeam(cylinder.Surface, u.Min, seam, !rising, reach) ||
            !CheckApexChamferSeam(cylinder.Surface, u.Max, seam, !rising, reach) ||
            !ConsumedWallPointsAgree(seam.Curve.Evaluate(clock), rail.ControlPoints[0], reach))
            return false;

        var wallLoop = body.GetLoop(wall.Loop);
        wallTrims = new BrepTrim[wallLoop.TrimCount];
        for (var i = 0; i < wallTrims.Length; i++)
        {
            var trim = wallLoop.GetTrim(i);
            var edge = trim.Edge!.Value;
            if (edge == lower.Rim)
            {
                wallTrims[i] = trim;
                continue;
            }
            var oldRange = body.GetEdge(edge).Interval;
            var start = trim.ParameterCurve.Evaluate(oldRange.Min);
            var end = trim.ParameterCurve.Evaluate(oldRange.Max, SplineKnotSide.Left);
            wallTrims[i] = trim with
            {
                ParameterCurve = BrepPrimitives.RingIsoTrim(Clip(start), Clip(end), edge == upper.Rim ? oldRange : seam.Interval),
            };
        }
        return true;

        Point3d Clip(Point3d uv) => new(uv.X, uv.Y == v.Max ? station : uv.Y, 0);
    }

    private sealed record CylinderCapChamferStock(ConsumedCylinderWall Wall, ConsumedWallCap Lower, ConsumedWallCap Upper,
        double Station, double RemainingRadius, double Reach);

    private static bool CheckApexChamferSeam(BSplineSurface face, double u, BrepEdge edge, bool reverse, double reach)
    {
        var iso = face.CreateIsoCurveAtU(u);
        if (reverse)
            iso = iso.Reverse();
        var range = edge.Interval;
        // The affine reader clips a raw line geometrically but returns a unit-clock spline.
        // Compare that extracted representation on the held edge interval without altering the edge itself.
        var actual = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, range)?.Reparameterize(range);
        var lifted = iso.Reparameterize(range);
        return actual is not null &&
            (CurveGapQueries.TryBoundAlignedSplineControls(actual, lifted, out var gap) ||
             actual.TryBoundCorrespondenceGap(range, lifted, range, out gap)) && gap <= reach;
    }

    private static bool BoundChamferApexAffineCap(BSplineSurface surface, BSplineCurve guide,
        HomogeneousBSplineCurve2d? rawGuide, BSplineCurve rim, double reach)
    {
        var points = surface.ControlPoints;
        if (guide.Weights.IsEmpty || !(Balanced(points[0].X, points[1].X, points[2].X, points[3].X) &&
              Balanced(points[0].Y, points[1].Y, points[2].Y, points[3].Y) &&
              Balanced(points[0].Z, points[1].Z, points[2].Z, points[3].Z)))
            return false;

        var domain = surface.ActiveSurfaceBounds;
        var origin = new RoundedVector3d(points[0]);
        var acrossU = new RoundedVector3d(points[2]) - origin;
        var acrossV = new RoundedVector3d(points[1]) - origin;
        var lengthU = acrossU.ScaledLength();
        var lengthV = acrossV.ScaledLength();
        var roundoff = Math.Min(reach / 16, CertifiedGeometry.Gamma(64) * Math.Max(lengthU.High, lengthV.High));
        for (var i = 0; i < guide.ControlPoints.Length; i++)
        {
            if (guide.Weights[i] <= 0 || guide.ControlPoints[i].Z != 0)
                return false;
            var guidePoint = guide.ControlPoints[i];
            var u = (Interval)guidePoint.X;
            var v = (Interval)guidePoint.Y;
            if (rawGuide is not null)
            {
                var control = rawGuide.ControlPoints[i];
                if (!(control.Weight > 0))
                    return false;
                u = ((Interval)control.Numerator.X).TightDivide(control.Weight);
                v = ((Interval)control.Numerator.Y).TightDivide(control.Weight);
            }

            u = NormalizeCap(u, domain.U);
            v = NormalizeCap(v, domain.V);
            // The exact affine lift and the spatial rim have the same positive rational basis.
            // Charge the distance to the finite chart too, including tiny authored overshoot.
            var uExcess = Math.Max(0, Math.Max(-u.Low, u.TightSubtract(1).High));
            var vExcess = Math.Max(0, Math.Max(-v.Low, v.TightSubtract(1).High));
            var debit = lengthU.TightMultiply(uExcess).TightAdd(lengthV.TightMultiply(vExcess));
            var lift = origin + acrossU * u + acrossV * v;
            if (!(debit.High <= roundoff &&
                  (lift - new RoundedVector3d(rim.ControlPoints[i])).ScaledLength().TightAdd(debit).High <= reach))
                return false;
        }
        return true;

        static bool Balanced(double a, double b, double c, double d) =>
            FloatingPointExpansion.AddWithResidual(a, d) == FloatingPointExpansion.AddWithResidual(b, c);

        static Interval NormalizeCap(Interval value, ParameterInterval range) =>
            value.TightSubtract(range.Min).TightDivide(((Interval)range.Max).TightSubtract(range.Min));
    }
}
