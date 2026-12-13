// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular and radius-matched cylinder rounds in SolidCore fillet_wr300_320.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundPrimitiveCylinderRim(Brep body, BrepEdgeId edge, double radius, double tolerance,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId roundFace)
    {
        result = null;
        roundFace = default;
        if (body.GetRadialEdgeUses(edge) is not [var first, var second])
            return false;
        var firstFace = body.GetFace(first.Face);
        var secondFace = body.GetFace(second.Face);
        var cylinderLabel = firstFace.SurfaceLabel as CylinderFaceLabel ?? secondFace.SurfaceLabel as CylinderFaceLabel;
        if (cylinderLabel is not { } label || radius > label.Radius)
            return false;
        var atAxis = radius == label.Radius;
        try
        {
            if (ReadExactUpperCylinderRimStock(body, edge, radius, tolerance, toApex: atAxis, splineCapsOnly: true) is not { } stock ||
                !TryClipChamferCylinder(body, stock.Wall, stock.Lower, stock.Upper, stock.Station, stock.Reach,
                    out var wall, out var wallRail, out var heldSeam, out var wallTrims) ||
                !TryBoundRoundEquatorVertex(stock, heldSeam, wallRail.ControlPoints[0], out var wallVertexZone))
                return false;

            var frame = stock.Wall.Label.Frame;
            var axis = frame.ZAxis;
            var equator = frame.Translate(axis.Scale(stock.Station));
            var capFrame = frame.Translate(axis.Scale(stock.Wall.Domain.V.Max));
            var ratio = stock.RemainingRadius / label.Radius;
            var points = new Point3d[3 * wallRail.ControlPoints.Length];
            var weights = new double[points.Length];
            for (var i = 0; i < wallRail.ControlPoints.Length; i++)
            {
                var point = wallRail.ControlPoints[i];
                var offset = point.OffsetFrom(equator.Origin);
                var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
                var weight = wallRail.Weights[i];
                // The first row is the actual clipped wall isocurve. The tangent intersection
                // lies above it in the cap plane, and the last row has the remaining cap radius.
                points[3 * i] = point;
                points[3 * i + 1] = capFrame.Origin.Along(radial, 1);
                points[3 * i + 2] = atAxis ? capFrame.Origin : capFrame.Origin.Along(radial, ratio);
                weights[3 * i] = weights[3 * i + 2] = weight;
                weights[3 * i + 1] = weight * Math.Sqrt(.5);
            }
            var band = new BSplineSurface(wallRail.Degree, 2, points, wallRail.Knots, [0, 0, 0, 1, 1, 1], weights);
            var wallCircle = new Circle3d(equator, label.Radius);
            if (atAxis)
                return band.LiesOnAnalyticSupport(new SphereSurface3d(equator, radius)) &&
                    TryAssembleSingularCylinderRim(body, stock.Wall, stock.Upper, wall, wallRail, heldSeam, wallTrims, band,
                        new SphereFaceLabel(equator, radius), wallCircle, capFrame.Origin, stock.Reach, wallVertexZone,
                        out result, out roundFace);

            var torus = new TorusFaceLabel(equator, stock.RemainingRadius, radius, 0);
            if (!band.LiesOnAnalyticSupport(new ToroidalSurface3d(equator, stock.RemainingRadius, radius)))
                return false;
            var capRail = band.CreateIsoCurveAtV(1);
            var meridian = band.CreateIsoCurveAtU(stock.Wall.Domain.U.Min);
            return TryAssembleCylinderRimWithRetainedCap(body, stock, wall, heldSeam, wallTrims, band, torus,
                wallRail, capRail, wallCircle, new Circle3d(capFrame, stock.RemainingRadius), meridian, capFirst: false,
                wallVertexZone, out result, out roundFace);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryBoundRoundEquatorVertex(CylinderCapChamferStock stock, BrepEdge seam, Point3d equator,
        out double tolerance)
    {
        var endpoint = seam.EndVertex == stock.Upper.Vertex
            ? seam.Curve.Evaluate(seam.Interval.Max, SplineKnotSide.Left)
            : seam.Curve.Evaluate(seam.Interval.Min);
        if (endpoint == equator)
        {
            tolerance = 0;
            return true;
        }
        // A clipped native line can round its active parameter differently from the surface row.
        // Cover only the measured split junction and keep the original curve and interval.
        var upperGap = (new RoundedVector3d(endpoint) - new RoundedVector3d(equator)).ScaledLength().High;
        var scale = Math.Max(stock.Wall.Label.Radius, Math.Max(endpoint.MaximumMagnitude, equator.MaximumMagnitude));
        if (!(upperGap <= Math.Min(stock.Reach / 16, CertifiedGeometry.Gamma(64) * scale)))
        {
            tolerance = 0;
            return false;
        }
        // Vertex tolerances store the diameter used by Full's half-zone comparison.
        tolerance = Math.BitIncrement(2 * upperGap);
        return true;
    }
}
