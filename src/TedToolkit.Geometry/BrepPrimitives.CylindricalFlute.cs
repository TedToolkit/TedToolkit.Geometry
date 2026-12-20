// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the complementary sectors of solidcore-ops/tests/controlled_sweep.rs::opposite_twist_cuts
// using the common station law in solidcore-ops/src/sweep/controlled.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep CreateFluteRemainder(Frame3d frame, double height, double halfAngle,
        BSplineSurface first, BSplineSurface last, double tolerance, CancellationToken token)
    {
        // Each transverse section is a common rotation and scale of the original.
        // Keep the tool's two flanks with opposite senses. Starting on the lower
        // lip, traverse the long arc clockwise to the upper lip. Its rational
        // weights are independent of the axial parameter. The spline product
        // therefore carries the same section at every height between stations.
        var section = new CircularArc3d(new(Frame3d.Identity, 1), 2 * halfAngle - Math.Tau, 0)
            .ToBSplineCurve().Reverse().Reparameterize(new(0, 1));
        var width = section.ControlPoints.Length;
        var points = new Point3d[width * last.ControlPointCountU];
        var weights = new double[points.Length];
        for (var i = 0; i < last.ControlPointCountU; i++)
        {
            token.ThrowIfCancellationRequested();
            var lip = frame.ToLocal(last.ControlPoints[2 * i]);
            for (var j = 0; j < width; j++)
            {
                var p = section.ControlPoints[j];
                points[i * width + j] = frame.ToWorld(new Point3d(lip.X * p.X - lip.Y * p.Y,
                    lip.Y * p.X + lip.X * p.Y, lip.Z));
                weights[i * width + j] = section.Weights[j];
            }
            // The two end columns are the existing lip trajectories. Copy
            // them exactly to keep zero-tolerance vertices closed after
            // transforming the middle controls into the world frame.
            points[i * width] = last.ControlPoints[2 * i];
            points[(i + 1) * width - 1] = first.ControlPoints[2 * i + 1];
        }
        var wall = new BSplineSurface(3, section.Degree, points, last.KnotsU, section.Knots, weights);
        BSplineSurface[] surfaces = [last.ReverseV(), wall, first.ReverseV()];
        var boundary = new SolidBoundary(tolerance);
        var bottom = MakeFrame(frame.Origin, frame.YAxis, frame.XAxis);
        var top = bottom.Translate(frame.ZAxis.Scale(height));
        var baseRim = ReadSections(surfaces, true);
        var topRim = ReadSections(surfaces, false);
        var lower = Profile(baseRim, bottom);
        var upper = Profile(topRim, top);
        var start = AddCurveSweepStation(boundary, lower, baseRim, tolerance);
        var end = AddCurveSweepStation(boundary, upper, topRim, tolerance);
        AddCurveSweepBand(boundary, lower, surfaces, start, end);
        AddProfileCaps(boundary, lower, bottom, Array.ConvertAll(start.Edges, edge => edge!.Value), false, analytic: true);
        AddProfileCaps(boundary, upper, top, Array.ConvertAll(end.Edges, edge => edge!.Value), true, analytic: true);
        token.ThrowIfCancellationRequested();
        return boundary.BuildSweep();

        static SweepProfile Profile(BSplineCurve[] rim, Frame3d plane) =>
            new([new(rim[0], 0, 1), new(rim[1], 1, 2), new(rim[2], 2, 0)],
                [.. rim.Select(c => c.ControlPoints[0])], plane, [3], [1], [-1]);
    }
}
