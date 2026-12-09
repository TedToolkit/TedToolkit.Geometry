// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep CreateFullBoxEndRounds(Frame3d frame, double length, double width, double height, double radius,
        bool left, bool right, double tolerance)
    {
        var x0 = left ? radius : 0;
        var x1 = right ? length - radius : length;
        var high = CreateArc(x1, frame.YAxis.Scale(-1), frame.XAxis);
        var low = CreateArc(x0, frame.YAxis, frame.XAxis.Scale(-1));
        BSplineCurve[] profile =
        [
            ProfileLine(At(x0, 0), At(x1, 0)),
            right ? high.ToBSplineCurve() : ProfileLine(At(x1, 0), At(x1, width)),
            ProfileLine(At(x1, width), At(x0, width)),
            left ? low.ToBSplineCurve() : ProfileLine(At(x0, width), At(x0, 0)),
        ];
        return CreateLinearSweepCore(profile, frame.ZAxis, height, 1, true, tolerance, LabelWall,
            analyticCaps: true, analyticWalls: true).WithTolerance(tolerance);

        Point3d At(double x, double y) => frame.ToWorld(new Point3d(x, y, 0));

        CircularArc3d CreateArc(double x, Vector3d radial, Vector3d tangent)
        {
            if (!Frame3d.TryCreate(At(x, radius), radial, tangent, out var plane))
                throw new ArithmeticException("A box end's semicircle cannot be represented.");
            return new(new(plane, radius), 0, Math.PI);
        }

        IBrepFaceLabel? LabelWall(BSplineCurve curve)
        {
            if (curve.Degree != 2)
                return null;
            if (right && Follows(high.Circle))
                return new CylinderFaceLabel(high.Circle.Frame, radius);
            if (left && Follows(low.Circle))
                return new CylinderFaceLabel(low.Circle.Frame, radius);
            throw new ArithmeticException("The extruded semicircle lost its support.");

            bool Follows(Circle3d circle) => HomogeneousBSplineCurve.MatchesConic(curve, circle.Frame, radius, radius) ||
                HomogeneousBSplineCurve.MatchesConic(curve.Reverse(), circle.Frame, radius, radius);
        }
    }
}
