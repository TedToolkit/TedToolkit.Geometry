// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Samples::axis and Samples::revolved in solidcore/src/surface/recognise.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private AnalyticSplineSupport? FitRevolvedSupport(SupportFitSamples samples, double tolerance, CancellationToken cancellationToken)
    {
        var scale = samples.Bounds.Size.Length;
        if (!TryFitSupportAxis(samples, scale, out var frame))
            return null;

        var meridian = samples.Points.Select(ReadMeridian).ToArray();
        var meanHeight = meridian.Average(point => point.X);
        var meanRadius = meridian.Average(point => point.Y);
        var radius = meanRadius * scale;
        if (!(radius > 0 && double.IsFinite(radius)))
            return null;
        if (Accept(new CylinderSurface3d(frame, radius), point => Math.Abs(point.Y - meanRadius)) is { } cylinder)
            return cylinder;

        var spread = 0d;
        var trend = 0d;
        foreach (var point in meridian)
        {
            var height = point.X - meanHeight;
            spread += height * height;
            trend += height * (point.Y - meanRadius);
        }
        var angle = Math.Atan(trend / spread);
        var shift = meanHeight * scale;
        if (Math.Abs(angle) is >= 1e-12 and < Math.PI / 2 && frame.Origin.Along(frame.ZAxis, shift).IsFinite)
        {
            var cone = new ConeSurface3d(frame.Translate(frame.ZAxis.Scale(shift)), radius, angle);
            var flankLength = double.Hypot(1, cone.Slope);
            if (Accept(cone, point =>
                {
                    var flank = Math.FusedMultiplyAdd(cone.Slope, point.X - meanHeight, meanRadius);
                    return flank >= 0 ? Math.Abs(point.Y - flank) / flankLength : double.PositiveInfinity;
                }) is { } coneSupport)
                return coneSupport;
        }

        if (!TryFitSupportMeridianCircle(meridian, out var circle))
            return null;
        var major = circle.Major * scale;
        var minor = circle.Minor * scale;
        shift = circle.Height * scale;
        if (!(major > minor && minor > 0 && double.IsFinite(major)) || !frame.Origin.Along(frame.ZAxis, shift).IsFinite)
            return null;
        var torus = new TorusSurface3d(frame.Translate(frame.ZAxis.Scale(shift)), major, minor);
        return Accept(torus, point => Math.Abs(double.Hypot(point.X - circle.Height, point.Y - circle.Major) - circle.Minor));

        Point2d ReadMeridian(Point3d point)
        {
            var delta = point.OffsetFrom(frame.Origin).Divide(scale);
            var height = delta.Dot(frame.ZAxis);
            return new(height, delta.Cross(frame.ZAxis).Length);
        }

        AnalyticSplineSupport? Accept(ISurface3d support, Func<Point2d, double> deviation)
        {
            if (!TryCheckSupportFit(samples.Points, point => deviation(ReadMeridian(point)) * scale, tolerance,
                cancellationToken, out var maximum))
                return null;
            return new(support, LiesOnAnalyticSupport(support) ? null : maximum);
        }
    }

    private static bool TryFitSupportAxis(SupportFitSamples samples, double scale, out Frame3d frame)
    {
        frame = default;
        var matrix = new DenseMatrix(6, 6);
        var center = samples.Bounds.Min.Midpoint(samples.Bounds.Max);
        Span<double> line = stackalloc double[6];
        foreach (var (point, direction) in samples.Normals)
        {
            var moment = point.OffsetFrom(center).Divide(scale).Cross(direction);
            line[0] = moment.X;
            line[1] = moment.Y;
            line[2] = moment.Z;
            line[3] = direction.X;
            line[4] = direction.Y;
            line[5] = direction.Z;
            // The Plücker line equation is linear in the direction and moment of the axis.
            for (var row = 0; row < line.Length; row++)
                for (var column = 0; column < line.Length; column++)
                    matrix[row, column] += line[row] * line[column];
        }
        if (!matrix.TryGetSymmetricEigensystem(out _, out var vectors, out _))
            return false;
        var a = new Vector3d(vectors[0, 0], vectors[1, 0], vectors[2, 0]);
        var b = new Vector3d(vectors[3, 0], vectors[4, 0], vectors[5, 0]);
        if (!a.TryGetLengthAndDirection(out var length, out var axis))
            return false;
        var origin = center.Along(axis.Cross(b.Divide(length)), scale);
        var transverse = Math.Abs(axis.X) < .8 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        return Frame3d.TryCreateFromStep(origin, axis, transverse, out frame);
    }

    private static bool TryFitSupportMeridianCircle(ReadOnlySpan<Point2d> meridian, out (double Height, double Major, double Minor) circle)
    {
        circle = default;
        var matrix = new DenseMatrix(3, 3);
        Span<double> rhs = stackalloc double[3];
        rhs.Clear();
        Span<double> row = stackalloc double[3];
        row[2] = 1;
        foreach (var point in meridian)
        {
            row[0] = 2 * point.X;
            row[1] = 2 * point.Y;
            var squared = point.X * point.X + point.Y * point.Y;
            for (var i = 0; i < row.Length; i++)
            {
                rhs[i] += row[i] * squared;
                for (var j = 0; j < row.Length; j++)
                    matrix[i, j] += row[i] * row[j];
            }
        }
        if (!matrix.TryInvert(out var inverse))
            return false;
        var right = new Vector3d(rhs[0], rhs[1], rhs[2]);
        double Solve(int index) => new Vector3d(inverse[index, 0], inverse[index, 1], inverse[index, 2]).Dot(right);
        var height = Solve(0);
        var radius = Solve(1);
        var minor = Math.Sqrt(Solve(2) + height * height + radius * radius);
        if (!double.IsFinite(height) || !(radius > 0 && minor > 0 && double.IsFinite(minor)))
            return false;
        circle = (height, radius, minor);
        return true;
    }
}
