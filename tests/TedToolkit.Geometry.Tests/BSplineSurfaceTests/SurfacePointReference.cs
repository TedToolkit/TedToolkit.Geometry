namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal static class SurfacePointReference
{
    public static BSplineSurface ReadSurface(ReadOnlySpan<double> values)
    {
        var du = (int)values[0];
        var dv = (int)values[1];
        var nu = (int)values[2];
        var nv = (int)values[3];
        var u = values.Slice(4, nu + du + 1);
        var v = values.Slice(4 + u.Length, nv + dv + 1);
        var first = 4 + u.Length + v.Length;
        if (values.Length != first + 4 * nu * nv)
            throw new InvalidDataException("The recorded surface control net is incomplete.");
        var points = new Point3d[nu * nv];
        var weights = new double[points.Length];
        var rational = false;
        for (var i = 0; i < points.Length; i++)
        {
            var control = values[(first + 4 * i)..];
            points[i] = new(control[0], control[1], control[2]);
            weights[i] = control[3];
            rational |= control[3] != 1;
        }
        return BSplineSurface.CreateUnclamped(du, dv, points, u, v, rational ? weights : []);
    }

    public static double Separation(Point3d a, Point3d b) =>
        double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);

    public static BSplineCurve ReadCurve(ReadOnlySpan<double> values)
    {
        var degree = (int)values[0];
        var count = (int)values[1];
        var knots = values.Slice(2, count + degree + 1);
        var first = 2 + knots.Length;
        if (values.Length != first + 4 * count)
            throw new InvalidDataException("The recorded curve control net is incomplete.");
        var points = new Point3d[count];
        var weights = new double[count];
        var rational = false;
        for (var i = 0; i < count; i++)
        {
            var control = values[(first + 4 * i)..];
            points[i] = new(control[0], control[1], control[2]);
            weights[i] = control[3];
            rational |= control[3] != 1;
        }
        return BSplineCurve.FromControlNet(degree, points, knots, rational ? weights : []);
    }

    public static BSplineSurface FitRecordedGrid(ReadOnlySpan<double> values, int degreeU, int degreeV)
    {
        var countU = (int)values[0];
        var countV = (int)values[1];
        var points = new Point3d[countU * countV];
        if (values.Length != 4 + 3 * points.Length || values[3] is not (0 or 1))
            throw new InvalidDataException("The recorded sample grid is incomplete.");
        for (var i = 0; i < points.Length; i++)
        {
            var offset = 4 + 3 * i;
            points[i] = new(values[offset], values[offset + 1], values[offset + 2]);
        }
        var strategy = values[3] == 1
            ? SurfaceGridKnotStrategy.ReuseReducedKnots
            : SurfaceGridKnotStrategy.ClusterSampleParameters;
        return BSplineSurface.ApproximateGridToTolerance(points, countU, countV, degreeU, degreeV, values[2], strategy);
    }
}
